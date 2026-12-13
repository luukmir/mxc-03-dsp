/**
 * @file usb_audio_app.cpp
 * @brief TinyUSB UAC 1.0 Full-Duplex control callbacks, speaker playback path,
 * explicit feedback synchronization, and microphone recording path.
 */

#include "usb_audio_app.hpp"
#include "audio_resampler.hpp"
#include "audio_system.hpp"
#include "stm32h7xx_hal.h"
#include "tusb.h"
#include "usb_descriptors.h"

#include <atomic>
#include <cmath>

UsbAudio::DebugState gUsbAudioDbg{};

namespace {
constexpr uint8_t ChannelCountWithMaster{3U}; // 0: Master, 1: Left, 2: Right
constexpr uint32_t BytesPerStereoFrame{MXC_USB_AUDIO_N_CHANNELS_RX *
                                       MXC_USB_AUDIO_BYTES_PER_SAMPLE_RX};
constexpr size_t MaxRxPacketSamples{CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX /
                                    sizeof(int16_t)};
constexpr uint32_t TxNominalFrames{MXC_USB_AUDIO_SAMPLE_RATE / 1000U}; // 48
constexpr uint32_t TxMinFrames{TxNominalFrames - 1U};                  // 47
constexpr uint32_t TxMaxFrames{TxNominalFrames + 1U};                  // 49
constexpr size_t MaxTxPacketSamples{TxMaxFrames * MXC_USB_AUDIO_N_CHANNELS_TX};
constexpr int32_t TxTargetFrames{
    static_cast<int32_t>(AudioConfig::USBRingBufferSize / 4U)}; // 512 frames
constexpr int32_t TxHysteresisFrames{8};

// Explicit feedback constants (16.16 fixed-point; TinyUSB converts to 10.14
// 3-byte format automatically for UAC 1.0 Full-Speed).
constexpr uint32_t FeedbackNominalQ16{
    (MXC_USB_AUDIO_SAMPLE_RATE / 1000U) << 16};
constexpr uint32_t FeedbackMinQ16{
    ((MXC_USB_AUDIO_SAMPLE_RATE / 1000U) - 1U) << 16};
constexpr uint32_t FeedbackMaxQ16{
    ((MXC_USB_AUDIO_SAMPLE_RATE / 1000U) + 1U) << 16};

// TIM4 counts SAI4 LRCLK (48 kHz) on PD12. Measure over 32 USB RX frames (32 ms).
constexpr uint32_t Tim4MeasureWindowFrames{32U};
constexpr uint16_t Tim4DiffMinValid{1408U}; // ~44 kHz
constexpr uint16_t Tim4DiffMaxValid{1664U}; // ~52 kHz

// Target ring buffer fill level matches AudioRingBuffer::read() ready threshold
// (USBRingBufferSize / 2 samples = USBRingBufferSize / 4 stereo frames = 512).
constexpr int32_t RxTargetFrames{
    static_cast<int32_t>(AudioConfig::USBRingBufferSize / 4U)};
constexpr int32_t RxFineZoneFrames{32};
constexpr int32_t TrimCoarseClampQ16{16384}; // +/-0.25 samples/ms
constexpr int32_t TrimFineClampQ16{64};      // +/-0.001 samples/ms

struct FeatureUnitState {
  uint8_t mute[ChannelCountWithMaster]{0U, 0U, 0U};
  int16_t volumeDb256[ChannelCountWithMaster]{0, 0, 0};
};

struct FeedbackState {
  uint32_t baseRateQ16{FeedbackNominalQ16};
  int32_t trimQ16{0};
  uint16_t lastTim4Cnt{0U};
  uint32_t windowCnt{0U};
  bool tim4Initialized{false};
};

FeatureUnitState spkFeature{};
FeatureUnitState micFeature{};
FeedbackState fbState{};
AudioResampler::Controller mainUsbResampler{};
uint32_t currentSampleRate{MXC_USB_AUDIO_SAMPLE_RATE};

std::atomic<bool> spkStreaming{false};
std::atomic<bool> micStreaming{false};
uint8_t activeSpkAlt{0U};
uint8_t activeMicAlt{0U};
uint8_t suspendedSpkAlt{0U};
uint8_t suspendedMicAlt{0U};

// Precomputed linear gains updated in Thread mode (EP0 control) and read in
// Priority-2 BDMA audio ISR (32-bit aligned single-instruction VLDR/VSTR).
volatile float spkGainLeft{1.0f};
volatile float spkGainRight{1.0f};
volatile float micGainLeft{1.0f};
volatile float micGainRight{1.0f};

int16_t clampVolumeDb256(int16_t vol) {
  if (vol < UsbAudio::VolumeMinDb256) {
    return UsbAudio::VolumeMinDb256;
  }
  if (vol > UsbAudio::VolumeMaxDb256) {
    return UsbAudio::VolumeMaxDb256;
  }
  return vol;
}

float computeChannelLinearGain(const FeatureUnitState &fu, uint8_t chIndex) {
  if (fu.mute[0] != 0U || fu.mute[chIndex] != 0U) {
    return 0.0f;
  }

  const int32_t totalDb256 =
      static_cast<int32_t>(fu.volumeDb256[0]) +
      static_cast<int32_t>(fu.volumeDb256[chIndex]);
  if (totalDb256 <= UsbAudio::VolumeMinDb256) {
    return 0.0f;
  }
  if (totalDb256 >= UsbAudio::VolumeMaxDb256) {
    return 1.0f;
  }

  const float db = static_cast<float>(totalDb256) / 256.0f;
  return powf(10.0f, db / 20.0f);
}

void updateFeatureGains() {
  spkGainLeft = computeChannelLinearGain(spkFeature, 1U);
  spkGainRight = computeChannelLinearGain(spkFeature, 2U);
  micGainLeft = computeChannelLinearGain(micFeature, 1U);
  micGainRight = computeChannelLinearGain(micFeature, 2U);
}

FeatureUnitState *findFeatureUnit(uint8_t entityId) {
  if (entityId == UAC1_ENTITY_SPK_FEATURE_UNIT) {
    return &spkFeature;
  }
  if (entityId == UAC1_ENTITY_MIC_FEATURE_UNIT) {
    return &micFeature;
  }
  return nullptr;
}

void syncDebugMirror() {
  gUsbAudioDbg.spkMuteMaster = spkFeature.mute[0];
  gUsbAudioDbg.spkVolMasterDb256 = spkFeature.volumeDb256[0];
  gUsbAudioDbg.micMuteMaster = micFeature.mute[0];
  gUsbAudioDbg.micVolMasterDb256 = micFeature.volumeDb256[0];
  gUsbAudioDbg.currentSampleRate = currentSampleRate;
}

void resetFeatureStates() {
  spkFeature = FeatureUnitState{};
  micFeature = FeatureUnitState{};
  updateFeatureGains();
  syncDebugMirror();
}

void recordUnsupported(uint8_t entityOrEp, uint8_t ctrlSel, uint8_t bRequest) {
  ++gUsbAudioDbg.ctrlUnsupportedCnt;
  gUsbAudioDbg.lastUnsupportedEntity = entityOrEp;
  gUsbAudioDbg.lastUnsupportedSel = ctrlSel;
  gUsbAudioDbg.lastUnsupportedReq = bRequest;
}

void resetFeedbackState() {
  fbState.baseRateQ16 = FeedbackNominalQ16;
  fbState.trimQ16 = 0;
  fbState.lastTim4Cnt = static_cast<uint16_t>(TIM4->CNT);
  fbState.windowCnt = 0U;
  fbState.tim4Initialized = false;

  gUsbAudioDbg.tim4Diff32ms = 0U;
  gUsbAudioDbg.measuredHz = MXC_USB_AUDIO_SAMPLE_RATE;
  gUsbAudioDbg.fbValueQ16 = FeedbackNominalQ16;
  gUsbAudioDbg.fbTrimQ16 = 0;
}

void stopSpeakerStream() {
  // Disable streaming flag first so BDMA ISR skips mainUSBRxBuffer before we
  // reset its indices and ASRC detector state from Thread mode.
  spkStreaming.store(false, std::memory_order_release);
  __DMB();
  mainUSBRxBuffer.reset();
  mainUsbResampler.requestReset();
  fbState.trimQ16 = 0;
  fbState.tim4Initialized = false;
  fbState.windowCnt = 0U;

  gUsbAudioDbg.spkAlt = 0U;
  gUsbAudioDbg.rxAvailFrames = 0U;
  gUsbAudioDbg.fbTrimQ16 = 0;
  activeSpkAlt = 0U;
}

void startSpeakerStream(uint8_t alt) {
  spkStreaming.store(false, std::memory_order_release);
  __DMB();
  mainUSBRxBuffer.reset();
  mainUSBRxBuffer.clearStats();
  mainUsbResampler.requestReset();
  resetFeedbackState();

  tud_audio_fb_set(FeedbackNominalQ16);

  activeSpkAlt = alt;
  gUsbAudioDbg.spkAlt = alt;
  gUsbAudioDbg.rxAvailFrames = 0U;
  gUsbAudioDbg.rxOverrunCnt = 0U;
  gUsbAudioDbg.rxUnderrunCnt = 0U;

  spkStreaming.store(true, std::memory_order_release);
}

void stopMicStream() {
  // Disable streaming flag first so Priority-1 BDMA ISR stops writing to
  // mainUSBTxBuffer before we reset its indices from Thread mode.
  micStreaming.store(false, std::memory_order_release);
  __DMB();
  mainUSBTxBuffer.reset();

  activeMicAlt = 0U;
  gUsbAudioDbg.micAlt = 0U;
  gUsbAudioDbg.txAvailFrames = 0U;
  gUsbAudioDbg.txLastPacketBytes = 0U;
}

void startMicStream(uint8_t alt) {
  micStreaming.store(false, std::memory_order_release);
  __DMB();
  mainUSBTxBuffer.reset();
  mainUSBTxBuffer.clearStats();

  activeMicAlt = alt;
  gUsbAudioDbg.micAlt = alt;
  gUsbAudioDbg.txAvailFrames = 0U;
  gUsbAudioDbg.txOverrunCnt = 0U;
  gUsbAudioDbg.txUnderrunCnt = 0U;
  gUsbAudioDbg.txLastPacketBytes = 0U;

  micStreaming.store(true, std::memory_order_release);
}

uint32_t clampFeedbackQ16(int32_t fbQ16) {
  if (fbQ16 < static_cast<int32_t>(FeedbackMinQ16)) {
    return FeedbackMinQ16;
  }
  if (fbQ16 > static_cast<int32_t>(FeedbackMaxQ16)) {
    return FeedbackMaxQ16;
  }
  return static_cast<uint32_t>(fbQ16);
}

void updateFeedbackOnRxPacket() {
  // 1. Hardware SAI4 LRCLK rate measurement via TIM4 over 32 USB RX frames.
  const uint16_t currentTim4Cnt = static_cast<uint16_t>(TIM4->CNT);
  if (!fbState.tim4Initialized) {
    fbState.lastTim4Cnt = currentTim4Cnt;
    fbState.windowCnt = 0U;
    fbState.tim4Initialized = true;
  } else {
    ++fbState.windowCnt;
    if (fbState.windowCnt >= Tim4MeasureWindowFrames) {
      const uint16_t diff =
          static_cast<uint16_t>(currentTim4Cnt - fbState.lastTim4Cnt);
      if (diff >= Tim4DiffMinValid && diff <= Tim4DiffMaxValid) {
        // diff edges in 32 ms -> (diff / 32) << 16 == diff << 11 in 16.16.
        const uint32_t measuredQ16 = static_cast<uint32_t>(diff) << 11;
        fbState.baseRateQ16 =
            ((fbState.baseRateQ16 * 31U) + measuredQ16) >> 5;
      }

      gUsbAudioDbg.tim4Diff32ms = diff;
      gUsbAudioDbg.measuredHz = static_cast<uint32_t>(
          (static_cast<uint64_t>(fbState.baseRateQ16) * 1000ULL) >> 16);

      fbState.lastTim4Cnt = currentTim4Cnt;
      fbState.windowCnt = 0U;
    }
  }

  // 2. Buffer fill level P-trim (active once ring buffer finishes pre-fill).
  const size_t availFrames = mainUSBRxBuffer.getAvailableFrames();
  if (mainUSBRxBuffer.getIsReady()) {
    const int32_t bufferError =
        static_cast<int32_t>(availFrames) - RxTargetFrames;
    int32_t rawTrimQ16 = 0;

    if (bufferError < -RxFineZoneFrames || bufferError > RxFineZoneFrames) {
      rawTrimQ16 = -(bufferError * 96);
      if (rawTrimQ16 > TrimCoarseClampQ16) {
        rawTrimQ16 = TrimCoarseClampQ16;
      } else if (rawTrimQ16 < -TrimCoarseClampQ16) {
        rawTrimQ16 = -TrimCoarseClampQ16;
      }
    } else {
      rawTrimQ16 = -(bufferError * 64) / 128;
      if (rawTrimQ16 > TrimFineClampQ16) {
        rawTrimQ16 = TrimFineClampQ16;
      } else if (rawTrimQ16 < -TrimFineClampQ16) {
        rawTrimQ16 = -TrimFineClampQ16;
      }
    }

    fbState.trimQ16 = (fbState.trimQ16 * 7 + rawTrimQ16) / 8;
  } else {
    fbState.trimQ16 = 0;
  }

  const uint32_t finalFbQ16 = clampFeedbackQ16(
      static_cast<int32_t>(fbState.baseRateQ16) + fbState.trimQ16);
  if (!mainUsbResampler.isFeedbackPollDisabled()) {
    tud_audio_fb_set(finalFbQ16);
  }

  gUsbAudioDbg.rxAvailFrames = static_cast<uint32_t>(availFrames);
  gUsbAudioDbg.rxOverrunCnt = mainUSBRxBuffer.getOverrunCount();
  gUsbAudioDbg.rxUnderrunCnt = mainUSBRxBuffer.getUnderrunCount();
  gUsbAudioDbg.fbValueQ16 = finalFbQ16;
  gUsbAudioDbg.fbTrimQ16 = fbState.trimQ16;
}

bool handleFeatureUnitGet(uint8_t rhport,
                          tusb_control_request_t const *pRequest,
                          FeatureUnitState &fu) {
  const uint8_t rawChannel = TU_U16_LOW(pRequest->wValue);
  const uint8_t ctrlSel = TU_U16_HIGH(pRequest->wValue);
  const uint8_t channelNum = (rawChannel == 0xFFU) ? 0U : rawChannel;

  if (channelNum >= ChannelCountWithMaster) {
    return false;
  }

  switch (ctrlSel) {
  case AUDIO10_FU_CTRL_MUTE:
    if (pRequest->bRequest == AUDIO10_CS_REQ_GET_CUR) {
      uint8_t muteVal = fu.mute[channelNum];
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &muteVal,
                                                        sizeof(muteVal));
    }
    return false;

  case AUDIO10_FU_CTRL_VOLUME:
    switch (pRequest->bRequest) {
    case AUDIO10_CS_REQ_GET_CUR: {
      int16_t cur = fu.volumeDb256[channelNum];
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest, &cur,
                                                        sizeof(cur));
    }
    case AUDIO10_CS_REQ_GET_MIN: {
      int16_t minVol = UsbAudio::VolumeMinDb256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &minVol,
                                                        sizeof(minVol));
    }
    case AUDIO10_CS_REQ_GET_MAX: {
      int16_t maxVol = UsbAudio::VolumeMaxDb256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &maxVol,
                                                        sizeof(maxVol));
    }
    case AUDIO10_CS_REQ_GET_RES: {
      int16_t resVol = UsbAudio::VolumeResDb256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &resVol,
                                                        sizeof(resVol));
    }
    default:
      return false;
    }

  default:
    return false;
  }
}

bool handleFeatureUnitSet(tusb_control_request_t const *pRequest,
                          uint8_t const *pBuff, FeatureUnitState &fu) {
  const uint8_t rawChannel = TU_U16_LOW(pRequest->wValue);
  const uint8_t ctrlSel = TU_U16_HIGH(pRequest->wValue);
  const uint8_t channelNum = (rawChannel == 0xFFU) ? 0U : rawChannel;

  if (channelNum >= ChannelCountWithMaster ||
      pRequest->bRequest != AUDIO10_CS_REQ_SET_CUR) {
    return false;
  }

  switch (ctrlSel) {
  case AUDIO10_FU_CTRL_MUTE:
    if (pRequest->wLength != 1U) {
      return false;
    }
    fu.mute[channelNum] = (pBuff[0] != 0U) ? 1U : 0U;
    if (rawChannel == 0xFFU) {
      fu.mute[1] = 0U;
      fu.mute[2] = 0U;
    }
    updateFeatureGains();
    syncDebugMirror();
    return true;

  case AUDIO10_FU_CTRL_VOLUME:
    if (pRequest->wLength != 2U) {
      return false;
    }
    fu.volumeDb256[channelNum] =
        clampVolumeDb256(static_cast<int16_t>(tu_unaligned_read16(pBuff)));
    if (rawChannel == 0xFFU) {
      fu.volumeDb256[1] = 0;
      fu.volumeDb256[2] = 0;
    }
    updateFeatureGains();
    syncDebugMirror();
    return true;

  default:
    return false;
  }
}
} // namespace

namespace UsbAudio {
bool isSpeakerStreaming() {
  return spkStreaming.load(std::memory_order_acquire);
}

bool isMicStreaming() { return micStreaming.load(std::memory_order_acquire); }

bool isSpeakerMuted() {
  return (spkFeature.mute[0] != 0U) ||
         (spkFeature.mute[1] != 0U && spkFeature.mute[2] != 0U);
}

bool isMicMuted() {
  return (micFeature.mute[0] != 0U) ||
         (micFeature.mute[1] != 0U && micFeature.mute[2] != 0U);
}

int16_t getSpeakerVolumeDb256() { return spkFeature.volumeDb256[0]; }

int16_t getMicVolumeDb256() { return micFeature.volumeDb256[0]; }

float getSpeakerGainLeft() { return spkGainLeft; }

float getSpeakerGainRight() { return spkGainRight; }

float getMicGainLeft() { return micGainLeft; }

float getMicGainRight() { return micGainRight; }

void processSpeakerBlock(int16_t *outInterleaved, uint32_t numFrames) {
  mainUsbResampler.processBlock(mainUSBRxBuffer, outInterleaved, numFrames);
}
} // namespace UsbAudio

//--------------------------------------------------------------------+
// TinyUSB Device & Audio Class Callbacks (C Linkage)
//--------------------------------------------------------------------+
extern "C" {

void tud_mount_cb(void) {
  suspendedSpkAlt = 0U;
  suspendedMicAlt = 0U;
  resetFeatureStates();
  gUsbAudioDbg.mounted = 1U;
  gUsbAudioDbg.suspended = 0U;
  ++gUsbAudioDbg.mountCnt;
}

void tud_umount_cb(void) {
  suspendedSpkAlt = 0U;
  suspendedMicAlt = 0U;
  stopSpeakerStream();
  stopMicStream();
  resetFeatureStates();
  gUsbAudioDbg.mounted = 0U;
  ++gUsbAudioDbg.umountCnt;
}

void tud_suspend_cb(bool remote_wakeup_en) {
  (void)remote_wakeup_en;
  // Remember active alternate settings so Resume works even if the host does
  // not re-issue SET_INTERFACE(1, 1) after USB Selective Suspend / sleep.
  suspendedSpkAlt = activeSpkAlt;
  suspendedMicAlt = activeMicAlt;
  stopSpeakerStream();
  stopMicStream();
  gUsbAudioDbg.suspended = 1U;
}

void tud_resume_cb(void) {
  gUsbAudioDbg.suspended = 0U;
  if (suspendedSpkAlt != 0U) {
    const uint8_t alt = suspendedSpkAlt;
    suspendedSpkAlt = 0U;
    startSpeakerStream(alt);
  }
  if (suspendedMicAlt != 0U) {
    const uint8_t alt = suspendedMicAlt;
    suspendedMicAlt = 0U;
    startMicStream(alt);
  }
}

bool tud_audio_set_itf_cb(uint8_t rhport,
                          tusb_control_request_t const *p_request) {
  (void)rhport;
  const uint8_t itf = tu_u16_low(p_request->wIndex);
  const uint8_t alt = tu_u16_low(p_request->wValue);

  ++gUsbAudioDbg.setItfCnt;
  if (itf == ITF_NUM_AUDIO_STREAMING_SPK) {
    suspendedSpkAlt = 0U;
    if (alt != 0U) {
      startSpeakerStream(alt);
    } else {
      stopSpeakerStream();
    }
  } else if (itf == ITF_NUM_AUDIO_STREAMING_MIC) {
    suspendedMicAlt = 0U;
    if (alt != 0U) {
      startMicStream(alt);
    } else {
      stopMicStream();
    }
  }
  return true;
}

bool tud_audio_set_itf_close_ep_cb(uint8_t rhport,
                                   tusb_control_request_t const *p_request) {
  (void)rhport;
  const uint8_t itf = tu_u16_low(p_request->wIndex);
  (void)tu_u16_low(p_request->wValue);

  ++gUsbAudioDbg.closeEpCnt;
  if (itf == ITF_NUM_AUDIO_STREAMING_SPK) {
    stopSpeakerStream();
  } else if (itf == ITF_NUM_AUDIO_STREAMING_MIC) {
    stopMicStream();
  }
  return true;
}

bool tud_audio_set_req_ep_cb(uint8_t rhport,
                             tusb_control_request_t const *p_request,
                             uint8_t *pBuff) {
  (void)rhport;
  ++gUsbAudioDbg.ctrlSetCnt;

  const uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
  if (ctrlSel == AUDIO10_EP_CTRL_SAMPLING_FREQ &&
      p_request->bRequest == AUDIO10_CS_REQ_SET_CUR &&
      p_request->wLength == 3U) {
    const uint32_t requestedRate =
        static_cast<uint32_t>(pBuff[0]) |
        (static_cast<uint32_t>(pBuff[1]) << 8) |
        (static_cast<uint32_t>(pBuff[2]) << 16);
    if (requestedRate == MXC_USB_AUDIO_SAMPLE_RATE) {
      currentSampleRate = requestedRate;
      syncDebugMirror();
      return true;
    }
  }

  recordUnsupported(TU_U16_LOW(p_request->wIndex), ctrlSel,
                    p_request->bRequest);
  return false;
}

bool tud_audio_get_req_ep_cb(uint8_t rhport,
                             tusb_control_request_t const *p_request) {
  ++gUsbAudioDbg.ctrlGetCnt;

  const uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
  if (ctrlSel == AUDIO10_EP_CTRL_SAMPLING_FREQ &&
      p_request->bRequest == AUDIO10_CS_REQ_GET_CUR) {
    uint8_t freq[3] = {
        static_cast<uint8_t>(currentSampleRate & 0xFFU),
        static_cast<uint8_t>((currentSampleRate >> 8) & 0xFFU),
        static_cast<uint8_t>((currentSampleRate >> 16) & 0xFFU),
    };
    return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, freq,
                                                      sizeof(freq));
  }

  recordUnsupported(TU_U16_LOW(p_request->wIndex), ctrlSel,
                    p_request->bRequest);
  return false;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport,
                                 tusb_control_request_t const *p_request,
                                 uint8_t *pBuff) {
  (void)rhport;
  ++gUsbAudioDbg.ctrlSetCnt;

  const uint8_t entityId = TU_U16_HIGH(p_request->wIndex);
  FeatureUnitState *fu = findFeatureUnit(entityId);
  if (fu != nullptr && handleFeatureUnitSet(p_request, pBuff, *fu)) {
    return true;
  }

  recordUnsupported(entityId, TU_U16_HIGH(p_request->wValue),
                    p_request->bRequest);
  return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport,
                                 tusb_control_request_t const *p_request) {
  ++gUsbAudioDbg.ctrlGetCnt;

  const uint8_t entityId = TU_U16_HIGH(p_request->wIndex);
  FeatureUnitState *fu = findFeatureUnit(entityId);
  if (fu != nullptr && handleFeatureUnitGet(rhport, p_request, *fu)) {
    return true;
  }

  recordUnsupported(entityId, TU_U16_HIGH(p_request->wValue),
                    p_request->bRequest);
  return false;
}

void tud_audio_feedback_params_cb(uint8_t func_id, uint8_t alt_itf,
                                  audio_feedback_params_t *feedback_param) {
  (void)func_id;
  (void)alt_itf;
  // Manual feedback via tud_audio_fb_set(): combines TIM4 LRCLK measurement
  // with mainUSBRxBuffer fill-level trim in tud_audio_rx_done_isr().
  feedback_param->method = AUDIO_FEEDBACK_METHOD_DISABLED;
  feedback_param->sample_freq = currentSampleRate;
}

bool tud_audio_fb_done_isr(uint8_t func_id, bool success) {
  (void)func_id;
  if (!spkStreaming.load(std::memory_order_acquire)) {
    return true;
  }

  if (success) {
    mainUsbResampler.onUsbFbAck();
    return true;
  }

  mainUsbResampler.onUsbFbIncomplete();
  // Once confirmed that the host never polls Feedback EP 0x81 (e.g. Switch),
  // stop re-arming ep_fb to eliminate useless DWC2 IISOIXFR retries/disables.
  return !mainUsbResampler.isFeedbackPollDisabled();
}

void dcd_dwc2_iso_out_incomplete_cb(uint8_t rhport, uint8_t epnum) {
  (void)rhport;
  if (epnum == (EPNUM_AUDIO_OUT & 0x0FU) &&
      spkStreaming.load(std::memory_order_acquire)) {
    mainUsbResampler.onUsbIsoOutIncomplete();
  }
}

bool tud_audio_rx_done_isr(uint8_t rhport, uint16_t n_bytes_received,
                           uint8_t func_id, uint8_t ep_out,
                           uint8_t cur_alt_setting) {
  (void)rhport;
  (void)func_id;
  (void)ep_out;

  ++gUsbAudioDbg.rxPacketCnt;

  const bool active =
      (cur_alt_setting != 0U) && spkStreaming.load(std::memory_order_acquire);

  if (n_bytes_received == 0U) {
    ++gUsbAudioDbg.rxZlpCnt;
    if (active) {
      updateFeedbackOnRxPacket();
    }
    return true;
  }

  int16_t rxPacketBuf[MaxRxPacketSamples];
  bool hasNonZero = false;
  bool wroteAudioPacket = false;

  while (true) {
    const uint16_t availBytes = tud_audio_available();
    const uint16_t alignedBytes =
        static_cast<uint16_t>(availBytes & ~(BytesPerStereoFrame - 1U));
    if (alignedBytes == 0U) {
      break;
    }

    const uint16_t chunkBytes =
        (alignedBytes > sizeof(rxPacketBuf))
            ? static_cast<uint16_t>(sizeof(rxPacketBuf))
            : alignedBytes;
    const uint16_t bytesRead = tud_audio_read(rxPacketBuf, chunkBytes);
    const size_t sampleCount = bytesRead / sizeof(int16_t);
    if (sampleCount == 0U) {
      break;
    }

    gUsbAudioDbg.rxBytesTotal += bytesRead;

    if (active) {
      mainUSBRxBuffer.write(rxPacketBuf, sampleCount);
      wroteAudioPacket = true;

      if (!hasNonZero) {
        for (size_t i = 0U; i < sampleCount; ++i) {
          if (rxPacketBuf[i] != 0) {
            hasNonZero = true;
            break;
          }
        }
      }
    }
  }

  // Discard any unexpected sub-frame residual bytes (< 4 bytes) to preserve
  // stereo int16 alignment across packets.
  const uint16_t residualBytes = tud_audio_available();
  if (residualBytes > 0U && residualBytes < BytesPerStereoFrame) {
    uint8_t trash[BytesPerStereoFrame];
    (void)tud_audio_read(trash, residualBytes);
  }

  if (hasNonZero) {
    ++gUsbAudioDbg.rxNonZeroPacketCnt;
  }

  if (wroteAudioPacket) {
    mainUsbResampler.onUsbRxPacket();
  }

  if (active) {
    updateFeedbackOnRxPacket();
  }

  return true;
}

bool tud_audio_tx_done_isr(uint8_t rhport, uint16_t n_bytes_sent,
                           uint8_t func_id, uint8_t ep_in,
                           uint8_t cur_alt_setting) {
  (void)rhport;
  (void)func_id;
  (void)ep_in;

  ++gUsbAudioDbg.txPacketCnt;
  gUsbAudioDbg.txBytesTotal += n_bytes_sent;

  if (cur_alt_setting == 0U || !micStreaming.load(std::memory_order_acquire)) {
    return true;
  }

  // Keep at most 1 queued next packet behind the transfer currently being
  // loaded into DWC2 TXFIFO so ep_in_ff never builds up latency.
  tu_fifo_t *epInFf = tud_audio_get_ep_in_ff();
  if (epInFf == nullptr ||
      tu_fifo_count(epInFf) > CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX) {
    return true;
  }

  // Choose 47 / 48 / 49 stereo frames based on mainUSBTxBuffer fill level
  // around 512 frames (~10.7 ms). Supports up to +/-2.08% clock offset.
  uint32_t framesToSend = TxNominalFrames;
  const size_t availBefore = mainUSBTxBuffer.getAvailableFrames();
  if (mainUSBTxBuffer.getIsReady()) {
    const int32_t errFrames =
        static_cast<int32_t>(availBefore) - TxTargetFrames;
    if (errFrames > TxHysteresisFrames) {
      framesToSend = TxMaxFrames; // 49 frames (196 B)
    } else if (errFrames < -TxHysteresisFrames) {
      framesToSend = TxMinFrames; // 47 frames (188 B)
    }
  }

  const size_t sampleCount = framesToSend * MXC_USB_AUDIO_N_CHANNELS_TX;
  const uint16_t packetBytes =
      static_cast<uint16_t>(sampleCount * sizeof(int16_t));

  if (tu_fifo_remaining(epInFf) < packetBytes) {
    return true;
  }

  int16_t txPacketBuf[MaxTxPacketSamples];
  mainUSBTxBuffer.read(txPacketBuf, sampleCount);
  (void)tud_audio_write(txPacketBuf, packetBytes);

  bool hasNonZero = false;
  for (size_t i = 0U; i < sampleCount; ++i) {
    if (txPacketBuf[i] != 0) {
      hasNonZero = true;
      break;
    }
  }
  if (hasNonZero) {
    ++gUsbAudioDbg.txNonZeroPacketCnt;
  }

  gUsbAudioDbg.txLastPacketBytes = packetBytes;
  gUsbAudioDbg.txAvailFrames =
      static_cast<uint32_t>(mainUSBTxBuffer.getAvailableFrames());
  gUsbAudioDbg.txOverrunCnt = mainUSBTxBuffer.getOverrunCount();
  gUsbAudioDbg.txUnderrunCnt = mainUSBTxBuffer.getUnderrunCount();

  return true;
}

} // extern "C"
