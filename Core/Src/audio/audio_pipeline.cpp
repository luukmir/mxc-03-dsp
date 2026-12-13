/**
 * @file audio_pipeline.cpp
 * @brief Real-time 1 ms audio block processing and mixing pipeline.
 */

#include "audio/audio_pipeline.hpp"
#include "audio/audio_meter.hpp"
#include "audio/audio_system.hpp"
#include "audio/link_sync.hpp"
#include "audio/pitch_tuner.hpp"
#include "fx/effects_chain.hpp"
#include "fx/fx_dsp_utils.hpp"
#include "usb/usb_audio_app.hpp"
#if defined(STM32H723xx)
#include "stm32h7xx.h"
#endif
#include <array>
#include <atomic>
#include <cmath>

namespace AudioPipeline {
namespace {
std::atomic<RecordSource> currentRecordSource{RecordSource::AdcPostFx};
std::atomic<InputMode> currentInputMode{InputMode::Mono};

FX_HOT_FUNC void processADCStereoInput(uint32_t start, uint32_t numFrames,
                                       bool tunerMuted) {
  const float32_t gain{tunerMuted ? 0.0f : Mixer::param.gainADCLeft};
  float32_t peak{0.0f};
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const float32_t leftRaw{static_cast<float32_t>(ADCRxBuffer[i]) *
                            Audio::Convert::Int32ToFloat};
    const float32_t rightRaw{static_cast<float32_t>(ADCRxBuffer[i + 1U]) *
                             Audio::Convert::Int32ToFloat};
    PitchTuner::pushAdcSample(0.5f * (leftRaw + rightRaw));

    const float32_t leftScaled{leftRaw * gain};
    const float32_t rightScaled{rightRaw * gain};
    const float32_t absL{std::fabs(leftScaled)};
    const float32_t absR{std::fabs(rightScaled)};
    const float32_t framePeak{(absL > absR) ? absL : absR};
    if (framePeak > peak) {
      peak = framePeak;
    }
    Mixer::chLeft[j] = leftScaled;
    Mixer::chRight[j] = rightScaled;
  }
  // Combined Stereo In meter reports peak on AdcL; AdcR stays idle.
  AudioMeter::submitBlockPeak(AudioMeter::Channel::AdcL, peak);
}

FX_HOT_FUNC void processADCMonoLeftChannelInput(uint32_t start,
                                                uint32_t numFrames,
                                                bool tunerMuted) {
  const float32_t gain{tunerMuted ? 0.0f : Mixer::param.gainADCLeft};
  float32_t peak{0.0f};
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const float32_t leftSample{static_cast<float32_t>(ADCRxBuffer[i]) *
                               Audio::Convert::Int32ToFloat};
    // Feed pre-FX dry instrument signal to tuner (no-op unless TUNE screen active).
    PitchTuner::pushAdcSample(leftSample);
    const float32_t scaled{leftSample * gain};
    const float32_t absVal{std::fabs(scaled)};
    if (absVal > peak) {
      peak = absVal;
    }
    Mixer::chLeft[j] = scaled;
    Mixer::chRight[j] = scaled;
  }
  AudioMeter::submitBlockPeak(AudioMeter::Channel::AdcL, peak);
}

FX_HOT_FUNC void processADCMonoRightChannelInput(uint32_t start,
                                                 uint32_t numFrames,
                                                 bool tunerMuted) {
  const float32_t gain{tunerMuted ? 0.0f : Mixer::param.gainADCRight};
  float32_t peak{0.0f};
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const float32_t rightSample{static_cast<float32_t>(ADCRxBuffer[i + 1U]) *
                                Audio::Convert::Int32ToFloat};
    const float32_t scaled{rightSample * gain};
    const float32_t absVal{std::fabs(scaled)};
    if (absVal > peak) {
      peak = absVal;
    }
    Mixer::chLeft[j] += scaled;
    Mixer::chRight[j] += scaled;
  }
  AudioMeter::submitBlockPeak(AudioMeter::Channel::AdcR, peak);
}

FX_HOT_FUNC void mixMainUSBAudio(uint32_t numFrames) {
  if (!UsbAudio::isSpeakerStreaming()) {
    return;
  }

  static std::array<int16_t, AudioConfig::FramesPerBlock * 2U> usbTemp{};

  // Always drain mainUSBRxBuffer via AudioResampler (even if muted) so
  // Feedback / ASRC tracking stays locked and the ring buffer never overruns.
  UsbAudio::processSpeakerBlock(usbTemp.data(), numFrames);

  const float32_t gainLeft{Mixer::param.gainMainUSB *
                           UsbAudio::getSpeakerGainLeft()};
  const float32_t gainRight{Mixer::param.gainMainUSB *
                            UsbAudio::getSpeakerGainRight()};
  if (gainLeft == 0.0f && gainRight == 0.0f) {
    return;
  }

  float32_t peak{0.0f};
  for (uint32_t j = 0U; j < numFrames; ++j) {
    const float32_t usbLeft{static_cast<float32_t>(usbTemp[j * 2U]) *
                            Audio::Convert::Int16ToFloat * gainLeft};
    const float32_t usbRight{static_cast<float32_t>(usbTemp[j * 2U + 1U]) *
                             Audio::Convert::Int16ToFloat * gainRight};
    const float32_t absL{std::fabs(usbLeft)};
    const float32_t absR{std::fabs(usbRight)};
    const float32_t framePeak{(absL > absR) ? absL : absR};
    if (framePeak > peak) {
      peak = framePeak;
    }
    Mixer::chLeft[j] += usbLeft;
    Mixer::chRight[j] += usbRight;
  }
  AudioMeter::submitBlockPeak(AudioMeter::Channel::UsbMain, peak);
}

FX_HOT_FUNC void mixFrontUSBAudio(uint32_t start, uint32_t numFrames) {
  if (!LinkSync::isFrontUsbLocked()) {
    return;
  }

  float32_t peak{0.0f};
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const int16_t usbLeftRaw{
        static_cast<int16_t>(frontUSBRxBuffer[i] & 0xFFFF)};
    const int16_t usbRightRaw{
        static_cast<int16_t>(frontUSBRxBuffer[i + 1U] & 0xFFFF)};
    const float32_t fadeGain{LinkSync::consumeFadeGain()};
    const float32_t totalGain{Mixer::param.gainFrontUSB * fadeGain};
    const float32_t usbLeft{static_cast<float32_t>(usbLeftRaw) *
                            Audio::Convert::Int16ToFloat * totalGain};
    const float32_t usbRight{static_cast<float32_t>(usbRightRaw) *
                             Audio::Convert::Int16ToFloat * totalGain};
    const float32_t absL{std::fabs(usbLeft)};
    const float32_t absR{std::fabs(usbRight)};
    const float32_t framePeak{(absL > absR) ? absL : absR};
    if (framePeak > peak) {
      peak = framePeak;
    }

    Mixer::chLeft[j] += usbLeft;
    Mixer::chRight[j] += usbRight;
  }
  AudioMeter::submitBlockPeak(AudioMeter::Channel::UsbFront, peak);
}

FX_HOT_FUNC void mixRearUSBAudio(uint32_t start, uint32_t numFrames) {
  if (!LinkSync::isRearUsbLocked()) {
    return;
  }

  float32_t peak{0.0f};
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const int16_t usbLeftRaw{static_cast<int16_t>(rearUSBRxBuffer[i] & 0xFFFF)};
    const int16_t usbRightRaw{
        static_cast<int16_t>(rearUSBRxBuffer[i + 1U] & 0xFFFF)};
    const float32_t fadeGain{LinkSync::consumeFadeGain(LinkSync::Channel::Rear)};
    const float32_t totalGain{Mixer::param.gainRearUSB * fadeGain};
    const float32_t usbLeft{static_cast<float32_t>(usbLeftRaw) *
                            Audio::Convert::Int16ToFloat * totalGain};
    const float32_t usbRight{static_cast<float32_t>(usbRightRaw) *
                             Audio::Convert::Int16ToFloat * totalGain};
    const float32_t absL{std::fabs(usbLeft)};
    const float32_t absR{std::fabs(usbRight)};
    const float32_t framePeak{(absL > absR) ? absL : absR};
    if (framePeak > peak) {
      peak = framePeak;
    }

    Mixer::chLeft[j] += usbLeft;
    Mixer::chRight[j] += usbRight;
  }
  AudioMeter::submitBlockPeak(AudioMeter::Channel::UsbRear, peak);
}

FX_HOT_FUNC void captureMainUSBAudio(uint32_t numFrames,
                                     float32_t masterScale) {
  if (!UsbAudio::isMicStreaming()) {
    return;
  }

  static std::array<int16_t, AudioConfig::FramesPerBlock * 2U> usbTxTemp{};

  const float32_t gainLeft{masterScale * UsbAudio::getMicGainLeft()};
  const float32_t gainRight{masterScale * UsbAudio::getMicGainRight()};

  for (uint32_t j = 0U; j < numFrames; ++j) {
    const float32_t leftSample{
        Audio::Convert::clampSample(Mixer::chLeft[j] * gainLeft)};
    const float32_t rightSample{
        Audio::Convert::clampSample(Mixer::chRight[j] * gainRight)};

    usbTxTemp[j * 2U] =
        static_cast<int16_t>(leftSample * Audio::Convert::FloatToInt16);
    usbTxTemp[j * 2U + 1U] =
        static_cast<int16_t>(rightSample * Audio::Convert::FloatToInt16);
  }

  mainUSBTxBuffer.write(usbTxTemp.data(), numFrames * 2U);
}

FX_HOT_FUNC void processOutput(uint32_t start, uint32_t numFrames) {
  float32_t peak{0.0f};
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const float32_t rawLeft{Mixer::chLeft[j] * Mixer::param.gainMaster};
    const float32_t rawRight{Mixer::chRight[j] * Mixer::param.gainMaster};
    const float32_t absL{std::fabs(rawLeft)};
    const float32_t absR{std::fabs(rawRight)};
    const float32_t framePeak{(absL > absR) ? absL : absR};
    if (framePeak > peak) {
      peak = framePeak;
    }

    const float32_t leftOut{Audio::Convert::clampSample(rawLeft)};
    const float32_t rightOut{Audio::Convert::clampSample(rawRight)};

    monitorTxBuffer[i] =
        static_cast<int32_t>(leftOut * Audio::Convert::FloatToInt32);
    monitorTxBuffer[i + 1U] =
        static_cast<int32_t>(rightOut * Audio::Convert::FloatToInt32);
  }
  AudioMeter::submitBlockPeak(AudioMeter::Channel::Master, peak);
}

FX_HOT_FUNC void processBlock(uint32_t start, uint32_t end) {
#if defined(STM32H723xx)
  const uint32_t blockStartCycles{DWT->CYCCNT};
#endif
  const uint32_t numSamples{end - start};
  const uint32_t numFrames{numSamples / 2U};
  const RecordSource recSrc{
      currentRecordSource.load(std::memory_order_relaxed)};
  const InputMode inMode{
      currentInputMode.load(std::memory_order_relaxed)};
  const bool tunerMuted{PitchTuner::isOutputMuted()};

  if (inMode == InputMode::Stereo) {
    processADCStereoInput(start, numFrames, tunerMuted);
  } else {
    processADCMonoLeftChannelInput(start, numFrames, tunerMuted);
    processADCMonoRightChannelInput(start, numFrames, tunerMuted);
  }
#if defined(STM32H723xx)
  const uint32_t fxStartCycles{DWT->CYCCNT};
#endif
  FX::processChain(Mixer::chLeft.data(), Mixer::chRight.data(), numFrames);
#if defined(STM32H723xx)
  const uint32_t fxElapsedCycles{DWT->CYCCNT - fxStartCycles};
#endif
  if (recSrc == RecordSource::AdcPostFx) {
    captureMainUSBAudio(numFrames, 1.0f);
  }
  mixMainUSBAudio(numFrames);
  mixFrontUSBAudio(start, numFrames);
  mixRearUSBAudio(start, numFrames);
  if (recSrc == RecordSource::MasterLoopback) {
    captureMainUSBAudio(numFrames, Mixer::param.gainMaster);
  }
  processOutput(start, numFrames);
#if defined(STM32H723xx)
  const uint32_t totalCycles{DWT->CYCCNT - blockStartCycles};
  FX::recordAudioBlockCycles(totalCycles, fxElapsedCycles,
                             SystemCoreClock / 1000U);
#endif
}
} // namespace

void onMainAdcHalfComplete() {
  processBlock(0U, AudioConfig::DMABufferSize / 2U);
}

void onMainAdcFullComplete() {
  processBlock(AudioConfig::DMABufferSize / 2U, AudioConfig::DMABufferSize);
}

void setRecordSource(RecordSource source) {
  currentRecordSource.store(source, std::memory_order_relaxed);
  gUsbAudioDbg.recordSource = static_cast<uint8_t>(source);
}

RecordSource getRecordSource() {
  return currentRecordSource.load(std::memory_order_relaxed);
}

void setInputMode(InputMode mode) {
  currentInputMode.store(mode, std::memory_order_relaxed);
}

InputMode getInputMode() {
  return currentInputMode.load(std::memory_order_relaxed);
}
} // namespace AudioPipeline
