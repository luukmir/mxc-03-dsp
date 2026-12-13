/**
 * @file usb_audio_app.hpp
 * @brief TinyUSB UAC 1.0 Full-Duplex control state, audio streaming hooks, and
 * Live Expressions diagnostics.
 */

#pragma once

#include <cstdint>

namespace UsbAudio {
constexpr int16_t VolumeMinDb256{-20480}; // -80.0 dB (1/256 dB units)
constexpr int16_t VolumeMaxDb256{0};      //   0.0 dB (unity gain at 100%)
constexpr int16_t VolumeResDb256{128};    //   0.5 dB

/** @brief Diagnostic snapshot for STM32CubeIDE Live Expressions. */
struct DebugState {
  // USB device & UAC control state
  volatile uint32_t mounted{0U};
  volatile uint32_t suspended{0U};
  volatile uint32_t mountCnt{0U};
  volatile uint32_t umountCnt{0U};
  volatile uint32_t spkAlt{0U};
  volatile uint32_t micAlt{0U};
  volatile uint32_t setItfCnt{0U};
  volatile uint32_t closeEpCnt{0U};
  volatile uint32_t ctrlGetCnt{0U};
  volatile uint32_t ctrlSetCnt{0U};
  volatile uint32_t ctrlUnsupportedCnt{0U};
  volatile uint8_t lastUnsupportedEntity{0U};
  volatile uint8_t lastUnsupportedSel{0U};
  volatile uint8_t lastUnsupportedReq{0U};
  volatile uint8_t spkMuteMaster{0U};
  volatile int16_t spkVolMasterDb256{0};
  volatile uint8_t micMuteMaster{0U};
  volatile int16_t micVolMasterDb256{0};
  volatile uint32_t currentSampleRate{48000U};

  // Speaker playback (ISO OUT) & Explicit Feedback (ISO IN 10.14)
  volatile uint32_t rxPacketCnt{0U};
  volatile uint32_t rxNonZeroPacketCnt{0U};
  volatile uint32_t rxZlpCnt{0U};
  volatile uint32_t rxBytesTotal{0U};
  volatile uint32_t rxAvailFrames{0U};
  volatile uint32_t rxOverrunCnt{0U};
  volatile uint32_t rxUnderrunCnt{0U};
  volatile uint32_t tim4Diff32ms{0U};
  volatile uint32_t measuredHz{48000U};
  volatile uint32_t fbValueQ16{48U << 16};
  volatile int32_t fbTrimQ16{0};

  // Microphone recording (ISO IN)
  volatile uint32_t txPacketCnt{0U};
  volatile uint32_t txNonZeroPacketCnt{0U};
  volatile uint32_t txBytesTotal{0U};
  volatile uint16_t txLastPacketBytes{0U};
  volatile uint32_t txAvailFrames{0U};
  volatile uint32_t txOverrunCnt{0U};
  volatile uint32_t txUnderrunCnt{0U};
  volatile uint8_t recordSource{0U}; // 0: AdcPostFx, 1: MasterLoopback
};

/** @brief Query whether Speaker (OUT) interface is active (Alt 1). */
bool isSpeakerStreaming();

/** @brief Query whether Microphone (IN) interface is active (Alt 1). */
bool isMicStreaming();

/** @brief Query effective Speaker mute state (master or both channels muted). */
bool isSpeakerMuted();

/** @brief Query effective Microphone mute state (master or both channels muted). */
bool isMicMuted();

/** @brief Get Speaker master volume in 1/256 dB units. */
int16_t getSpeakerVolumeDb256();

/** @brief Get Microphone master volume in 1/256 dB units. */
int16_t getMicVolumeDb256();

/** @brief Get precomputed linear gain [0.0, 1.0] for Speaker Left channel. */
float getSpeakerGainLeft();

/** @brief Get precomputed linear gain [0.0, 1.0] for Speaker Right channel. */
float getSpeakerGainRight();

/** @brief Get precomputed linear gain [0.0, 1.0] for Microphone Left channel. */
float getMicGainLeft();

/** @brief Get precomputed linear gain [0.0, 1.0] for Microphone Right channel. */
float getMicGainRight();

/**
 * @brief Consume one 1 ms stereo speaker block from mainUSBRxBuffer through the
 * software ASRC / Feedback auto-detector (bit-exact bypass for PC/Apple hosts,
 * 4-point Hermite ASRC for Feedback-ignoring console hosts).
 * @param outInterleaved Destination buffer (numFrames * 2 int16 samples).
 * @param numFrames Number of stereo frames to generate (e.g. 48).
 */
void processSpeakerBlock(int16_t *outInterleaved, uint32_t numFrames);
} // namespace UsbAudio

/** @brief Global diagnostic variable for STM32CubeIDE Live Expressions. */
extern UsbAudio::DebugState gUsbAudioDbg;
