/**
 * @file link_sync.hpp
 * @brief Dual-channel I2S LinkSync receiver handshake and fade-in control
 *        for Front USB (SAI1_A) and Rear USB (SAI1_B) F411 bridges.
 */

#pragma once

#include "arm_math.h"
#include "audio_system.hpp"
#include <cstdint>

namespace LinkSync {
/** @brief Sub-MCU I2S LinkSync channel identifier. */
enum class Channel : uint8_t { Front = 0U, Rear = 1U, Count = 2U };

constexpr uint16_t DummyPatternLeft{0x96A5};
constexpr uint16_t DummyPatternRight{0x5A69};
constexpr uint32_t StableBlocksRequired{8};
constexpr uint32_t ReadyDrainTimeoutBlocks{64};
constexpr uint32_t LockCheckWords{32};
constexpr uint32_t UsbFadeInFrames{AudioConfig::SampleRate / 50U};
constexpr uint32_t FrontUsbFadeInFrames{UsbFadeInFrames};

/** @brief Runtime LinkSync state (visible to debugger Live Expressions). */
struct State {
  volatile uint32_t stableBlocks{0U};
  volatile uint32_t readyWaitBlocks{0U};
  volatile uint32_t readyAsserted{0U};
  volatile uint32_t lockAcquired{0U};
  volatile uint32_t f411ReadyWasAsserted{0U};
  volatile uint32_t fadeFrameIndex{0U};
  volatile uint32_t fadeActive{0U};
};

/** @brief Global Front USB LinkSync state instance. */
extern State gFrontState;
/** @brief Global Rear USB LinkSync state instance. */
extern State gRearState;
/** @brief Backward-compatible alias for Front USB LinkSync state. */
extern State &gState;

/** @brief Initialize both Front and Rear LinkSync GPIO outputs and states. */
void initialize();

/** @brief Sync initial F411 READY input states after peripheral startup. */
void syncInitialReadyState();

/** @brief Poll both F411 READY inputs in main loop and clear on disconnect. */
void pollDisconnect();

/**
 * @brief Analyze a received SAI1 half-buffer and advance handshake for channel.
 * @param ch LinkSync channel (Front or Rear).
 * @param start Start sample index in the channel's RX DMA buffer.
 */
void onBlockReceived(Channel ch, uint32_t start);

/** @brief Convenience wrapper for Front USB (SAI1_A) RX callback. */
void onFrontUsbBlockReceived(uint32_t start);

/** @brief Convenience wrapper for Rear USB (SAI1_B) RX callback. */
void onRearUsbBlockReceived(uint32_t start);

/** @brief Query whether stream lock is currently acquired for channel. */
bool isLocked(Channel ch);

/** @brief Query whether Front USB stream lock is currently acquired. */
bool isFrontUsbLocked();

/** @brief Query whether Rear USB stream lock is currently acquired. */
bool isRearUsbLocked();

/**
 * @brief Return per-frame fade-in multiplier in [0.0f, 1.0f] and advance ramp.
 * @param ch LinkSync channel (defaults to Front for compatibility).
 * @return Linear fade gain.
 */
float32_t consumeFadeGain(Channel ch = Channel::Front);
} // namespace LinkSync
