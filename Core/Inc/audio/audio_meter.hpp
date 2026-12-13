/**
 * @file audio_meter.hpp
 * @brief Lock-free 6-channel audio level meter with dB ballistics and peak hold.
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace AudioMeter {
/** @brief Metered audio channels matching the 6 mixer strips. */
enum class Channel : uint8_t {
  AdcL = 0U,
  AdcR = 1U,
  UsbMain = 2U,
  UsbFront = 3U,
  UsbRear = 4U,
  Master = 5U,
  Count = 6U
};

constexpr size_t ChannelCount{static_cast<size_t>(Channel::Count)};

/** @brief UI-ready meter readout for one channel. */
struct DisplayValue {
  float levelNorm{0.0f}; ///< Normalized meter bar [0.0, 1.0] (-48..0 dB)
  float peakNorm{0.0f};  ///< Normalized peak-hold marker [0.0, 1.0]
  float levelDb{-60.0f}; ///< Smoothed level in dBFS
  bool clipping{false};  ///< True while clip indicator is latched
};

/** @brief Reset all meter states. */
void initialize();

/**
 * @brief Submit block peak amplitude from the 1 ms audio ISR (lock-free).
 * @param ch Channel identifier.
 * @param peakLinear Maximum absolute sample value in the current block.
 */
void submitBlockPeak(Channel ch, float peakLinear);

/**
 * @brief Advance meter ballistics, peak hold, and clip timers (main loop).
 * @param nowMs Current system tick in milliseconds (HAL_GetTick).
 */
void update(uint32_t nowMs);

/** @brief Get current smoothed readout for a channel (main loop). */
DisplayValue getDisplay(Channel ch);

/** @brief Return true if any channel currently has an active clip latch. */
bool isAnyClipping();
} // namespace AudioMeter
