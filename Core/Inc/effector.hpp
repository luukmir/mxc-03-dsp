/**
 * @file effector.hpp
 * @brief Base interface and self-describing parameter metadata for audio effects.
 */

#pragma once

#include "arm_math.h"
#include <cstddef>
#include <cstdint>

/** @brief Self-describing metadata for one adjustable effect parameter. */
struct EffectParamDesc {
  const char *name;  ///< Short uppercase label (e.g. "BASS", "SENS", "MIX")
  const char *unit;  ///< Display unit suffix (e.g. "dB", "%", "")
  float32_t minVal;  ///< Minimum UI value
  float32_t maxVal;  ///< Maximum UI value
  float32_t step;    ///< Encoder detent step size
  uint8_t decimals;  ///< Number of fractional digits to format (0 or 1)
};

/**
 * @brief Abstract base class for block-based stereo effects.
 */
class Effector {
public:
  /** @brief Virtual destructor. */
  virtual ~Effector() = default;

  /**
   * @brief Process one block of stereo audio in-place (called from audio ISR).
   * @param pLeft Pointer to left-channel frame buffer.
   * @param pRight Pointer to right-channel frame buffer.
   * @param numFrames Number of frames in the block.
   */
  virtual void process(float32_t *pLeft, float32_t *pRight,
                       uint32_t numFrames) = 0;

  /** @brief Full display name (e.g. "BASS PREAMP"). */
  virtual const char *name() const = 0;

  /** @brief 3-character chain badge label (e.g. "PRE", "WAH"). */
  virtual const char *shortName() const = 0;

  /** @brief Number of user-editable parameters. */
  virtual size_t paramCount() const { return 0U; }

  /** @brief Get metadata descriptor for parameter at @p index. */
  virtual EffectParamDesc paramDesc(size_t index) const {
    (void)index;
    return EffectParamDesc{"---", "", 0.0f, 1.0f, 0.1f, 1U};
  }

  /** @brief Get current parameter value in UI units. */
  virtual float32_t getParam(size_t index) const {
    (void)index;
    return 0.0f;
  }

  /** @brief Set parameter value in UI units (clamped & thread-safe with ISR). */
  virtual void setParam(size_t index, float32_t value) {
    (void)index;
    (void)value;
  }

  /** @brief Restore all parameters of this effect to factory defaults. */
  virtual void resetDefaults() {}
};
