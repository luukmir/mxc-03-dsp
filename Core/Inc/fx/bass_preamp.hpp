/**
 * @file bass_preamp.hpp
 * @brief Bass preamp effect with low/high shelf EQ and volume control.
 */

#pragma once

#include "arm_math.h"
#include "fx/effector.hpp"
#include <algorithm>
#include <array>
#include <atomic>

/**
 * @brief Preamp effect for bass tone shaping.
 */
class BassPreAmp : public Effector {
public:
  /**
   * @brief Construct BassPreAmp instance.
   * @param sampleRate Audio sample rate in Hz.
   */
  BassPreAmp(float sampleRate) : sampleRate_(sampleRate) {
    arm_biquad_cascade_df1_init_f32(&bassL_, 1, coeffsBass_.data(),
                                    stateBassL_.data());
    arm_biquad_cascade_df1_init_f32(&bassR_, 1, coeffsBass_.data(),
                                    stateBassR_.data());
    arm_biquad_cascade_df1_init_f32(&trebleL_, 1, coeffsTreble_.data(),
                                    stateTrebleL_.data());
    arm_biquad_cascade_df1_init_f32(&trebleR_, 1, coeffsTreble_.data(),
                                    stateTrebleR_.data());
    updateCoeffs();
    needsUpdate_.store(false, std::memory_order_relaxed);
  }

  /** @brief Set normalized bass knob value [0.0, 1.0]. */
  void setBass(float value) {
    rawBass_.store(clampValue(value, 0.0f, 1.0f), std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
  }
  /** @brief Set normalized treble knob value [0.0, 1.0]. */
  void setTreble(float value) {
    rawTreble_.store(clampValue(value, 0.0f, 1.0f), std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
  }
  /** @brief Set output volume scalar [0.0, 1.5]. */
  void setVolume(float value) {
    rawVolume_.store(clampValue(value, 0.0f, 1.5f), std::memory_order_relaxed);
  }

  /** @copydoc Effector::process */
  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "BASS PREAMP"; }
  const char *shortName() const override { return "PRE"; }
  EffectCategory category() const override { return EffectCategory::PreampEq; }
  size_t paramCount() const override { return 3U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override {
    setBass(0.6f);
    setTreble(0.5f);
    setVolume(1.0f);
  }
  void resetState() override {
    stateBassL_.fill(0.0f);
    stateBassR_.fill(0.0f);
    stateTrebleL_.fill(0.0f);
    stateTrebleR_.fill(0.0f);
  }
  uint8_t dspCostUnits() const override { return 8U; }

private:
  struct EffectorSpecs {
    static constexpr float32_t kBassFrequency{60.0f};
    static constexpr float32_t kTrebleFrequency{4000.0f};
    static constexpr float32_t kBassQ{0.9f};
    static constexpr float32_t kTrebleQ{0.707f};
    static constexpr float32_t kMaxBoostDB{18.0f};
  };

  static float32_t clampValue(float32_t v, float32_t lo, float32_t hi) {
    return std::max(lo, std::min(hi, v));
  }

  float32_t sampleRate_;
  std::atomic<float32_t> rawBass_{0.6f};
  std::atomic<float32_t> rawTreble_{0.5f};
  std::atomic<float32_t> rawVolume_{1.0f};
  std::atomic<bool> needsUpdate_{true};

  arm_biquad_casd_df1_inst_f32 bassL_, bassR_;
  arm_biquad_casd_df1_inst_f32 trebleL_, trebleR_;

  std::array<float32_t, 5> coeffsBass_{};
  std::array<float32_t, 5> coeffsTreble_{};

  std::array<float32_t, 4> stateBassL_{}, stateBassR_{};
  std::array<float32_t, 4> stateTrebleL_{}, stateTrebleR_{};

  /** @brief Recompute filter coefficients from current knob values. */
  void updateCoeffs();
  static void calcLowShelf(float *coeffs, float fs, float f0, float Q,
                           float gainDB);
  static void calcHighShelf(float *coeffs, float fs, float f0, float Q,
                            float gainDB);
};
