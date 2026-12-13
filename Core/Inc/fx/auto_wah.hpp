/**
 * @file auto_wah.hpp
 * @brief Envelope-following auto-wah effect with self-describing UI metadata.
 */

#pragma once

#include "audio/audio_system.hpp"
#include "fx/effector.hpp"
#include <algorithm>
#include <array>
#include <atomic>

/**
 * @brief Envelope-following auto-wah effect.
 */
class AutoWah : public Effector {
public:
  /**
   * @brief Construct AutoWah instance.
   * @param sampleRate Audio sample rate in Hz.
   */
  AutoWah(float32_t sampleRate) : sampleRate_(sampleRate) {
    updateFilter(minHz_.load(std::memory_order_relaxed),
                 resonance_.load(std::memory_order_relaxed));
    arm_biquad_cascade_df1_init_f32(&filterL_, 1, coeffs_.data(),
                                    stateL_.data());
    arm_biquad_cascade_df1_init_f32(&filterR_, 1, coeffs_.data(),
                                    stateR_.data());
  }

  /** @brief Set envelope sensitivity. */
  void setSensitivity(float32_t sens) {
    sensitivity_.store(clampValue(sens, 1.0f, 15.0f),
                       std::memory_order_relaxed);
  }
  /** @brief Set filter resonance (Q-like parameter). */
  void setResonance(float32_t q) {
    resonance_.store(clampValue(q, 0.7f, 8.0f), std::memory_order_relaxed);
  }
  /** @brief Set wet/dry mix ratio [0.0, 1.0]. */
  void setMix(float32_t mix) {
    mix_.store(clampValue(mix, 0.0f, 1.0f), std::memory_order_relaxed);
  }
  /** @brief Set output makeup gain [0.5, 2.0]. */
  void setMakeUpGain(float32_t gain) {
    makeUpGain_.store(clampValue(gain, 0.5f, 2.0f), std::memory_order_relaxed);
  }
  /**
   * @brief Set wah sweep frequency range.
   */
  void setRange(float32_t minHz, float32_t maxHz) {
    minHz_.store(minHz, std::memory_order_relaxed);
    maxHz_.store(maxHz, std::memory_order_relaxed);
  }

  /** @copydoc Effector::process */
  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "AUTO WAH"; }
  const char *shortName() const override { return "WAH"; }
  EffectCategory category() const override {
    return EffectCategory::PitchFilter;
  }
  size_t paramCount() const override { return 4U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override {
    setSensitivity(6.0f);
    setResonance(3.0f);
    setMix(1.0f);
    setMakeUpGain(1.5f);
  }
  void resetState() override {
    envelope_ = 0.0f;
    lastCutoff_ = -1.0f;
    lastResonance_ = -1.0f;
    stateL_.fill(0.0f);
    stateR_.fill(0.0f);
  }
  uint8_t dspCostUnits() const override { return 12U; }

private:
  static float32_t clampValue(float32_t v, float32_t lo, float32_t hi) {
    return std::max(lo, std::min(hi, v));
  }

  float32_t sampleRate_{AudioConfig::SampleRate};
  std::atomic<float32_t> sensitivity_{6.0f};
  std::atomic<float32_t> resonance_{3.0f};
  std::atomic<float32_t> mix_{1.0f};
  std::atomic<float32_t> minHz_{150.0f};
  std::atomic<float32_t> maxHz_{6000.0f};
  std::atomic<float32_t> makeUpGain_{1.5f};

  float32_t envelope_{0.0f};
  float32_t lastCutoff_{-1.0f};
  float32_t lastResonance_{-1.0f};

  arm_biquad_casd_df1_inst_f32 filterL_, filterR_;

  std::array<float32_t, 4> stateL_{}, stateR_{};
  std::array<float32_t, 5> coeffs_{};

  void updateFilter(float32_t cutoffHz, float32_t resonance);
};
