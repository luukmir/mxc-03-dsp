/**
 * @file phaser.hpp
 * @brief 4-stage stereo all-pass phaser with feedback.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <array>
#include <atomic>

class Phaser : public Effector {
public:
  explicit Phaser(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "PHASER"; }
  const char *shortName() const override { return "PHS"; }
  EffectCategory category() const override {
    return EffectCategory::Modulation;
  }
  size_t paramCount() const override { return 4U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;
  uint8_t dspCostUnits() const override { return 12U; }

private:
  static constexpr size_t kStages{4U};

  static FX_HOT_INLINE float32_t calcAllpassCoeff(float32_t freqHz,
                                                  float32_t sampleRate);

  float32_t sampleRate_;
  std::atomic<float32_t> rateHz_{0.5f};
  std::atomic<float32_t> depth_{0.7f};
  std::atomic<float32_t> feedback_{0.45f};
  std::atomic<float32_t> mix_{0.5f};

  std::array<float32_t, kStages> zL_{};
  std::array<float32_t, kStages> zR_{};
  float32_t fbL_{0.0f};
  float32_t fbR_{0.0f};
  float32_t lfoPhase_{0.0f};
};
