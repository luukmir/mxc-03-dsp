/**
 * @file tremolo.hpp
 * @brief Stereo amplitude tremolo / auto-panner with variable wave shape.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <atomic>

class Tremolo : public Effector {
public:
  explicit Tremolo(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "TREMOLO"; }
  const char *shortName() const override { return "TRM"; }
  EffectCategory category() const override {
    return EffectCategory::Modulation;
  }
  size_t paramCount() const override { return 4U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;
  uint8_t dspCostUnits() const override { return 6U; }

private:
  static FX_HOT_INLINE float32_t shapeWave(float32_t phase01, float32_t shape);

  float32_t sampleRate_;
  std::atomic<float32_t> rateHz_{4.0f};
  std::atomic<float32_t> depth_{0.65f};
  std::atomic<float32_t> spread_{0.0f};
  std::atomic<float32_t> shape_{0.0f};

  float32_t lfoPhase_{0.0f};
};
