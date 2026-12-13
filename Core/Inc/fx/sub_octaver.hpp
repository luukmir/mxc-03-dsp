/**
 * @file sub_octaver.hpp
 * @brief Analog-style OC-2 sub-octaver (-1 oct & -2 oct) for bass.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <atomic>

class SubOctaver : public Effector {
public:
  explicit SubOctaver(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "OCTAVER"; }
  const char *shortName() const override { return "OCT"; }
  EffectCategory category() const override {
    return EffectCategory::PitchFilter;
  }
  size_t paramCount() const override { return 4U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;
  uint8_t dspCostUnits() const override { return 10U; }

private:
  float32_t sampleRate_;
  float32_t envAtt_{0.007f};
  float32_t envRel_{0.0006f};
  std::atomic<float32_t> dryLevel_{1.0f};
  std::atomic<float32_t> oct1Level_{0.6f};
  std::atomic<float32_t> oct2Level_{0.0f};
  std::atomic<float32_t> toneHz_{450.0f};
  std::atomic<bool> needsToneUpdate_{true};

  FxDsp::BiquadStereo trackLpf_;
  FxDsp::BiquadStereo subToneLpf_;

  float32_t env_{0.0f};
  bool schmittHigh_{false};
  int8_t div1Sign_{1};
  int8_t div2Sign_{1};
  uint8_t div1Edges_{0U};
};
