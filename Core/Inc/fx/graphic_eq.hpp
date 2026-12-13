/**
 * @file graphic_eq.hpp
 * @brief 3-band semi-parametric bass EQ (Low Shelf / Sweepable Mid / High Shelf).
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <atomic>

class GraphicEq : public Effector {
public:
  explicit GraphicEq(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "3-BAND EQ"; }
  const char *shortName() const override { return "EQ3"; }
  EffectCategory category() const override { return EffectCategory::PreampEq; }
  size_t paramCount() const override { return 5U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;
  uint8_t dspCostUnits() const override { return 10U; }

private:
  void updateFilters();

  float32_t sampleRate_;
  std::atomic<float32_t> lowDb_{0.0f};
  std::atomic<float32_t> midDb_{0.0f};
  std::atomic<float32_t> midFreqHz_{650.0f};
  std::atomic<float32_t> highDb_{0.0f};
  std::atomic<float32_t> level_{1.0f};
  std::atomic<bool> needsUpdate_{true};

  FxDsp::BiquadStereo lowShelf_;
  FxDsp::BiquadStereo midPeak_;
  FxDsp::BiquadStereo highShelf_;
};
