/**
 * @file bass_fuzz.hpp
 * @brief 2x-oversampled high-gain bass fuzz with clean low-end blend.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <atomic>

class BassFuzz : public Effector {
public:
  explicit BassFuzz(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "BASS FUZZ"; }
  const char *shortName() const override { return "FUZ"; }
  EffectCategory category() const override { return EffectCategory::Drive; }
  size_t paramCount() const override { return 4U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;
  uint8_t dspCostUnits() const override { return 16U; }

private:
  static FX_HOT_INLINE float32_t fuzzShape(float32_t x, float32_t gain);

  float32_t sampleRate_;
  std::atomic<float32_t> fuzz_{0.6f};
  std::atomic<float32_t> toneHz_{1800.0f};
  std::atomic<float32_t> blend_{0.75f};
  std::atomic<float32_t> level_{1.0f};
  std::atomic<bool> needsToneUpdate_{true};

  FxDsp::BiquadStereo toneLpf_;

  float32_t prevInL_{0.0f}, prevInR_{0.0f};
  float32_t dcInL_{0.0f}, dcOutL_{0.0f};
  float32_t dcInR_{0.0f}, dcOutR_{0.0f};
};
