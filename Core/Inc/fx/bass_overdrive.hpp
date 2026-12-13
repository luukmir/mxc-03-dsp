/**
 * @file bass_overdrive.hpp
 * @brief 2x-oversampled asymmetric tube-style bass overdrive with clean blend.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <atomic>

class BassOverdrive : public Effector {
public:
  explicit BassOverdrive(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "OVERDRIVE"; }
  const char *shortName() const override { return "DRV"; }
  EffectCategory category() const override { return EffectCategory::Drive; }
  size_t paramCount() const override { return 4U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;
  uint8_t dspCostUnits() const override { return 16U; }

private:
  static FX_HOT_INLINE float32_t shapeSample(float32_t x, float32_t drive);

  float32_t sampleRate_;
  std::atomic<float32_t> drive_{0.45f};
  std::atomic<float32_t> toneHz_{2400.0f};
  std::atomic<float32_t> blend_{0.65f};
  std::atomic<float32_t> level_{1.0f};
  std::atomic<bool> needsToneUpdate_{true};

  FxDsp::BiquadStereo preHpf_;
  FxDsp::BiquadStereo toneLpf_;

  float32_t prevInL_{0.0f}, prevInR_{0.0f};
  float32_t dcInL_{0.0f}, dcOutL_{0.0f};
  float32_t dcInR_{0.0f}, dcOutR_{0.0f};
};
