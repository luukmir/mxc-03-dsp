/**
 * @file stereo_chorus.hpp
 * @brief Bass-friendly stereo chorus with wet high-pass filter and 90-deg LFO.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <array>
#include <atomic>

class StereoChorus : public Effector {
public:
  explicit StereoChorus(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "CHORUS"; }
  const char *shortName() const override { return "CHO"; }
  EffectCategory category() const override {
    return EffectCategory::Modulation;
  }
  size_t paramCount() const override { return 4U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;

private:
  static constexpr uint32_t kBufSize{2048U}; // 42.6 ms @ 48 kHz (8 KB)
  static constexpr uint32_t kBufMask{kBufSize - 1U};

  inline FX_HOT_FUNC float32_t readFrac(float32_t delaySamples) const;

  float32_t sampleRate_;
  std::atomic<float32_t> rateHz_{0.8f};
  std::atomic<float32_t> depth_{0.5f};
  std::atomic<float32_t> hpfHz_{120.0f};
  std::atomic<float32_t> mix_{0.45f};
  std::atomic<bool> needsHpfUpdate_{true};

  FxDsp::BiquadStereo wetHpf_;
  std::array<float32_t, kBufSize> delayBuf_{};
  uint32_t writeIdx_{0U};
  float32_t lfoPhase_{0.0f};
};
