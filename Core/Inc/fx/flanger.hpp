/**
 * @file flanger.hpp
 * @brief Classic bipolar-feedback stereo flanger.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <array>
#include <atomic>

class Flanger : public Effector {
public:
  explicit Flanger(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "FLANGER"; }
  const char *shortName() const override { return "FLG"; }
  EffectCategory category() const override {
    return EffectCategory::Modulation;
  }
  size_t paramCount() const override { return 5U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;

private:
  static constexpr uint32_t kBufSize{1024U}; // 21.3 ms @ 48 kHz (4 KB)
  static constexpr uint32_t kBufMask{kBufSize - 1U};

  inline FX_HOT_FUNC float32_t readFrac(float32_t delaySamples) const;

  float32_t sampleRate_;
  std::atomic<float32_t> rateHz_{0.4f};
  std::atomic<float32_t> depth_{0.6f};
  std::atomic<float32_t> feedback_{0.45f};
  std::atomic<float32_t> manualMs_{2.5f};
  std::atomic<float32_t> mix_{0.5f};

  std::array<float32_t, kBufSize> delayBuf_{};
  uint32_t writeIdx_{0U};
  float32_t lfoPhase_{0.0f};
  float32_t fbSample_{0.0f};
};
