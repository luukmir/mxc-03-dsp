/**
 * @file stereo_delay.hpp
 * @brief Stereo / ping-pong delay (up to 650 ms, Q1.14 line) with feedback tone.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <array>
#include <atomic>

class StereoDelay : public Effector {
public:
  explicit StereoDelay(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "DELAY"; }
  const char *shortName() const override { return "DLY"; }
  EffectCategory category() const override { return EffectCategory::Spatial; }
  size_t paramCount() const override { return 5U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;
  uint8_t dspCostUnits() const override { return 24U; }

private:
  static constexpr uint32_t kBufSize{32768U}; // 682.6 ms @ 48 kHz (64 KB Q1.14)
  static constexpr uint32_t kBufMask{kBufSize - 1U};

  void updateDerivedParams();

  float32_t sampleRate_;
  std::atomic<float32_t> timeMs_{320.0f};
  std::atomic<float32_t> feedback_{0.4f};
  std::atomic<float32_t> toneHz_{3600.0f};
  std::atomic<float32_t> pingPong_{0.5f};
  std::atomic<float32_t> mix_{0.35f};
  std::atomic<bool> needsUpdate_{true};

  float32_t targetDelaySamples_{15360.0f};
  float32_t lpCoeff_{0.38f};
  float32_t slewCoeff_{0.0007f};

  std::array<int16_t, kBufSize> delayBuf_{};
  uint32_t writeIdx_{0U};
  float32_t smoothedDelaySamples_{15360.0f};
  float32_t toneState_{0.0f};
};
