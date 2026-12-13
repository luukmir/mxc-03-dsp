/**
 * @file hall_reverb.hpp
 * @brief 4x4 Hadamard FDN stereo hall reverb with pre-delay and wet low-cut.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <array>
#include <atomic>

class HallReverb : public Effector {
public:
  explicit HallReverb(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "REVERB"; }
  const char *shortName() const override { return "REV"; }
  EffectCategory category() const override { return EffectCategory::Spatial; }
  size_t paramCount() const override { return 5U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;
  uint8_t dspCostUnits() const override { return 28U; }

private:
  // Mutually prime FDN delay line lengths (~31..64 ms @ 48 kHz, ~36 KB float)
  static constexpr uint32_t kLen0{1499U};
  static constexpr uint32_t kLen1{1997U};
  static constexpr uint32_t kLen2{2503U};
  static constexpr uint32_t kLen3{3079U};
  static constexpr uint32_t kPreDelayMax{2400U}; // 50 ms @ 48 kHz (4.8 KB Q1.14)

  void updateDerivedParams();

  float32_t sampleRate_;
  std::atomic<float32_t> decaySec_{2.0f};
  std::atomic<float32_t> dampHz_{4500.0f};
  std::atomic<float32_t> loCutHz_{160.0f};
  std::atomic<float32_t> preDelayMs_{15.0f};
  std::atomic<float32_t> mix_{0.3f};
  std::atomic<bool> needsUpdate_{true};

  // Cached per-parameter coefficients (zero powf/expf/sinf/cosf in steady-state ISR)
  float32_t g0_{0.85f}, g1_{0.81f}, g2_{0.77f}, g3_{0.73f};
  float32_t lpCoeff_{0.45f};
  uint32_t preDelaySamples_{720U};

  FxDsp::BiquadStereo wetHpf_;

  std::array<int16_t, kPreDelayMax> preDelayBuf_{};
  uint32_t preIdx_{0U};

  std::array<float32_t, kLen0> line0_{};
  std::array<float32_t, kLen1> line1_{};
  std::array<float32_t, kLen2> line2_{};
  std::array<float32_t, kLen3> line3_{};
  uint32_t idx0_{0U}, idx1_{0U}, idx2_{0U}, idx3_{0U};
  std::array<float32_t, 4> dampState_{};
};
