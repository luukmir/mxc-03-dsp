/**
 * @file noise_gate.hpp
 * @brief Hysteresis noise gate with attack, hold, release, and attenuation range.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <atomic>

class NoiseGate : public Effector {
public:
  explicit NoiseGate(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "NOISE GATE"; }
  const char *shortName() const override { return "GAT"; }
  EffectCategory category() const override { return EffectCategory::Dynamics; }
  size_t paramCount() const override { return 5U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;
  float32_t getMeterValue() const override {
    return gateOpen_.load(std::memory_order_relaxed);
  }
  uint8_t dspCostUnits() const override { return 8U; }

private:
  static constexpr float32_t kHysteresisDb{4.0f};

  void updateDerivedParams();

  float32_t sampleRate_;
  std::atomic<float32_t> thresholdDb_{-50.0f};
  std::atomic<float32_t> rangeDb_{-60.0f};
  std::atomic<float32_t> attackMs_{3.0f};
  std::atomic<float32_t> holdMs_{50.0f};
  std::atomic<float32_t> releaseMs_{120.0f};
  std::atomic<bool> needsUpdate_{true};
  std::atomic<float32_t> gateOpen_{1.0f};

  // Cached linear/time constants (zero powf/expf in steady-state ISR)
  float32_t openThresh_{0.003f};
  float32_t closeThresh_{0.002f};
  float32_t floorGain_{0.001f};
  float32_t attCoeff_{0.01f};
  float32_t relCoeff_{0.001f};
  float32_t detRel_{0.002f};
  uint32_t holdSamples_{2400U};

  float32_t envPeak_{0.0f};
  float32_t currentGain_{1.0f};
  uint32_t holdSamplesRemaining_{0U};
  bool isOpen_{false};
};
