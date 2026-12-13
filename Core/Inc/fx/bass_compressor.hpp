/**
 * @file bass_compressor.hpp
 * @brief Soft-knee stereo-linked bass compressor with parallel blend & GR meter.
 */

#pragma once

#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <atomic>

class BassCompressor : public Effector {
public:
  explicit BassCompressor(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "COMPRESSOR"; }
  const char *shortName() const override { return "CMP"; }
  EffectCategory category() const override { return EffectCategory::Dynamics; }
  size_t paramCount() const override { return 6U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  void resetDefaults() override;
  void resetState() override;

  /** @brief Latest gain reduction in dB (<= 0.0f). */
  float32_t getMeterValue() const override {
    return gainReductionDb_.load(std::memory_order_relaxed);
  }
  uint8_t dspCostUnits() const override { return 14U; }

private:
  static constexpr float32_t kKneeWidthDb{6.0f};

  void updateDerivedParams();

  float32_t sampleRate_;
  std::atomic<float32_t> thresholdDb_{-18.0f};
  std::atomic<float32_t> ratio_{4.0f};
  std::atomic<float32_t> attackMs_{10.0f};
  std::atomic<float32_t> releaseMs_{120.0f};
  std::atomic<float32_t> makeupDb_{4.0f};
  std::atomic<float32_t> mix_{1.0f};
  std::atomic<bool> needsUpdate_{true};
  std::atomic<float32_t> gainReductionDb_{0.0f};

  // Cached coefficients (zero expf in steady-state ISR)
  float32_t attCoeff_{0.002f};
  float32_t relCoeff_{0.0002f};
  float32_t blockAtt_{0.1f};
  float32_t blockRel_{0.01f};
  float32_t makeupLin_{1.58f};
  float32_t kneeEntryLin_{0.09f};

  float32_t envLin_{0.0f};
  float32_t smoothedGain_{1.0f};
};
