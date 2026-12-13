/**
 * @file cabinet_sim.hpp
 * @brief Lightweight bass cabinet IR simulator (32-tap CMSIS-DSP FIR + voicing).
 */

#pragma once

#include "audio/audio_system.hpp"
#include "fx/effector.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <array>
#include <atomic>

class CabinetSim : public Effector {
public:
  static constexpr uint16_t kNumTaps{32U};
  static constexpr size_t kNumCabTypes{4U};

  explicit CabinetSim(float32_t sampleRate);

  void process(float32_t *pLeft, float32_t *pRight,
               uint32_t numFrames) override;

  const char *name() const override { return "CABINET SIM"; }
  const char *shortName() const override { return "CAB"; }
  EffectCategory category() const override { return EffectCategory::PreampEq; }
  size_t paramCount() const override { return 4U; }
  EffectParamDesc paramDesc(size_t index) const override;
  float32_t getParam(size_t index) const override;
  void setParam(size_t index, float32_t value) override;
  const char *formatParamValue(size_t index, float32_t value, char *buf,
                               size_t bufSize) const override;
  void resetDefaults() override;
  void resetState() override;
  uint8_t dspCostUnits() const override { return 22U; }

private:
  void updateVoicing();

  float32_t sampleRate_;
  std::atomic<uint8_t> cabType_{0U};
  std::atomic<float32_t> resoDb_{0.0f};
  std::atomic<float32_t> hornDb_{0.0f};
  std::atomic<float32_t> level_{1.0f};
  std::atomic<bool> needsUpdate_{true};

  arm_fir_instance_f32 firL_{};
  arm_fir_instance_f32 firR_{};
  std::array<float32_t, kNumTaps + AudioConfig::FramesPerBlock - 1U> stateL_{};
  std::array<float32_t, kNumTaps + AudioConfig::FramesPerBlock - 1U> stateR_{};

  FxDsp::BiquadStereo subHpf_;
  FxDsp::BiquadStereo cabReso_;
  FxDsp::BiquadStereo cabScoop_;
  FxDsp::BiquadStereo hornShelf_;
};
