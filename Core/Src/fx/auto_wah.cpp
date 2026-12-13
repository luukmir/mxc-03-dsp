/**
 * @file auto_wah.cpp
 * @brief Envelope-following auto-wah effect implementation.
 */

#include "fx/auto_wah.hpp"
#include "arm_math.h"
#include "fx/fx_dsp_utils.hpp"
#include <array>
#include <cmath>

EffectParamDesc AutoWah::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"SENS", "", 1.0f, 15.0f, 0.5f, 1U};
  case 1U:
    return EffectParamDesc{"RESO", "", 0.7f, 8.0f, 0.3f, 1U};
  case 2U:
    return EffectParamDesc{"MIX", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 3U:
    return EffectParamDesc{"GAIN", "%", 50.0f, 200.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t AutoWah::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return sensitivity_.load(std::memory_order_relaxed);
  case 1U:
    return resonance_.load(std::memory_order_relaxed);
  case 2U:
    return mix_.load(std::memory_order_relaxed) * 100.0f;
  case 3U:
    return makeUpGain_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void AutoWah::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    setSensitivity(value);
    break;
  case 1U:
    setResonance(value);
    break;
  case 2U:
    setMix(value / 100.0f);
    break;
  case 3U:
    setMakeUpGain(value / 100.0f);
    break;
  default:
    break;
  }
}

FX_HOT_FUNC void AutoWah::process(float32_t *pLeft, float32_t *pRight,
                                  uint32_t numFrames) {
  static std::array<float32_t, AudioConfig::FramesPerBlock> dryL{}, dryR{};
  float32_t * __restrict dL{dryL.data()};
  float32_t * __restrict dR{dryR.data()};
  const uint32_t frames{
      (numFrames <= AudioConfig::FramesPerBlock) ? numFrames
                                                 : AudioConfig::FramesPerBlock};

  float32_t maxInThisBlock{0.0f};
  for (uint32_t i = 0U; i < frames; ++i) {
    const float32_t l{pLeft[i]};
    const float32_t r{pRight[i]};
    dL[i] = l;
    dR[i] = r;
    const float32_t absL{std::fabs(l)};
    const float32_t absR{std::fabs(r)};
    const float32_t peak{(absL > absR) ? absL : absR};
    if (peak > maxInThisBlock) {
      maxInThisBlock = peak;
    }
  }

  const float32_t sens{sensitivity_.load(std::memory_order_relaxed)};
  const float32_t reso{resonance_.load(std::memory_order_relaxed)};
  const float32_t minHz{minHz_.load(std::memory_order_relaxed)};
  const float32_t maxHz{maxHz_.load(std::memory_order_relaxed)};
  const float32_t wetMixRate{mix_.load(std::memory_order_relaxed)};
  const float32_t makeUp{makeUpGain_.load(std::memory_order_relaxed)};

  const float32_t target{maxInThisBlock * sens};
  if (target > envelope_) {
    envelope_ = 0.7f * envelope_ + 0.3f * target;
  } else {
    envelope_ = 0.99f * envelope_ + 0.01f * target;
  }
  envelope_ = FxDsp::flushDenormal(envelope_);
  if (envelope_ > 1.0f) {
    envelope_ = 1.0f;
  }

  float32_t cutoff{minHz * std::pow(2.0f, envelope_ * 4.0f)};
  if (cutoff > maxHz) {
    cutoff = maxHz;
  }

  if (std::fabs(cutoff - lastCutoff_) > 0.5f ||
      std::fabs(reso - lastResonance_) > 0.01f) {
    updateFilter(cutoff, reso);
    lastCutoff_ = cutoff;
    lastResonance_ = reso;
  }

  arm_biquad_cascade_df1_f32(&filterL_, pLeft, pLeft, frames);
  arm_biquad_cascade_df1_f32(&filterR_, pRight, pRight, frames);

  const float32_t dryMixRate{1.0f - wetMixRate};
  for (uint32_t i = 0U; i < frames; ++i) {
    pLeft[i] = ((dL[i] * dryMixRate) + (pLeft[i] * wetMixRate)) * makeUp;
    pRight[i] = ((dR[i] * dryMixRate) + (pRight[i] * wetMixRate)) * makeUp;
  }
}

void AutoWah::updateFilter(float32_t cutoffHz, float32_t resonance) {
  const float32_t omega{2.0f * Audio::Math::Pi * cutoffHz / sampleRate_};
  const float32_t sinW{std::sin(omega)};
  const float32_t cosW{std::cos(omega)};
  const float32_t alpha{sinW / (2.0f * resonance)};

  const float32_t a0{1.0f + alpha};
  const float32_t invA0{1.0f / a0};

  coeffs_[0] = (1.0f - cosW) / 2.0f * invA0;
  coeffs_[1] = (1.0f - cosW) * invA0;
  coeffs_[2] = coeffs_[0];
  coeffs_[3] = (2.0f * cosW) * invA0;
  coeffs_[4] = (alpha - 1.0f) * invA0;
}
