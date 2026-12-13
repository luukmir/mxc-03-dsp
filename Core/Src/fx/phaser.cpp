/**
 * @file phaser.cpp
 * @brief 4-stage stereo all-pass phaser implementation.
 */

#include "fx/phaser.hpp"
#include <cmath>

Phaser::Phaser(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  resetState();
}

EffectParamDesc Phaser::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"RATE", "Hz", 0.1f, 5.0f, 0.1f, 1U};
  case 1U:
    return EffectParamDesc{"DEPTH", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 2U:
    return EffectParamDesc{"FDBK", "%", 0.0f, 85.0f, 5.0f, 0U};
  case 3U:
    return EffectParamDesc{"MIX", "%", 0.0f, 100.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t Phaser::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return rateHz_.load(std::memory_order_relaxed);
  case 1U:
    return depth_.load(std::memory_order_relaxed) * 100.0f;
  case 2U:
    return feedback_.load(std::memory_order_relaxed) * 100.0f;
  case 3U:
    return mix_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void Phaser::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    rateHz_.store(FxDsp::clampf(value, 0.1f, 5.0f), std::memory_order_relaxed);
    break;
  case 1U:
    depth_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  case 2U:
    feedback_.store(FxDsp::clampf(value, 0.0f, 85.0f) * 0.01f,
                    std::memory_order_relaxed);
    break;
  case 3U:
    mix_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
               std::memory_order_relaxed);
    break;
  default:
    break;
  }
}

void Phaser::resetDefaults() {
  setParam(0U, 0.5f);
  setParam(1U, 70.0f);
  setParam(2U, 45.0f);
  setParam(3U, 50.0f);
}

void Phaser::resetState() {
  zL_.fill(0.0f);
  zR_.fill(0.0f);
  fbL_ = 0.0f;
  fbR_ = 0.0f;
  lfoPhase_ = 0.0f;
}

inline FX_HOT_FUNC float32_t Phaser::calcAllpassCoeff(float32_t freqHz,
                                                      float32_t sampleRate) {
  // Exact bilinear mapping: a = (1 - tan(pi*fc/fs)) / (1 + tan(pi*fc/fs))
  // For fc <= 3.5 kHz @ 48 kHz, x = pi*fc/fs <= 0.23, so tan(x) ~ x + x^3/3 (<0.1% err).
  const float32_t x{Audio::Math::Pi * freqHz / sampleRate};
  const float32_t t{x + (x * x * x) * (1.0f / 3.0f)};
  return (1.0f - t) / (1.0f + t);
}

FX_HOT_FUNC void Phaser::process(float32_t *pLeft, float32_t *pRight,
                                 uint32_t numFrames) {
  const float32_t rate{rateHz_.load(std::memory_order_relaxed)};
  const float32_t depth{depth_.load(std::memory_order_relaxed)};
  const float32_t fb{feedback_.load(std::memory_order_relaxed)};
  const float32_t wetMix{mix_.load(std::memory_order_relaxed)};
  const float32_t dryMix{1.0f - 0.5f * wetMix};

  // Update all-pass coefficients once per 1 ms block (smooth, very low CPU)
  const float32_t lfoL{0.5f + 0.5f * FxDsp::fastSinTurns(lfoPhase_)};
  const float32_t lfoR{0.5f + 0.5f * FxDsp::fastSinTurns(lfoPhase_ + 0.25f)};
  const float32_t minHz{220.0f};
  const float32_t maxHz{220.0f + depth * 2400.0f};
  // Quadratic sweep feels logarithmic across the bass/mid spectrum
  const float32_t fcL{minHz + (maxHz - minHz) * (lfoL * lfoL)};
  const float32_t fcR{minHz + (maxHz - minHz) * (lfoR * lfoR)};
  const float32_t aL{calcAllpassCoeff(fcL, sampleRate_)};
  const float32_t aR{calcAllpassCoeff(fcR, sampleRate_)};

  lfoPhase_ += (rate * static_cast<float32_t>(numFrames)) / sampleRate_;
  if (lfoPhase_ >= 1.0f) {
    lfoPhase_ -= std::floor(lfoPhase_);
  }

  float32_t fbL{fbL_};
  float32_t fbR{fbR_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};

    float32_t sL{FxDsp::fastTanh(dryL + fb * fbL)};
    float32_t sR{FxDsp::fastTanh(dryR + fb * fbR)};

    for (size_t st = 0U; st < kStages; ++st) {
      const float32_t yL{aL * sL + zL_[st]};
      zL_[st] = sL - aL * yL;
      sL = yL;

      const float32_t yR{aR * sR + zR_[st]};
      zR_[st] = sR - aR * yR;
      sR = yR;
    }

    fbL = sL;
    fbR = sR;

    pLeft[i] = dryL * dryMix + sL * wetMix;
    pRight[i] = dryR * dryMix + sR * wetMix;
  }

  for (size_t st = 0U; st < kStages; ++st) {
    zL_[st] = FxDsp::flushDenormal(zL_[st]);
    zR_[st] = FxDsp::flushDenormal(zR_[st]);
  }
  fbL_ = FxDsp::flushDenormal(fbL);
  fbR_ = FxDsp::flushDenormal(fbR);
}
