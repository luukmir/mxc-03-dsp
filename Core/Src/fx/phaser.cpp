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

FX_HOT_INLINE float32_t Phaser::calcAllpassCoeff(float32_t freqHz,
                                                 float32_t sampleRate) {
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

  const float32_t lfoL{0.5f + 0.5f * FxDsp::fastSinTurns(lfoPhase_)};
  const float32_t lfoR{0.5f + 0.5f * FxDsp::fastSinTurns(lfoPhase_ + 0.25f)};
  const float32_t minHz{220.0f};
  const float32_t maxHz{220.0f + depth * 2400.0f};
  const float32_t fcL{minHz + (maxHz - minHz) * (lfoL * lfoL)};
  const float32_t fcR{minHz + (maxHz - minHz) * (lfoR * lfoR)};
  const float32_t aL{calcAllpassCoeff(fcL, sampleRate_)};
  const float32_t aR{calcAllpassCoeff(fcR, sampleRate_)};

  lfoPhase_ += (rate * static_cast<float32_t>(numFrames)) / sampleRate_;
  if (lfoPhase_ >= 1.0f) {
    lfoPhase_ -= static_cast<float32_t>(static_cast<int32_t>(lfoPhase_));
  }

  float32_t zL0{zL_[0]}, zL1{zL_[1]}, zL2{zL_[2]}, zL3{zL_[3]};
  float32_t zR0{zR_[0]}, zR1{zR_[1]}, zR2{zR_[2]}, zR3{zR_[3]};
  float32_t fbL{fbL_};
  float32_t fbR{fbR_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};

    float32_t sL{FxDsp::fastTanh(dryL + fb * fbL)};
    float32_t yL{aL * sL + zL0}; zL0 = sL - aL * yL; sL = yL;
    yL = aL * sL + zL1; zL1 = sL - aL * yL; sL = yL;
    yL = aL * sL + zL2; zL2 = sL - aL * yL; sL = yL;
    yL = aL * sL + zL3; zL3 = sL - aL * yL; sL = yL;

    float32_t sR{FxDsp::fastTanh(dryR + fb * fbR)};
    float32_t yR{aR * sR + zR0}; zR0 = sR - aR * yR; sR = yR;
    yR = aR * sR + zR1; zR1 = sR - aR * yR; sR = yR;
    yR = aR * sR + zR2; zR2 = sR - aR * yR; sR = yR;
    yR = aR * sR + zR3; zR3 = sR - aR * yR; sR = yR;

    fbL = sL;
    fbR = sR;

    pLeft[i] = dryL * dryMix + sL * wetMix;
    pRight[i] = dryR * dryMix + sR * wetMix;
  }

  zL_[0] = FxDsp::flushDenormal(zL0);
  zL_[1] = FxDsp::flushDenormal(zL1);
  zL_[2] = FxDsp::flushDenormal(zL2);
  zL_[3] = FxDsp::flushDenormal(zL3);
  zR_[0] = FxDsp::flushDenormal(zR0);
  zR_[1] = FxDsp::flushDenormal(zR1);
  zR_[2] = FxDsp::flushDenormal(zR2);
  zR_[3] = FxDsp::flushDenormal(zR3);
  fbL_ = FxDsp::flushDenormal(fbL);
  fbR_ = FxDsp::flushDenormal(fbR);
}
