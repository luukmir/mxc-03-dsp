/**
 * @file bass_fuzz.cpp
 * @brief 2x-oversampled high-gain bass fuzz implementation.
 */

#include "fx/bass_fuzz.hpp"

BassFuzz::BassFuzz(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  resetState();
}

EffectParamDesc BassFuzz::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"FUZZ", "%", 0.0f, 100.0f, 2.0f, 0U};
  case 1U:
    return EffectParamDesc{"TONE", "Hz", 400.0f, 5000.0f, 100.0f, 0U};
  case 2U:
    return EffectParamDesc{"BLEND", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 3U:
    return EffectParamDesc{"LEVEL", "%", 0.0f, 150.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t BassFuzz::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return fuzz_.load(std::memory_order_relaxed) * 100.0f;
  case 1U:
    return toneHz_.load(std::memory_order_relaxed);
  case 2U:
    return blend_.load(std::memory_order_relaxed) * 100.0f;
  case 3U:
    return level_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void BassFuzz::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    fuzz_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                std::memory_order_relaxed);
    break;
  case 1U:
    toneHz_.store(FxDsp::clampf(value, 400.0f, 5000.0f),
                  std::memory_order_relaxed);
    needsToneUpdate_.store(true, std::memory_order_release);
    break;
  case 2U:
    blend_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  case 3U:
    level_.store(FxDsp::clampf(value, 0.0f, 150.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  default:
    break;
  }
}

void BassFuzz::resetDefaults() {
  setParam(0U, 60.0f);
  setParam(1U, 1800.0f);
  setParam(2U, 75.0f);
  setParam(3U, 100.0f);
}

void BassFuzz::resetState() {
  toneLpf_.reset();
  prevInL_ = 0.0f;
  prevInR_ = 0.0f;
  dcInL_ = 0.0f;
  dcOutL_ = 0.0f;
  dcInR_ = 0.0f;
  dcOutR_ = 0.0f;
}

FX_HOT_INLINE float32_t BassFuzz::fuzzShape(float32_t x, float32_t gain) {
  // Two-stage asymmetric silicon-style fuzz clipper (zero-offset at x = 0)
  constexpr float32_t kBias1{0.12f};
  constexpr float32_t kBias2{-0.15f};
  const float32_t s1{FxDsp::fastTanh(x * gain + kBias1) -
                     FxDsp::fastTanh(kBias1)};
  const float32_t s2{FxDsp::fastTanh(s1 * 3.2f + kBias2) -
                     FxDsp::fastTanh(kBias2)};
  return FxDsp::clampf(s2 * 1.15f, -0.85f, 0.85f);
}

FX_HOT_FUNC void BassFuzz::process(float32_t *pLeft, float32_t *pRight,
                                   uint32_t numFrames) {
  if (needsToneUpdate_.exchange(false, std::memory_order_acquire)) {
    toneLpf_.setCoeffs(FxDsp::makeLowPass(
        sampleRate_, toneHz_.load(std::memory_order_relaxed), 0.85f));
  }

  const float32_t fNorm{fuzz_.load(std::memory_order_relaxed)};
  const float32_t preGain{3.0f + fNorm * fNorm * 45.0f};
  const float32_t wetMix{blend_.load(std::memory_order_relaxed)};
  const float32_t dryMix{1.0f - wetMix};
  const float32_t level{level_.load(std::memory_order_relaxed)};
  constexpr float32_t kDcR{0.996f};
  constexpr float32_t kPostScale{0.55f};

  float32_t prevL{prevInL_}, prevR{prevInR_};
  float32_t dcInL{dcInL_}, dcOutL{dcOutL_};
  float32_t dcInR{dcInR_}, dcOutR{dcOutR_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};

    const float32_t midL{0.5f * (prevL + dryL)};
    const float32_t midR{0.5f * (prevR + dryR)};
    prevL = dryL;
    prevR = dryR;

    const float32_t satL{0.5f * (fuzzShape(midL, preGain) +
                                 fuzzShape(dryL, preGain))};
    const float32_t satR{0.5f * (fuzzShape(midR, preGain) +
                                 fuzzShape(dryR, preGain))};

    dcOutL = satL - dcInL + kDcR * dcOutL;
    dcInL = satL;
    dcOutR = satR - dcInR + kDcR * dcOutR;
    dcInR = satR;

    const float32_t wetL{toneLpf_.processLeft(dcOutL) * kPostScale};
    const float32_t wetR{toneLpf_.processRight(dcOutR) * kPostScale};

    pLeft[i] = (dryL * dryMix + wetL * wetMix) * level;
    pRight[i] = (dryR * dryMix + wetR * wetMix) * level;
  }

  toneLpf_.flushStates();
  prevInL_ = prevL;
  prevInR_ = prevR;
  dcInL_ = FxDsp::flushDenormal(dcInL);
  dcOutL_ = FxDsp::flushDenormal(dcOutL);
  dcInR_ = FxDsp::flushDenormal(dcInR);
  dcOutR_ = FxDsp::flushDenormal(dcOutR);
}
