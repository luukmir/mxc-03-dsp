/**
 * @file bass_overdrive.cpp
 * @brief 2x-oversampled asymmetric bass overdrive implementation.
 */

#include "fx/bass_overdrive.hpp"

BassOverdrive::BassOverdrive(float32_t sampleRate) : sampleRate_(sampleRate) {
  preHpf_.setCoeffs(FxDsp::makeHighPass(sampleRate_, 100.0f, 0.707f));
  resetDefaults();
  resetState();
}

EffectParamDesc BassOverdrive::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"DRIVE", "%", 0.0f, 100.0f, 2.0f, 0U};
  case 1U:
    return EffectParamDesc{"TONE", "Hz", 500.0f, 6000.0f, 100.0f, 0U};
  case 2U:
    return EffectParamDesc{"BLEND", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 3U:
    return EffectParamDesc{"LEVEL", "%", 0.0f, 150.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t BassOverdrive::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return drive_.load(std::memory_order_relaxed) * 100.0f;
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

void BassOverdrive::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    drive_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  case 1U:
    toneHz_.store(FxDsp::clampf(value, 500.0f, 6000.0f),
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

void BassOverdrive::resetDefaults() {
  setParam(0U, 45.0f);
  setParam(1U, 2400.0f);
  setParam(2U, 65.0f);
  setParam(3U, 100.0f);
}

void BassOverdrive::resetState() {
  preHpf_.reset();
  toneLpf_.reset();
  prevInL_ = 0.0f;
  prevInR_ = 0.0f;
  dcInL_ = 0.0f;
  dcOutL_ = 0.0f;
  dcInR_ = 0.0f;
  dcOutR_ = 0.0f;
}

FX_HOT_INLINE float32_t BassOverdrive::shapeSample(float32_t x,
                                                   float32_t drive) {
  // Subtle DC bias creates warm even-order tube harmonics (removed by DC blocker).
  constexpr float32_t kBias{0.18f};
  const float32_t driven{x * drive + kBias};
  return FxDsp::fastTanh(driven) - FxDsp::fastTanh(kBias);
}

FX_HOT_FUNC void BassOverdrive::process(float32_t *pLeft, float32_t *pRight,
                                        uint32_t numFrames) {
  if (needsToneUpdate_.exchange(false, std::memory_order_acquire)) {
    toneLpf_.setCoeffs(FxDsp::makeLowPass(
        sampleRate_, toneHz_.load(std::memory_order_relaxed), 0.707f));
  }

  const float32_t driveNorm{drive_.load(std::memory_order_relaxed)};
  // Exponential drive curve from 1.5x to 22x
  const float32_t preGain{1.5f + driveNorm * driveNorm * 20.5f};
  const float32_t postComp{1.0f / (0.65f + 0.55f * driveNorm)};
  const float32_t wetMix{blend_.load(std::memory_order_relaxed)};
  const float32_t dryMix{1.0f - wetMix};
  const float32_t level{level_.load(std::memory_order_relaxed)};
  constexpr float32_t kDcR{0.996f};

  float32_t prevL{prevInL_}, prevR{prevInR_};
  float32_t dcInL{dcInL_}, dcOutL{dcOutL_};
  float32_t dcInR{dcInR_}, dcOutR{dcOutR_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};

    // High-pass only the wet drive path so bass fundamentals stay tight
    const float32_t hpL{preHpf_.processLeft(dryL)};
    const float32_t hpR{preHpf_.processRight(dryR)};

    // 2x oversampled asymmetric waveshaper
    const float32_t midL{0.5f * (prevL + hpL)};
    const float32_t midR{0.5f * (prevR + hpR)};
    prevL = hpL;
    prevR = hpR;

    const float32_t satL{0.5f * (shapeSample(midL, preGain) +
                                 shapeSample(hpL, preGain))};
    const float32_t satR{0.5f * (shapeSample(midR, preGain) +
                                 shapeSample(hpR, preGain))};

    // DC blocker after asymmetric saturation
    dcOutL = satL - dcInL + kDcR * dcOutL;
    dcInL = satL;
    dcOutR = satR - dcInR + kDcR * dcOutR;
    dcInR = satR;

    const float32_t wetL{toneLpf_.processLeft(dcOutL) * postComp};
    const float32_t wetR{toneLpf_.processRight(dcOutR) * postComp};

    pLeft[i] = (dryL * dryMix + wetL * wetMix) * level;
    pRight[i] = (dryR * dryMix + wetR * wetMix) * level;
  }

  preHpf_.flushStates();
  toneLpf_.flushStates();
  prevInL_ = prevL;
  prevInR_ = prevR;
  dcInL_ = FxDsp::flushDenormal(dcInL);
  dcOutL_ = FxDsp::flushDenormal(dcOutL);
  dcInR_ = FxDsp::flushDenormal(dcInR);
  dcOutR_ = FxDsp::flushDenormal(dcOutR);
}
