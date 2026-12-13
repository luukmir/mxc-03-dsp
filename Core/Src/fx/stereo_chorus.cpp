/**
 * @file stereo_chorus.cpp
 * @brief Bass-friendly stereo chorus implementation.
 */

#include "fx/stereo_chorus.hpp"
#include <cmath>

StereoChorus::StereoChorus(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  resetState();
}

EffectParamDesc StereoChorus::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"RATE", "Hz", 0.1f, 5.0f, 0.1f, 1U};
  case 1U:
    return EffectParamDesc{"DEPTH", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 2U:
    return EffectParamDesc{"HPF", "Hz", 20.0f, 400.0f, 20.0f, 0U};
  case 3U:
    return EffectParamDesc{"MIX", "%", 0.0f, 100.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t StereoChorus::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return rateHz_.load(std::memory_order_relaxed);
  case 1U:
    return depth_.load(std::memory_order_relaxed) * 100.0f;
  case 2U:
    return hpfHz_.load(std::memory_order_relaxed);
  case 3U:
    return mix_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void StereoChorus::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    rateHz_.store(FxDsp::clampf(value, 0.1f, 5.0f), std::memory_order_relaxed);
    break;
  case 1U:
    depth_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  case 2U:
    hpfHz_.store(FxDsp::clampf(value, 20.0f, 400.0f),
                 std::memory_order_relaxed);
    needsHpfUpdate_.store(true, std::memory_order_release);
    break;
  case 3U:
    mix_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
               std::memory_order_relaxed);
    break;
  default:
    break;
  }
}

void StereoChorus::resetDefaults() {
  setParam(0U, 0.8f);
  setParam(1U, 50.0f);
  setParam(2U, 120.0f);
  setParam(3U, 45.0f);
}

void StereoChorus::resetState() {
  wetHpf_.reset();
  delayBuf_.fill(0.0f);
  writeIdx_ = 0U;
  lfoPhase_ = 0.0f;
}

inline FX_HOT_FUNC float32_t
StereoChorus::readFrac(float32_t delaySamples) const {
  const float32_t clamped{
      FxDsp::clampf(delaySamples, 1.0f, static_cast<float32_t>(kBufSize - 2U))};
  const uint32_t iDelay{static_cast<uint32_t>(clamped)};
  const float32_t frac{clamped - static_cast<float32_t>(iDelay)};
  const uint32_t idx0{(writeIdx_ - iDelay) & kBufMask};
  const uint32_t idx1{(idx0 - 1U) & kBufMask};
  return delayBuf_[idx0] + frac * (delayBuf_[idx1] - delayBuf_[idx0]);
}

FX_HOT_FUNC void StereoChorus::process(float32_t *pLeft, float32_t *pRight,
                                       uint32_t numFrames) {
  if (needsHpfUpdate_.exchange(false, std::memory_order_acquire)) {
    wetHpf_.setCoeffs(FxDsp::makeHighPass(
        sampleRate_, hpfHz_.load(std::memory_order_relaxed), 0.707f));
  }

  const float32_t phaseInc{rateHz_.load(std::memory_order_relaxed) /
                           sampleRate_};
  const float32_t depthMs{depth_.load(std::memory_order_relaxed) * 6.0f};
  const float32_t baseDelaySamples{0.012f * sampleRate_}; // 12 ms center
  const float32_t modSpanSamples{depthMs * 0.001f * sampleRate_};
  const float32_t wetMix{mix_.load(std::memory_order_relaxed)};
  const float32_t dryMix{1.0f - 0.5f * wetMix};

  float32_t phase{lfoPhase_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};
    const float32_t mono{0.5f * (dryL + dryR)};

    // Keep deep bass mono-coherent by high-passing only the modulated path
    const float32_t wetIn{wetHpf_.processLeft(mono)};
    delayBuf_[writeIdx_] = wetIn;

    const float32_t lfoL{FxDsp::fastSinTurns(phase)};
    const float32_t lfoR{FxDsp::fastSinTurns(phase + 0.25f)};
    const float32_t wetL{readFrac(baseDelaySamples + lfoL * modSpanSamples)};
    const float32_t wetR{readFrac(baseDelaySamples + lfoR * modSpanSamples)};

    writeIdx_ = (writeIdx_ + 1U) & kBufMask;
    phase += phaseInc;
    if (phase >= 1.0f) {
      phase -= 1.0f;
    }

    pLeft[i] = dryL * dryMix + wetL * wetMix;
    pRight[i] = dryR * dryMix + wetR * wetMix;
  }

  lfoPhase_ = phase;
}
