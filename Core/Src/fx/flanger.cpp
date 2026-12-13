/**
 * @file flanger.cpp
 * @brief Classic bipolar-feedback stereo flanger implementation.
 */

#include "fx/flanger.hpp"

Flanger::Flanger(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  resetState();
}

EffectParamDesc Flanger::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"RATE", "Hz", 0.1f, 4.0f, 0.1f, 1U};
  case 1U:
    return EffectParamDesc{"DEPTH", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 2U:
    return EffectParamDesc{"FDBK", "%", -85.0f, 85.0f, 5.0f, 0U};
  case 3U:
    return EffectParamDesc{"MANUAL", "ms", 0.5f, 8.0f, 0.5f, 1U};
  case 4U:
    return EffectParamDesc{"MIX", "%", 0.0f, 100.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t Flanger::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return rateHz_.load(std::memory_order_relaxed);
  case 1U:
    return depth_.load(std::memory_order_relaxed) * 100.0f;
  case 2U:
    return feedback_.load(std::memory_order_relaxed) * 100.0f;
  case 3U:
    return manualMs_.load(std::memory_order_relaxed);
  case 4U:
    return mix_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void Flanger::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    rateHz_.store(FxDsp::clampf(value, 0.1f, 4.0f), std::memory_order_relaxed);
    break;
  case 1U:
    depth_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  case 2U:
    feedback_.store(FxDsp::clampf(value, -85.0f, 85.0f) * 0.01f,
                    std::memory_order_relaxed);
    break;
  case 3U:
    manualMs_.store(FxDsp::clampf(value, 0.5f, 8.0f),
                    std::memory_order_relaxed);
    break;
  case 4U:
    mix_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
               std::memory_order_relaxed);
    break;
  default:
    break;
  }
}

void Flanger::resetDefaults() {
  setParam(0U, 0.4f);
  setParam(1U, 60.0f);
  setParam(2U, 45.0f);
  setParam(3U, 2.5f);
  setParam(4U, 50.0f);
}

void Flanger::resetState() {
  delayBuf_.fill(0.0f);
  writeIdx_ = 0U;
  lfoPhase_ = 0.0f;
  fbSample_ = 0.0f;
}

inline FX_HOT_FUNC float32_t Flanger::readFrac(float32_t delaySamples) const {
  const float32_t clamped{
      FxDsp::clampf(delaySamples, 1.0f, static_cast<float32_t>(kBufSize - 2U))};
  const uint32_t iDelay{static_cast<uint32_t>(clamped)};
  const float32_t frac{clamped - static_cast<float32_t>(iDelay)};
  const uint32_t idx0{(writeIdx_ - iDelay) & kBufMask};
  const uint32_t idx1{(idx0 - 1U) & kBufMask};
  return delayBuf_[idx0] + frac * (delayBuf_[idx1] - delayBuf_[idx0]);
}

FX_HOT_FUNC void Flanger::process(float32_t *pLeft, float32_t *pRight,
                                  uint32_t numFrames) {
  const float32_t phaseInc{rateHz_.load(std::memory_order_relaxed) /
                           sampleRate_};
  const float32_t depth{depth_.load(std::memory_order_relaxed)};
  const float32_t fb{feedback_.load(std::memory_order_relaxed)};
  const float32_t manualMs{manualMs_.load(std::memory_order_relaxed)};
  const float32_t wetMix{mix_.load(std::memory_order_relaxed)};
  const float32_t dryMix{1.0f - 0.5f * wetMix};

  const float32_t sweepMaxMs{depth * 5.0f};
  const float32_t msToSamples{0.001f * sampleRate_};

  float32_t phase{lfoPhase_};
  float32_t fbPrev{fbSample_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};
    const float32_t mono{0.5f * (dryL + dryR)};

    // Soft-limited feedback prevents runaway resonance at high FDBK
    const float32_t bufIn{FxDsp::fastTanh(mono + fb * fbPrev)};
    delayBuf_[writeIdx_] = bufIn;

    const float32_t lfoL{0.5f + 0.5f * FxDsp::fastSinTurns(phase)};
    const float32_t lfoR{0.5f + 0.5f * FxDsp::fastSinTurns(phase + 0.125f)};

    const float32_t dL{(manualMs + lfoL * sweepMaxMs) * msToSamples};
    const float32_t dR{(manualMs + lfoR * sweepMaxMs) * msToSamples};

    const float32_t wetL{readFrac(dL)};
    const float32_t wetR{readFrac(dR)};
    fbPrev = 0.5f * (wetL + wetR);

    writeIdx_ = (writeIdx_ + 1U) & kBufMask;
    phase += phaseInc;
    if (phase >= 1.0f) {
      phase -= 1.0f;
    }

    pLeft[i] = dryL * dryMix + wetL * wetMix;
    pRight[i] = dryR * dryMix + wetR * wetMix;
  }

  lfoPhase_ = phase;
  fbSample_ = FxDsp::flushDenormal(fbPrev);
}
