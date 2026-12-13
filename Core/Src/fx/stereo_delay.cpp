/**
 * @file stereo_delay.cpp
 * @brief Stereo / ping-pong delay implementation (zero-call hot loop).
 */

#include "fx/stereo_delay.hpp"
#include <cmath>

StereoDelay::StereoDelay(float32_t sampleRate) : sampleRate_(sampleRate) {
  slewCoeff_ = FxDsp::timeMsToCoeff(30.0f, sampleRate_);
  resetDefaults();
  updateDerivedParams();
  needsUpdate_.store(false, std::memory_order_relaxed);
  resetState();
}

EffectParamDesc StereoDelay::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"TIME", "ms", 20.0f, 650.0f, 10.0f, 0U};
  case 1U:
    return EffectParamDesc{"FDBK", "%", 0.0f, 90.0f, 5.0f, 0U};
  case 2U:
    return EffectParamDesc{"TONE", "Hz", 800.0f, 8000.0f, 200.0f, 0U};
  case 3U:
    return EffectParamDesc{"PONG", "%", 0.0f, 100.0f, 10.0f, 0U};
  case 4U:
    return EffectParamDesc{"MIX", "%", 0.0f, 100.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t StereoDelay::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return timeMs_.load(std::memory_order_relaxed);
  case 1U:
    return feedback_.load(std::memory_order_relaxed) * 100.0f;
  case 2U:
    return toneHz_.load(std::memory_order_relaxed);
  case 3U:
    return pingPong_.load(std::memory_order_relaxed) * 100.0f;
  case 4U:
    return mix_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void StereoDelay::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    timeMs_.store(FxDsp::clampf(value, 20.0f, 650.0f),
                  std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
    break;
  case 1U:
    feedback_.store(FxDsp::clampf(value, 0.0f, 90.0f) * 0.01f,
                    std::memory_order_relaxed);
    break;
  case 2U:
    toneHz_.store(FxDsp::clampf(value, 800.0f, 8000.0f),
                  std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
    break;
  case 3U:
    pingPong_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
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

void StereoDelay::resetDefaults() {
  setParam(0U, 320.0f);
  setParam(1U, 40.0f);
  setParam(2U, 3600.0f);
  setParam(3U, 50.0f);
  setParam(4U, 35.0f);
}

void StereoDelay::resetState() {
  delayBuf_.fill(0);
  writeIdx_ = 0U;
  smoothedDelaySamples_ =
      timeMs_.load(std::memory_order_relaxed) * 0.001f * sampleRate_;
  toneState_ = 0.0f;
}

void StereoDelay::updateDerivedParams() {
  targetDelaySamples_ = FxDsp::clampf(
      timeMs_.load(std::memory_order_relaxed) * 0.001f * sampleRate_, 16.0f,
      static_cast<float32_t>(kBufSize - 4U));
  const float32_t toneHz{toneHz_.load(std::memory_order_relaxed)};
  lpCoeff_ = FxDsp::clampf(1.0f - std::exp(-FxDsp::TwoPi * toneHz / sampleRate_),
                           0.02f, 0.99f);
}

FX_HOT_FUNC void StereoDelay::process(float32_t *pLeft, float32_t *pRight,
                                      uint32_t numFrames) {
  if (needsUpdate_.exchange(false, std::memory_order_acquire)) {
    updateDerivedParams();
  }

  const float32_t targetDelay{targetDelaySamples_};
  const float32_t fb{feedback_.load(std::memory_order_relaxed)};
  const float32_t pong{pingPong_.load(std::memory_order_relaxed)};
  const float32_t oneMinusPong{1.0f - pong};
  const float32_t wetMix{mix_.load(std::memory_order_relaxed)};
  const float32_t dryMix{1.0f - 0.5f * wetMix};
  const float32_t lpCoeff{lpCoeff_};
  const float32_t slewCoeff{slewCoeff_};

  int16_t * __restrict buf{delayBuf_.data()};
  uint32_t wIdx{writeIdx_};
  float32_t curDelay{smoothedDelaySamples_};
  float32_t lp{toneState_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    curDelay += slewCoeff * (targetDelay - curDelay);

    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};
    const float32_t mono{0.5f * (dryL + dryR)};

    // Inline fractional Q1.14 read for full tap
    const uint32_t iFull{static_cast<uint32_t>(curDelay)};
    const float32_t fFull{curDelay - static_cast<float32_t>(iFull)};
    const uint32_t fIdx0{(wIdx - iFull) & kBufMask};
    const uint32_t fIdx1{(fIdx0 - 1U) & kBufMask};
    const float32_t fs0{FxDsp::q14ToFloat(buf[fIdx0])};
    const float32_t fs1{FxDsp::q14ToFloat(buf[fIdx1])};
    const float32_t tapFull{fs0 + fFull * (fs1 - fs0)};

    // Inline fractional Q1.14 read for half tap (ping-pong)
    float32_t tapHalf{tapFull};
    if (pong > 0.0f) {
      const float32_t halfDelay{0.5f * curDelay};
      const uint32_t iHalf{static_cast<uint32_t>(halfDelay)};
      const float32_t fHalf{halfDelay - static_cast<float32_t>(iHalf)};
      const uint32_t hIdx0{(wIdx - iHalf) & kBufMask};
      const uint32_t hIdx1{(hIdx0 - 1U) & kBufMask};
      const float32_t hs0{FxDsp::q14ToFloat(buf[hIdx0])};
      const float32_t hs1{FxDsp::q14ToFloat(buf[hIdx1])};
      tapHalf = hs0 + fHalf * (hs1 - hs0);
    }

    lp += lpCoeff * (tapFull - lp);
    const float32_t toLine{FxDsp::fastTanh(mono + fb * lp)};
    buf[wIdx] = FxDsp::floatToQ14(toLine);
    wIdx = (wIdx + 1U) & kBufMask;

    const float32_t wetL{tapFull * oneMinusPong + tapHalf * pong};
    const float32_t wetR{tapFull};

    pLeft[i] = dryL * dryMix + wetL * wetMix;
    pRight[i] = dryR * dryMix + wetR * wetMix;
  }

  writeIdx_ = wIdx;
  smoothedDelaySamples_ = curDelay;
  toneState_ = FxDsp::flushDenormal(lp);
}
