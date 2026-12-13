/**
 * @file stereo_delay.cpp
 * @brief Stereo / ping-pong delay implementation.
 */

#include "fx/stereo_delay.hpp"
#include <cmath>

StereoDelay::StereoDelay(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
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
    break;
  case 1U:
    feedback_.store(FxDsp::clampf(value, 0.0f, 90.0f) * 0.01f,
                    std::memory_order_relaxed);
    break;
  case 2U:
    toneHz_.store(FxDsp::clampf(value, 800.0f, 8000.0f),
                  std::memory_order_relaxed);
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

inline FX_HOT_FUNC float32_t
StereoDelay::readFrac(float32_t delaySamples) const {
  const float32_t clamped{
      FxDsp::clampf(delaySamples, 1.0f, static_cast<float32_t>(kBufSize - 2U))};
  const uint32_t iDelay{static_cast<uint32_t>(clamped)};
  const float32_t frac{clamped - static_cast<float32_t>(iDelay)};
  const uint32_t idx0{(writeIdx_ - iDelay) & kBufMask};
  const uint32_t idx1{(idx0 - 1U) & kBufMask};
  const float32_t s0{FxDsp::q14ToFloat(delayBuf_[idx0])};
  const float32_t s1{FxDsp::q14ToFloat(delayBuf_[idx1])};
  return s0 + frac * (s1 - s0);
}

FX_HOT_FUNC void StereoDelay::process(float32_t *pLeft, float32_t *pRight,
                                      uint32_t numFrames) {
  const float32_t targetDelay{
      FxDsp::clampf(timeMs_.load(std::memory_order_relaxed) * 0.001f *
                        sampleRate_,
                    16.0f, static_cast<float32_t>(kBufSize - 4U))};
  const float32_t fb{feedback_.load(std::memory_order_relaxed)};
  const float32_t pong{pingPong_.load(std::memory_order_relaxed)};
  const float32_t wetMix{mix_.load(std::memory_order_relaxed)};
  const float32_t dryMix{1.0f - 0.5f * wetMix};

  // One-pole low-pass coefficient for analog-style feedback damping
  const float32_t toneHz{toneHz_.load(std::memory_order_relaxed)};
  const float32_t lpCoeff{
      FxDsp::clampf(1.0f - std::exp(-FxDsp::TwoPi * toneHz / sampleRate_),
                    0.02f, 0.99f)};
  // Smooth delay time slew (~30 ms) to avoid zipper noise on knob turn
  const float32_t slewCoeff{FxDsp::timeMsToCoeff(30.0f, sampleRate_)};

  float32_t curDelay{smoothedDelaySamples_};
  float32_t lp{toneState_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    curDelay += slewCoeff * (targetDelay - curDelay);

    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};
    const float32_t mono{0.5f * (dryL + dryR)};

    // Full-time tap (Right + feedback) and half-time tap (Left ping-pong echo)
    const float32_t tapFull{readFrac(curDelay)};
    const float32_t tapHalf{readFrac(0.5f * curDelay)};

    // Damped, soft-clipped feedback loop keeps high-feedback echoes warm & safe
    lp += lpCoeff * (tapFull - lp);
    const float32_t toLine{FxDsp::fastTanh(mono + fb * lp)};
    delayBuf_[writeIdx_] = FxDsp::floatToQ14(toLine);
    writeIdx_ = (writeIdx_ + 1U) & kBufMask;

    // Crossfade L tap between full delay (mono echo) and half delay (ping-pong)
    const float32_t wetL{tapFull * (1.0f - pong) + tapHalf * pong};
    const float32_t wetR{tapFull};

    pLeft[i] = dryL * dryMix + wetL * wetMix;
    pRight[i] = dryR * dryMix + wetR * wetMix;
  }

  smoothedDelaySamples_ = curDelay;
  toneState_ = FxDsp::flushDenormal(lp);
}
