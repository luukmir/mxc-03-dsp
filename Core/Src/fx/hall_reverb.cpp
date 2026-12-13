/**
 * @file hall_reverb.cpp
 * @brief 4x4 Hadamard FDN stereo hall reverb implementation.
 */

#include "fx/hall_reverb.hpp"
#include <cmath>

HallReverb::HallReverb(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  resetState();
}

EffectParamDesc HallReverb::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"DECAY", "s", 0.3f, 6.0f, 0.2f, 1U};
  case 1U:
    return EffectParamDesc{"DAMP", "Hz", 1000.0f, 10000.0f, 250.0f, 0U};
  case 2U:
    return EffectParamDesc{"LOCUT", "Hz", 20.0f, 400.0f, 20.0f, 0U};
  case 3U:
    return EffectParamDesc{"PREDLY", "ms", 0.0f, 50.0f, 5.0f, 0U};
  case 4U:
    return EffectParamDesc{"MIX", "%", 0.0f, 100.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t HallReverb::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return decaySec_.load(std::memory_order_relaxed);
  case 1U:
    return dampHz_.load(std::memory_order_relaxed);
  case 2U:
    return loCutHz_.load(std::memory_order_relaxed);
  case 3U:
    return preDelayMs_.load(std::memory_order_relaxed);
  case 4U:
    return mix_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void HallReverb::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    decaySec_.store(FxDsp::clampf(value, 0.3f, 6.0f),
                    std::memory_order_relaxed);
    break;
  case 1U:
    dampHz_.store(FxDsp::clampf(value, 1000.0f, 10000.0f),
                  std::memory_order_relaxed);
    break;
  case 2U:
    loCutHz_.store(FxDsp::clampf(value, 20.0f, 400.0f),
                   std::memory_order_relaxed);
    needsLoCutUpdate_.store(true, std::memory_order_release);
    break;
  case 3U:
    preDelayMs_.store(FxDsp::clampf(value, 0.0f, 50.0f),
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

void HallReverb::resetDefaults() {
  setParam(0U, 2.0f);
  setParam(1U, 4500.0f);
  setParam(2U, 160.0f);
  setParam(3U, 15.0f);
  setParam(4U, 30.0f);
}

void HallReverb::resetState() {
  wetHpf_.reset();
  preDelayBuf_.fill(0);
  preIdx_ = 0U;
  line0_.fill(0.0f);
  line1_.fill(0.0f);
  line2_.fill(0.0f);
  line3_.fill(0.0f);
  idx0_ = 0U;
  idx1_ = 0U;
  idx2_ = 0U;
  idx3_ = 0U;
  dampState_.fill(0.0f);
}

FX_HOT_FUNC void HallReverb::process(float32_t *pLeft, float32_t *pRight,
                                     uint32_t numFrames) {
  if (needsLoCutUpdate_.exchange(false, std::memory_order_acquire)) {
    wetHpf_.setCoeffs(FxDsp::makeHighPass(
        sampleRate_, loCutHz_.load(std::memory_order_relaxed), 0.707f));
  }

  const float32_t rt60{decaySec_.load(std::memory_order_relaxed)};
  // Exact per-line RT60 feedback gain: g_k = 10^(-3 * L_k / (rt60 * fs))
  const float32_t decayScale{-3.0f / (rt60 * sampleRate_)};
  const float32_t g0{
      FxDsp::clampf(std::pow(10.0f, decayScale * static_cast<float32_t>(kLen0)),
                    0.1f, 0.96f)};
  const float32_t g1{
      FxDsp::clampf(std::pow(10.0f, decayScale * static_cast<float32_t>(kLen1)),
                    0.1f, 0.96f)};
  const float32_t g2{
      FxDsp::clampf(std::pow(10.0f, decayScale * static_cast<float32_t>(kLen2)),
                    0.1f, 0.96f)};
  const float32_t g3{
      FxDsp::clampf(std::pow(10.0f, decayScale * static_cast<float32_t>(kLen3)),
                    0.1f, 0.96f)};

  const float32_t dampHz{dampHz_.load(std::memory_order_relaxed)};
  const float32_t lpCoeff{
      FxDsp::clampf(1.0f - std::exp(-FxDsp::TwoPi * dampHz / sampleRate_),
                    0.04f, 0.99f)};

  uint32_t preDelaySamples{static_cast<uint32_t>(
      preDelayMs_.load(std::memory_order_relaxed) * 0.001f * sampleRate_)};
  if (preDelaySamples >= kPreDelayMax) {
    preDelaySamples = kPreDelayMax - 1U;
  }

  const float32_t wetMix{mix_.load(std::memory_order_relaxed)};
  const float32_t dryMix{1.0f - 0.5f * wetMix};

  uint32_t pIdx{preIdx_};
  uint32_t i0{idx0_}, i1{idx1_}, i2{idx2_}, i3{idx3_};
  float32_t d0{dampState_[0]}, d1{dampState_[1]};
  float32_t d2{dampState_[2]}, d3{dampState_[3]};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};
    const float32_t mono{0.5f * (dryL + dryR)};

    // High-pass reverb send so low bass fundamentals stay clean and tight
    const float32_t hpIn{wetHpf_.processLeft(mono)};

    // Pre-delay line
    preDelayBuf_[pIdx] = FxDsp::floatToQ14(hpIn);
    const uint32_t preReadIdx{
        (pIdx + kPreDelayMax - preDelaySamples) % kPreDelayMax};
    const float32_t send{(preDelaySamples == 0U)
                             ? hpIn
                             : FxDsp::q14ToFloat(preDelayBuf_[preReadIdx])};
    if (++pIdx >= kPreDelayMax) {
      pIdx = 0U;
    }

    // Read 4 FDN delay lines and apply per-line high-frequency damping
    const float32_t r0{line0_[i0]};
    const float32_t r1{line1_[i1]};
    const float32_t r2{line2_[i2]};
    const float32_t r3{line3_[i3]};

    d0 += lpCoeff * (r0 - d0);
    d1 += lpCoeff * (r1 - d1);
    d2 += lpCoeff * (r2 - d2);
    d3 += lpCoeff * (r3 - d3);

    // Orthonormal 4x4 Hadamard feedback matrix (energy-preserving)
    const float32_t s01{d0 + d1};
    const float32_t m01{d0 - d1};
    const float32_t s23{d2 + d3};
    const float32_t m23{d2 - d3};

    const float32_t h0{0.5f * (s01 + s23)};
    const float32_t h1{0.5f * (m01 + m23)};
    const float32_t h2{0.5f * (s01 - s23)};
    const float32_t h3{0.5f * (m01 - m23)};

    const float32_t inj{send * 0.5f};
    line0_[i0] = h0 * g0 + inj;
    line1_[i1] = h1 * g1 - inj;
    line2_[i2] = h2 * g2 + inj;
    line3_[i3] = h3 * g3 - inj;

    if (++i0 >= kLen0) {
      i0 = 0U;
    }
    if (++i1 >= kLen1) {
      i1 = 0U;
    }
    if (++i2 >= kLen2) {
      i2 = 0U;
    }
    if (++i3 >= kLen3) {
      i3 = 0U;
    }

    // Decorrelated stereo output taps
    const float32_t wetL{0.5f * (r0 + r2)};
    const float32_t wetR{0.5f * (r1 - r3)};

    pLeft[i] = dryL * dryMix + wetL * wetMix;
    pRight[i] = dryR * dryMix + wetR * wetMix;
  }

  preIdx_ = pIdx;
  idx0_ = i0;
  idx1_ = i1;
  idx2_ = i2;
  idx3_ = i3;
  dampState_[0] = FxDsp::flushDenormal(d0);
  dampState_[1] = FxDsp::flushDenormal(d1);
  dampState_[2] = FxDsp::flushDenormal(d2);
  dampState_[3] = FxDsp::flushDenormal(d3);
}
