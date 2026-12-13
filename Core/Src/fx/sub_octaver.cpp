/**
 * @file sub_octaver.cpp
 * @brief Analog-style OC-2 sub-octaver implementation.
 */

#include "fx/sub_octaver.hpp"
#include <cmath>

SubOctaver::SubOctaver(float32_t sampleRate) : sampleRate_(sampleRate) {
  envAtt_ = FxDsp::timeMsToCoeff(3.0f, sampleRate_);
  envRel_ = FxDsp::timeMsToCoeff(35.0f, sampleRate_);
  trackLpf_.setCoeffs(FxDsp::makeLowPass(sampleRate_, 220.0f, 0.707f));
  resetDefaults();
  resetState();
}

EffectParamDesc SubOctaver::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"DRY", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 1U:
    return EffectParamDesc{"OCT 1", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 2U:
    return EffectParamDesc{"OCT 2", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 3U:
    return EffectParamDesc{"TONE", "Hz", 150.0f, 1200.0f, 50.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t SubOctaver::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return dryLevel_.load(std::memory_order_relaxed) * 100.0f;
  case 1U:
    return oct1Level_.load(std::memory_order_relaxed) * 100.0f;
  case 2U:
    return oct2Level_.load(std::memory_order_relaxed) * 100.0f;
  case 3U:
    return toneHz_.load(std::memory_order_relaxed);
  default:
    return 0.0f;
  }
}

void SubOctaver::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    dryLevel_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                    std::memory_order_relaxed);
    break;
  case 1U:
    oct1Level_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                     std::memory_order_relaxed);
    break;
  case 2U:
    oct2Level_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                     std::memory_order_relaxed);
    break;
  case 3U:
    toneHz_.store(FxDsp::clampf(value, 150.0f, 1200.0f),
                  std::memory_order_relaxed);
    needsToneUpdate_.store(true, std::memory_order_release);
    break;
  default:
    break;
  }
}

void SubOctaver::resetDefaults() {
  setParam(0U, 100.0f);
  setParam(1U, 60.0f);
  setParam(2U, 0.0f);
  setParam(3U, 450.0f);
}

void SubOctaver::resetState() {
  trackLpf_.reset();
  subToneLpf_.reset();
  env_ = 0.0f;
  schmittHigh_ = false;
  div1Sign_ = 1;
  div2Sign_ = 1;
  div1Edges_ = 0U;
}

FX_HOT_FUNC void SubOctaver::process(float32_t *pLeft, float32_t *pRight,
                                     uint32_t numFrames) {
  if (needsToneUpdate_.exchange(false, std::memory_order_acquire)) {
    subToneLpf_.setCoeffs(FxDsp::makeLowPass(
        sampleRate_, toneHz_.load(std::memory_order_relaxed), 0.707f));
  }

  const float32_t dry{dryLevel_.load(std::memory_order_relaxed)};
  const float32_t oct1{oct1Level_.load(std::memory_order_relaxed)};
  const float32_t oct2{oct2Level_.load(std::memory_order_relaxed)};
  const float32_t envAtt{envAtt_};
  const float32_t envRel{envRel_};

  float32_t env{env_};
  bool high{schmittHigh_};
  int8_t d1{div1Sign_};
  int8_t d2{div2Sign_};
  uint8_t edges{div1Edges_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t inL{pLeft[i]};
    const float32_t inR{pRight[i]};
    const float32_t mono{0.5f * (inL + inR)};

    // Extract fundamental for clean frequency division
    const float32_t tracked{trackLpf_.processLeft(mono)};
    const float32_t absMono{std::fabs(mono)};
    const float32_t eCoeff{(absMono > env) ? envAtt : envRel};
    env += eCoeff * (absMono - env);

    // Adaptive hysteresis threshold proportional to current envelope
    const float32_t hyst{0.002f + 0.05f * env};
    if (!high && tracked > hyst) {
      high = true;
      d1 = static_cast<int8_t>(-d1);
      ++edges;
      if ((edges & 1U) == 0U) {
        d2 = static_cast<int8_t>(-d2);
      }
    } else if (high && tracked < -hyst) {
      high = false;
    }

    const float32_t rawSub{
        env * (oct1 * static_cast<float32_t>(d1) +
               oct2 * static_cast<float32_t>(d2))};
    const float32_t sub{subToneLpf_.processLeft(rawSub) * 1.35f};

    pLeft[i] = inL * dry + sub;
    pRight[i] = inR * dry + sub;
  }

  trackLpf_.flushStates();
  subToneLpf_.flushStates();
  env_ = FxDsp::flushDenormal(env);
  schmittHigh_ = high;
  div1Sign_ = d1;
  div2Sign_ = d2;
  div1Edges_ = edges;
}
