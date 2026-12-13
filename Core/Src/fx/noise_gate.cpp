/**
 * @file noise_gate.cpp
 * @brief Hysteresis noise gate implementation.
 */

#include "fx/noise_gate.hpp"
#include <cmath>

NoiseGate::NoiseGate(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  resetState();
}

EffectParamDesc NoiseGate::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"THRESH", "dB", -80.0f, -20.0f, 1.0f, 0U};
  case 1U:
    return EffectParamDesc{"RANGE", "dB", -80.0f, 0.0f, 2.0f, 0U};
  case 2U:
    return EffectParamDesc{"ATTACK", "ms", 1.0f, 50.0f, 1.0f, 0U};
  case 3U:
    return EffectParamDesc{"HOLD", "ms", 0.0f, 250.0f, 10.0f, 0U};
  case 4U:
    return EffectParamDesc{"RELS", "ms", 20.0f, 500.0f, 10.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t NoiseGate::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return thresholdDb_.load(std::memory_order_relaxed);
  case 1U:
    return rangeDb_.load(std::memory_order_relaxed);
  case 2U:
    return attackMs_.load(std::memory_order_relaxed);
  case 3U:
    return holdMs_.load(std::memory_order_relaxed);
  case 4U:
    return releaseMs_.load(std::memory_order_relaxed);
  default:
    return 0.0f;
  }
}

void NoiseGate::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    thresholdDb_.store(FxDsp::clampf(value, -80.0f, -20.0f),
                       std::memory_order_relaxed);
    break;
  case 1U:
    rangeDb_.store(FxDsp::clampf(value, -80.0f, 0.0f),
                   std::memory_order_relaxed);
    break;
  case 2U:
    attackMs_.store(FxDsp::clampf(value, 1.0f, 50.0f),
                    std::memory_order_relaxed);
    break;
  case 3U:
    holdMs_.store(FxDsp::clampf(value, 0.0f, 250.0f),
                  std::memory_order_relaxed);
    break;
  case 4U:
    releaseMs_.store(FxDsp::clampf(value, 20.0f, 500.0f),
                     std::memory_order_relaxed);
    break;
  default:
    break;
  }
}

void NoiseGate::resetDefaults() {
  setParam(0U, -50.0f);
  setParam(1U, -60.0f);
  setParam(2U, 3.0f);
  setParam(3U, 50.0f);
  setParam(4U, 120.0f);
}

void NoiseGate::resetState() {
  envPeak_ = 0.0f;
  currentGain_ = 1.0f;
  holdSamplesRemaining_ = 0U;
  isOpen_ = false;
  gateOpen_.store(1.0f, std::memory_order_relaxed);
}

FX_HOT_FUNC void NoiseGate::process(float32_t *pLeft, float32_t *pRight,
                                    uint32_t numFrames) {
  const float32_t threshDb{thresholdDb_.load(std::memory_order_relaxed)};
  const float32_t openThresh{FxDsp::dbToLinear(threshDb)};
  const float32_t closeThresh{FxDsp::dbToLinear(threshDb - kHysteresisDb)};
  const float32_t floorGain{
      FxDsp::dbToLinear(rangeDb_.load(std::memory_order_relaxed))};
  const float32_t attCoeff{FxDsp::timeMsToCoeff(
      attackMs_.load(std::memory_order_relaxed), sampleRate_)};
  const float32_t relCoeff{FxDsp::timeMsToCoeff(
      releaseMs_.load(std::memory_order_relaxed), sampleRate_)};
  const uint32_t holdSamples{static_cast<uint32_t>(
      holdMs_.load(std::memory_order_relaxed) * 0.001f * sampleRate_)};

  // Fast peak detector (~0.5 ms attack, ~15 ms release) to ride bass cycles.
  const float32_t detRel{FxDsp::timeMsToCoeff(15.0f, sampleRate_)};

  float32_t env{envPeak_};
  float32_t gain{currentGain_};
  uint32_t holdRem{holdSamplesRemaining_};
  bool open{isOpen_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t absL{std::fabs(pLeft[i])};
    const float32_t absR{std::fabs(pRight[i])};
    const float32_t peak{(absL > absR) ? absL : absR};

    if (peak > env) {
      env = peak;
    } else {
      env += detRel * (peak - env);
    }

    if (open) {
      if (env >= closeThresh) {
        holdRem = holdSamples;
      } else if (holdRem > 0U) {
        --holdRem;
      } else {
        open = false;
      }
    } else {
      if (env >= openThresh) {
        open = true;
        holdRem = holdSamples;
      }
    }

    const float32_t targetGain{open ? 1.0f : floorGain};
    const float32_t coeff{(targetGain > gain) ? attCoeff : relCoeff};
    gain += coeff * (targetGain - gain);

    pLeft[i] *= gain;
    pRight[i] *= gain;
  }

  envPeak_ = FxDsp::flushDenormal(env);
  currentGain_ = FxDsp::clampf(gain, 0.0f, 1.0f);
  holdSamplesRemaining_ = holdRem;
  isOpen_ = open;
  gateOpen_.store(currentGain_, std::memory_order_relaxed);
}
