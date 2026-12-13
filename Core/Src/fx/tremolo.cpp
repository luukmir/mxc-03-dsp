/**
 * @file tremolo.cpp
 * @brief Stereo amplitude tremolo / auto-panner implementation.
 */

#include "fx/tremolo.hpp"

Tremolo::Tremolo(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  resetState();
}

EffectParamDesc Tremolo::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"RATE", "Hz", 0.5f, 12.0f, 0.5f, 1U};
  case 1U:
    return EffectParamDesc{"DEPTH", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 2U:
    return EffectParamDesc{"SPREAD", "%", 0.0f, 100.0f, 5.0f, 0U};
  case 3U:
    return EffectParamDesc{"SHAPE", "%", 0.0f, 100.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t Tremolo::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return rateHz_.load(std::memory_order_relaxed);
  case 1U:
    return depth_.load(std::memory_order_relaxed) * 100.0f;
  case 2U:
    return spread_.load(std::memory_order_relaxed) * 100.0f;
  case 3U:
    return shape_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void Tremolo::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    rateHz_.store(FxDsp::clampf(value, 0.5f, 12.0f), std::memory_order_relaxed);
    break;
  case 1U:
    depth_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  case 2U:
    spread_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                  std::memory_order_relaxed);
    break;
  case 3U:
    shape_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  default:
    break;
  }
}

void Tremolo::resetDefaults() {
  setParam(0U, 4.0f);
  setParam(1U, 65.0f);
  setParam(2U, 0.0f);
  setParam(3U, 0.0f);
}

void Tremolo::resetState() { lfoPhase_ = 0.0f; }

inline FX_HOT_FUNC float32_t Tremolo::shapeWave(float32_t phase01,
                                                float32_t shape) {
  // Morph smoothly from sine (shape=0) toward soft-edged square chopper (shape=1)
  const float32_t s{FxDsp::fastSinTurns(phase01)};
  const float32_t steep{1.0f + shape * 7.0f};
  const float32_t shaped{FxDsp::fastTanh(s * steep)};
  const float32_t norm{FxDsp::fastTanh(steep)};
  return 0.5f + 0.5f * (shaped / norm);
}

FX_HOT_FUNC void Tremolo::process(float32_t *pLeft, float32_t *pRight,
                                  uint32_t numFrames) {
  const float32_t phaseInc{rateHz_.load(std::memory_order_relaxed) /
                           sampleRate_};
  const float32_t depth{depth_.load(std::memory_order_relaxed)};
  // 100% spread -> 0.5 turn (180 deg) L/R phase offset = classic stereo auto-pan
  const float32_t phaseOffset{spread_.load(std::memory_order_relaxed) * 0.5f};
  const float32_t shape{shape_.load(std::memory_order_relaxed)};

  float32_t phase{lfoPhase_};

  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t envL{shapeWave(phase, shape)};
    const float32_t envR{shapeWave(phase + phaseOffset, shape)};
    const float32_t gainL{1.0f - depth * (1.0f - envL)};
    const float32_t gainR{1.0f - depth * (1.0f - envR)};

    pLeft[i] *= gainL;
    pRight[i] *= gainR;

    phase += phaseInc;
    if (phase >= 1.0f) {
      phase -= 1.0f;
    }
  }

  lfoPhase_ = phase;
}
