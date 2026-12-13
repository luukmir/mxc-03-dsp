/**
 * @file graphic_eq.cpp
 * @brief 3-band semi-parametric bass EQ implementation.
 */

#include "fx/graphic_eq.hpp"

GraphicEq::GraphicEq(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  updateFilters();
  needsUpdate_.store(false, std::memory_order_relaxed);
  resetState();
}

EffectParamDesc GraphicEq::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"LOW", "dB", -12.0f, 12.0f, 1.0f, 0U};
  case 1U:
    return EffectParamDesc{"MID", "dB", -12.0f, 12.0f, 1.0f, 0U};
  case 2U:
    return EffectParamDesc{"MID HZ", "Hz", 250.0f, 2000.0f, 50.0f, 0U};
  case 3U:
    return EffectParamDesc{"HIGH", "dB", -12.0f, 12.0f, 1.0f, 0U};
  case 4U:
    return EffectParamDesc{"LEVEL", "%", 50.0f, 150.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t GraphicEq::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return lowDb_.load(std::memory_order_relaxed);
  case 1U:
    return midDb_.load(std::memory_order_relaxed);
  case 2U:
    return midFreqHz_.load(std::memory_order_relaxed);
  case 3U:
    return highDb_.load(std::memory_order_relaxed);
  case 4U:
    return level_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void GraphicEq::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    lowDb_.store(FxDsp::clampf(value, -12.0f, 12.0f),
                 std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
    break;
  case 1U:
    midDb_.store(FxDsp::clampf(value, -12.0f, 12.0f),
                 std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
    break;
  case 2U:
    midFreqHz_.store(FxDsp::clampf(value, 250.0f, 2000.0f),
                     std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
    break;
  case 3U:
    highDb_.store(FxDsp::clampf(value, -12.0f, 12.0f),
                  std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
    break;
  case 4U:
    level_.store(FxDsp::clampf(value, 50.0f, 150.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  default:
    break;
  }
}

void GraphicEq::resetDefaults() {
  setParam(0U, 0.0f);
  setParam(1U, 0.0f);
  setParam(2U, 650.0f);
  setParam(3U, 0.0f);
  setParam(4U, 100.0f);
}

void GraphicEq::resetState() {
  lowShelf_.reset();
  midPeak_.reset();
  highShelf_.reset();
}

void GraphicEq::updateFilters() {
  lowShelf_.setCoeffs(FxDsp::makeLowShelf(
      sampleRate_, 80.0f, 0.707f, lowDb_.load(std::memory_order_relaxed)));
  midPeak_.setCoeffs(FxDsp::makePeakingEq(
      sampleRate_, midFreqHz_.load(std::memory_order_relaxed), 1.1f,
      midDb_.load(std::memory_order_relaxed)));
  highShelf_.setCoeffs(FxDsp::makeHighShelf(
      sampleRate_, 3500.0f, 0.707f, highDb_.load(std::memory_order_relaxed)));
}

FX_HOT_FUNC void GraphicEq::process(float32_t *pLeft, float32_t *pRight,
                                    uint32_t numFrames) {
  if (needsUpdate_.exchange(false, std::memory_order_acquire)) {
    updateFilters();
  }

  lowShelf_.processBlock(pLeft, pRight, numFrames);
  midPeak_.processBlock(pLeft, pRight, numFrames);
  highShelf_.processBlock(pLeft, pRight, numFrames);

  const float32_t level{level_.load(std::memory_order_relaxed)};
  if (level != 1.0f) {
    for (uint32_t i = 0U; i < numFrames; ++i) {
      pLeft[i] *= level;
      pRight[i] *= level;
    }
  }
}
