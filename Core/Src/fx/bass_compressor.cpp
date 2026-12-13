/**
 * @file bass_compressor.cpp
 * @brief Soft-knee stereo-linked bass compressor implementation.
 */

#include "fx/bass_compressor.hpp"
#include <cmath>

BassCompressor::BassCompressor(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  resetState();
}

EffectParamDesc BassCompressor::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"THRESH", "dB", -40.0f, 0.0f, 1.0f, 0U};
  case 1U:
    return EffectParamDesc{"RATIO", "", 1.5f, 20.0f, 0.5f, 1U};
  case 2U:
    return EffectParamDesc{"ATTACK", "ms", 1.0f, 50.0f, 1.0f, 0U};
  case 3U:
    return EffectParamDesc{"RELS", "ms", 20.0f, 500.0f, 10.0f, 0U};
  case 4U:
    return EffectParamDesc{"MAKEUP", "dB", 0.0f, 24.0f, 1.0f, 0U};
  case 5U:
    return EffectParamDesc{"MIX", "%", 0.0f, 100.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t BassCompressor::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return thresholdDb_.load(std::memory_order_relaxed);
  case 1U:
    return ratio_.load(std::memory_order_relaxed);
  case 2U:
    return attackMs_.load(std::memory_order_relaxed);
  case 3U:
    return releaseMs_.load(std::memory_order_relaxed);
  case 4U:
    return makeupDb_.load(std::memory_order_relaxed);
  case 5U:
    return mix_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void BassCompressor::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    thresholdDb_.store(FxDsp::clampf(value, -40.0f, 0.0f),
                       std::memory_order_relaxed);
    break;
  case 1U:
    ratio_.store(FxDsp::clampf(value, 1.5f, 20.0f), std::memory_order_relaxed);
    break;
  case 2U:
    attackMs_.store(FxDsp::clampf(value, 1.0f, 50.0f),
                    std::memory_order_relaxed);
    break;
  case 3U:
    releaseMs_.store(FxDsp::clampf(value, 20.0f, 500.0f),
                     std::memory_order_relaxed);
    break;
  case 4U:
    makeupDb_.store(FxDsp::clampf(value, 0.0f, 24.0f),
                    std::memory_order_relaxed);
    break;
  case 5U:
    mix_.store(FxDsp::clampf(value, 0.0f, 100.0f) * 0.01f,
               std::memory_order_relaxed);
    break;
  default:
    break;
  }
}

void BassCompressor::resetDefaults() {
  setParam(0U, -18.0f);
  setParam(1U, 4.0f);
  setParam(2U, 10.0f);
  setParam(3U, 120.0f);
  setParam(4U, 4.0f);
  setParam(5U, 100.0f);
}

void BassCompressor::resetState() {
  envLin_ = 0.0f;
  smoothedGain_ = 1.0f;
  gainReductionDb_.store(0.0f, std::memory_order_relaxed);
}

FX_HOT_FUNC void BassCompressor::process(float32_t *pLeft, float32_t *pRight,
                                         uint32_t numFrames) {
  if (numFrames == 0U) {
    return;
  }

  const float32_t threshDb{thresholdDb_.load(std::memory_order_relaxed)};
  const float32_t ratio{ratio_.load(std::memory_order_relaxed)};
  const float32_t attCoeff{FxDsp::timeMsToCoeff(
      attackMs_.load(std::memory_order_relaxed), sampleRate_)};
  const float32_t relCoeff{FxDsp::timeMsToCoeff(
      releaseMs_.load(std::memory_order_relaxed), sampleRate_)};
  const float32_t makeupLin{
      FxDsp::dbToLinear(makeupDb_.load(std::memory_order_relaxed))};
  const float32_t wetMix{mix_.load(std::memory_order_relaxed)};
  const float32_t dryMix{1.0f - wetMix};

  // Smooth detector envelope over the 1 ms block (hybrid peak + RMS)
  float32_t env{envLin_};
  float32_t sumSq{0.0f};
  float32_t blockPeak{0.0f};
  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t absL{std::fabs(pLeft[i])};
    const float32_t absR{std::fabs(pRight[i])};
    const float32_t pk{(absL > absR) ? absL : absR};
    if (pk > blockPeak) {
      blockPeak = pk;
    }
    sumSq += 0.5f * (pLeft[i] * pLeft[i] + pRight[i] * pRight[i]);
  }
  const float32_t blockRms{
      std::sqrt(sumSq / static_cast<float32_t>(numFrames))};
  const float32_t detector{0.5f * blockPeak + 0.5f * blockRms};

  // Block-level envelope ballistic approximation (1 ms step)
  const float32_t blockAtt{FxDsp::timeMsToCoeff(
      attackMs_.load(std::memory_order_relaxed),
      sampleRate_ / static_cast<float32_t>(numFrames))};
  const float32_t blockRel{FxDsp::timeMsToCoeff(
      releaseMs_.load(std::memory_order_relaxed),
      sampleRate_ / static_cast<float32_t>(numFrames))};
  const float32_t envCoeff{(detector > env) ? blockAtt : blockRel};
  env += envCoeff * (detector - env);
  envLin_ = FxDsp::flushDenormal(env);

  // Compute soft-knee gain reduction in dB once per 1 ms block
  const float32_t envDb{FxDsp::linearToDb(env)};
  const float32_t halfKnee{0.5f * kKneeWidthDb};
  const float32_t overDb{envDb - threshDb};
  float32_t grDb{0.0f};
  if (overDb > halfKnee) {
    grDb = -(overDb * (1.0f - (1.0f / ratio)));
  } else if (overDb > -halfKnee) {
    const float32_t x{overDb + halfKnee};
    grDb = -((1.0f - (1.0f / ratio)) * x * x) / (2.0f * kKneeWidthDb);
  }

  gainReductionDb_.store(grDb, std::memory_order_relaxed);
  const float32_t targetCompGain{FxDsp::dbToLinear(grDb) * makeupLin};

  float32_t gain{smoothedGain_};
  for (uint32_t i = 0U; i < numFrames; ++i) {
    const float32_t coeff{(targetCompGain < gain) ? attCoeff : relCoeff};
    gain += coeff * (targetCompGain - gain);

    const float32_t dryL{pLeft[i]};
    const float32_t dryR{pRight[i]};
    pLeft[i] = dryL * dryMix + (dryL * gain) * wetMix;
    pRight[i] = dryR * dryMix + (dryR * gain) * wetMix;
  }
  smoothedGain_ = gain;
}
