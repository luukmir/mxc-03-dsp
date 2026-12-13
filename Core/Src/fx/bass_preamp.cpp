/**
 * @file bass_preamp.cpp
 * @brief Bass preamp effect implementation with self-describing UI parameters.
 */

#include "fx/bass_preamp.hpp"
#include "audio/audio_system.hpp"
#include "fx/fx_dsp_utils.hpp"
#include <cmath>

EffectParamDesc BassPreAmp::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"BASS", "dB", 0.0f, EffectorSpecs::kMaxBoostDB, 1.0f,
                           0U};
  case 1U:
    return EffectParamDesc{"TREB", "dB", 0.0f, EffectorSpecs::kMaxBoostDB, 1.0f,
                           0U};
  case 2U:
    return EffectParamDesc{"VOL", "%", 0.0f, 150.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t BassPreAmp::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return rawBass_.load(std::memory_order_relaxed) * EffectorSpecs::kMaxBoostDB;
  case 1U:
    return rawTreble_.load(std::memory_order_relaxed) *
           EffectorSpecs::kMaxBoostDB;
  case 2U:
    return rawVolume_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void BassPreAmp::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U:
    setBass(value / EffectorSpecs::kMaxBoostDB);
    break;
  case 1U:
    setTreble(value / EffectorSpecs::kMaxBoostDB);
    break;
  case 2U:
    setVolume(value / 100.0f);
    break;
  default:
    break;
  }
}

FX_HOT_FUNC void BassPreAmp::process(float32_t *pLeft, float32_t *pRight,
                                     uint32_t numFrames) {
  if (needsUpdate_.exchange(false, std::memory_order_acquire)) {
    updateCoeffs();
  }

  arm_biquad_cascade_df1_f32(&bassL_, pLeft, pLeft, numFrames);
  arm_biquad_cascade_df1_f32(&bassR_, pRight, pRight, numFrames);
  arm_biquad_cascade_df1_f32(&trebleL_, pLeft, pLeft, numFrames);
  arm_biquad_cascade_df1_f32(&trebleR_, pRight, pRight, numFrames);

  const float32_t vol{rawVolume_.load(std::memory_order_relaxed)};
  for (uint32_t i = 0U; i < numFrames; ++i) {
    pLeft[i] *= vol;
    pRight[i] *= vol;
  }
}

void BassPreAmp::updateCoeffs() {
  const float32_t bass{rawBass_.load(std::memory_order_relaxed)};
  const float32_t treble{rawTreble_.load(std::memory_order_relaxed)};
  calcLowShelf(coeffsBass_.data(), sampleRate_, EffectorSpecs::kBassFrequency,
               EffectorSpecs::kBassQ, bass * EffectorSpecs::kMaxBoostDB);
  calcHighShelf(coeffsTreble_.data(), sampleRate_,
                EffectorSpecs::kTrebleFrequency, EffectorSpecs::kTrebleQ,
                treble * EffectorSpecs::kMaxBoostDB);
}

void BassPreAmp::calcLowShelf(float *coeffs, float fs, float f0, float Q,
                              float gainDB) {
  // Adapted from Robert Bristow-Johnson's Audio EQ Cookbook
  const float32_t A{std::pow(10.0f, gainDB / 40.0f)};
  const float32_t w0{2.0f * Audio::Math::Pi * f0 / fs};
  const float32_t sinW0{std::sin(w0)};
  const float32_t cosW0{std::cos(w0)};
  const float32_t alpha{sinW0 / (2.0f * Q)};
  const float32_t beta{2.0f * std::sqrt(A) * alpha};

  const float32_t b0{A * ((A + 1.0f) - (A - 1.0f) * cosW0 + beta)};
  const float32_t b1{2.0f * A * ((A - 1.0f) - (A + 1.0f) * cosW0)};
  const float32_t b2{A * ((A + 1.0f) - (A - 1.0f) * cosW0 - beta)};
  const float32_t a0{(A + 1.0f) + (A - 1.0f) * cosW0 + beta};
  const float32_t a1{-2.0f * ((A - 1.0f) + (A + 1.0f) * cosW0)};
  const float32_t a2{(A + 1.0f) + (A - 1.0f) * cosW0 - beta};

  const float32_t invA0{1.0f / a0};
  coeffs[0] = b0 * invA0;
  coeffs[1] = b1 * invA0;
  coeffs[2] = b2 * invA0;
  coeffs[3] = -a1 * invA0;
  coeffs[4] = -a2 * invA0;
}

void BassPreAmp::calcHighShelf(float *coeffs, float fs, float f0, float Q,
                               float gainDB) {
  // Adapted from Robert Bristow-Johnson's Audio EQ Cookbook
  const float32_t A{std::pow(10.0f, gainDB / 40.0f)};
  const float32_t w0{2.0f * Audio::Math::Pi * f0 / fs};
  const float32_t sinW0{std::sin(w0)};
  const float32_t cosW0{std::cos(w0)};
  const float32_t alpha{sinW0 / (2.0f * Q)};
  const float32_t beta{2.0f * std::sqrt(A) * alpha};

  const float32_t b0{A * ((A + 1.0f) + (A - 1.0f) * cosW0 + beta)};
  const float32_t b1{-2.0f * A * ((A - 1.0f) + (A + 1.0f) * cosW0)};
  const float32_t b2{A * ((A + 1.0f) + (A - 1.0f) * cosW0 - beta)};
  const float32_t a0{(A + 1.0f) - (A - 1.0f) * cosW0 + beta};
  const float32_t a1{2.0f * ((A - 1.0f) - (A + 1.0f) * cosW0)};
  const float32_t a2{(A + 1.0f) - (A - 1.0f) * cosW0 - beta};

  const float32_t invA0{1.0f / a0};
  coeffs[0] = b0 * invA0;
  coeffs[1] = b1 * invA0;
  coeffs[2] = b2 * invA0;
  coeffs[3] = -a1 * invA0;
  coeffs[4] = -a2 * invA0;
}
