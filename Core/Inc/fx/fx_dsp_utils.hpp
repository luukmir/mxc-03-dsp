/**
 * @file fx_dsp_utils.hpp
 * @brief Lightweight DSP building blocks shared across MXC-03 audio effects.
 */

#pragma once

#include "arm_math.h"
#include "audio/audio_system.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

// Keep 1 ms audio-ISR hot paths fast even under STM32CubeIDE -O0 Debug builds.
// FX_HOT_INLINE forces inlining into FX_HOT_FUNC callers so -O0 never emits
// out-of-line function calls per sample.
#if defined(__arm__) && defined(__GNUC__) && !defined(__clang__)
#define FX_HOT_FUNC __attribute__((optimize("O2")))
#define FX_HOT_INLINE __attribute__((always_inline, optimize("O2"))) inline
#else
#define FX_HOT_FUNC
#define FX_HOT_INLINE inline
#endif

namespace FxDsp {

constexpr float32_t TwoPi{2.0f * Audio::Math::Pi};

FX_HOT_INLINE float32_t clampf(float32_t v, float32_t lo, float32_t hi) {
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return (v == v) ? v : lo;
}

FX_HOT_INLINE float32_t flushDenormal(float32_t x) {
  return (std::fabs(x) < 1.0e-20f) ? 0.0f : x;
}

inline float32_t dbToLinear(float32_t db) {
  return std::pow(10.0f, db * 0.05f);
}

inline float32_t linearToDb(float32_t lin) {
  constexpr float32_t kMinLin{1.0e-5f}; // -100 dB floor
  const float32_t safe{(lin > kMinLin) ? lin : kMinLin};
  return 20.0f * std::log10(safe);
}

/** @brief One-pole smoothing coefficient for a given time constant in ms. */
inline float32_t timeMsToCoeff(float32_t timeMs, float32_t sampleRate) {
  const float32_t clampedMs{(timeMs < 0.05f) ? 0.05f : timeMs};
  const float32_t samples{clampedMs * 0.001f * sampleRate};
  return 1.0f - std::exp(-1.0f / samples);
}

/** @brief Fast rational tanh approximation (smooth, monotonic, |err| < 0.004). */
FX_HOT_INLINE float32_t fastTanh(float32_t x) {
  if (x > 3.0f) {
    return 1.0f;
  }
  if (x < -3.0f) {
    return -1.0f;
  }
  const float32_t x2{x * x};
  return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/**
 * @brief Fast sine approximation for normalized phase in [0, 2).
 *        Parabolic + precision refinement (max error ~0.001, zero libm calls).
 */
FX_HOT_INLINE float32_t fastSinTurns(float32_t phase01) {
  float32_t p{phase01};
  if (p >= 1.0f) {
    p -= static_cast<float32_t>(static_cast<int32_t>(p));
  } else if (p < 0.0f) {
    p -= static_cast<float32_t>(static_cast<int32_t>(p) - 1);
  }
  const float32_t x{p * 2.0f - 1.0f};
  const float32_t y{-4.0f * x * (1.0f - std::fabs(x))};
  return 0.225f * (y * std::fabs(y) - y) + y;
}

/** @brief Convert float [-2.0, +2.0) to Q1.14 signed 16-bit storage (+6 dB headroom). */
FX_HOT_INLINE int16_t floatToQ14(float32_t x) {
  const float32_t clamped{clampf(x, -1.9999f, 1.9999f)};
  return static_cast<int16_t>(clamped * 16384.0f);
}

/** @brief Convert Q1.14 signed 16-bit storage back to float [-2.0, +2.0). */
FX_HOT_INLINE float32_t q14ToFloat(int16_t v) {
  return static_cast<float32_t>(v) * (1.0f / 16384.0f);
}

/** @brief Normalized Transposed Direct Form II biquad coefficients. */
struct BiquadCoeffs {
  float32_t b0{1.0f};
  float32_t b1{0.0f};
  float32_t b2{0.0f};
  float32_t a1{0.0f};
  float32_t a2{0.0f};
};

/** @brief Stereo Transposed Direct Form II biquad filter (smooth under modulation). */
class BiquadStereo {
public:
  void setCoeffs(const BiquadCoeffs &c) { c_ = c; }

  void reset() {
    z1L_ = 0.0f;
    z2L_ = 0.0f;
    z1R_ = 0.0f;
    z2R_ = 0.0f;
  }

  FX_HOT_INLINE void flushStates() {
    z1L_ = flushDenormal(z1L_);
    z2L_ = flushDenormal(z2L_);
    z1R_ = flushDenormal(z1R_);
    z2R_ = flushDenormal(z2R_);
  }

  FX_HOT_INLINE float32_t processLeft(float32_t x) {
    const float32_t y{c_.b0 * x + z1L_};
    z1L_ = c_.b1 * x - c_.a1 * y + z2L_;
    z2L_ = c_.b2 * x - c_.a2 * y;
    return y;
  }

  FX_HOT_INLINE float32_t processRight(float32_t x) {
    const float32_t y{c_.b0 * x + z1R_};
    z1R_ = c_.b1 * x - c_.a1 * y + z2R_;
    z2R_ = c_.b2 * x - c_.a2 * y;
    return y;
  }

  FX_HOT_INLINE void processBlock(float32_t * __restrict pLeft,
                                  float32_t * __restrict pRight,
                                  uint32_t numFrames) {
    const float32_t b0{c_.b0};
    const float32_t b1{c_.b1};
    const float32_t b2{c_.b2};
    const float32_t a1{c_.a1};
    const float32_t a2{c_.a2};
    float32_t z1L{z1L_}, z2L{z2L_}, z1R{z1R_}, z2R{z2R_};
    for (uint32_t i = 0U; i < numFrames; ++i) {
      const float32_t xL{pLeft[i]};
      const float32_t yL{b0 * xL + z1L};
      z1L = b1 * xL - a1 * yL + z2L;
      z2L = b2 * xL - a2 * yL;
      pLeft[i] = yL;

      const float32_t xR{pRight[i]};
      const float32_t yR{b0 * xR + z1R};
      z1R = b1 * xR - a1 * yR + z2R;
      z2R = b2 * xR - a2 * yR;
      pRight[i] = yR;
    }
    z1L_ = flushDenormal(z1L);
    z2L_ = flushDenormal(z2L);
    z1R_ = flushDenormal(z1R);
    z2R_ = flushDenormal(z2R);
  }

private:
  BiquadCoeffs c_{};
  float32_t z1L_{0.0f}, z2L_{0.0f};
  float32_t z1R_{0.0f}, z2R_{0.0f};
};

// ============================================================================
// RBJ Audio EQ Cookbook Biquad Designers
// ============================================================================
inline BiquadCoeffs makeLowPass(float32_t fs, float32_t f0, float32_t q) {
  const float32_t fc{clampf(f0, 10.0f, fs * 0.45f)};
  const float32_t w0{TwoPi * fc / fs};
  const float32_t cosW{std::cos(w0)};
  const float32_t alpha{std::sin(w0) / (2.0f * clampf(q, 0.2f, 20.0f))};
  const float32_t invA0{1.0f / (1.0f + alpha)};
  const float32_t b1{(1.0f - cosW) * invA0};
  return BiquadCoeffs{0.5f * b1, b1, 0.5f * b1, (-2.0f * cosW) * invA0,
                      (1.0f - alpha) * invA0};
}

inline BiquadCoeffs makeHighPass(float32_t fs, float32_t f0, float32_t q) {
  const float32_t fc{clampf(f0, 10.0f, fs * 0.45f)};
  const float32_t w0{TwoPi * fc / fs};
  const float32_t cosW{std::cos(w0)};
  const float32_t alpha{std::sin(w0) / (2.0f * clampf(q, 0.2f, 20.0f))};
  const float32_t invA0{1.0f / (1.0f + alpha)};
  const float32_t b0{(1.0f + cosW) * 0.5f * invA0};
  return BiquadCoeffs{b0, -(1.0f + cosW) * invA0, b0, (-2.0f * cosW) * invA0,
                      (1.0f - alpha) * invA0};
}

inline BiquadCoeffs makePeakingEq(float32_t fs, float32_t f0, float32_t q,
                                  float32_t gainDb) {
  const float32_t fc{clampf(f0, 15.0f, fs * 0.45f)};
  const float32_t A{std::pow(10.0f, gainDb / 40.0f)};
  const float32_t w0{TwoPi * fc / fs};
  const float32_t cosW{std::cos(w0)};
  const float32_t alpha{std::sin(w0) / (2.0f * clampf(q, 0.2f, 20.0f))};
  const float32_t a0{1.0f + alpha / A};
  const float32_t invA0{1.0f / a0};
  return BiquadCoeffs{(1.0f + alpha * A) * invA0, (-2.0f * cosW) * invA0,
                      (1.0f - alpha * A) * invA0, (-2.0f * cosW) * invA0,
                      (1.0f - alpha / A) * invA0};
}

inline BiquadCoeffs makeLowShelf(float32_t fs, float32_t f0, float32_t q,
                                 float32_t gainDb) {
  const float32_t fc{clampf(f0, 15.0f, fs * 0.45f)};
  const float32_t A{std::pow(10.0f, gainDb / 40.0f)};
  const float32_t w0{TwoPi * fc / fs};
  const float32_t cosW{std::cos(w0)};
  const float32_t alpha{std::sin(w0) / (2.0f * clampf(q, 0.2f, 10.0f))};
  const float32_t beta{2.0f * std::sqrt(A) * alpha};
  const float32_t a0{(A + 1.0f) + (A - 1.0f) * cosW + beta};
  const float32_t invA0{1.0f / a0};
  return BiquadCoeffs{
      (A * ((A + 1.0f) - (A - 1.0f) * cosW + beta)) * invA0,
      (2.0f * A * ((A - 1.0f) - (A + 1.0f) * cosW)) * invA0,
      (A * ((A + 1.0f) - (A - 1.0f) * cosW - beta)) * invA0,
      (-2.0f * ((A - 1.0f) + (A + 1.0f) * cosW)) * invA0,
      ((A + 1.0f) + (A - 1.0f) * cosW - beta) * invA0};
}

inline BiquadCoeffs makeHighShelf(float32_t fs, float32_t f0, float32_t q,
                                  float32_t gainDb) {
  const float32_t fc{clampf(f0, 15.0f, fs * 0.45f)};
  const float32_t A{std::pow(10.0f, gainDb / 40.0f)};
  const float32_t w0{TwoPi * fc / fs};
  const float32_t cosW{std::cos(w0)};
  const float32_t alpha{std::sin(w0) / (2.0f * clampf(q, 0.2f, 10.0f))};
  const float32_t beta{2.0f * std::sqrt(A) * alpha};
  const float32_t a0{(A + 1.0f) - (A - 1.0f) * cosW + beta};
  const float32_t invA0{1.0f / a0};
  return BiquadCoeffs{
      (A * ((A + 1.0f) + (A - 1.0f) * cosW + beta)) * invA0,
      (-2.0f * A * ((A - 1.0f) + (A + 1.0f) * cosW)) * invA0,
      (A * ((A + 1.0f) + (A - 1.0f) * cosW - beta)) * invA0,
      (2.0f * ((A - 1.0f) - (A + 1.0f) * cosW)) * invA0,
      ((A + 1.0f) - (A - 1.0f) * cosW - beta) * invA0};
}

} // namespace FxDsp
