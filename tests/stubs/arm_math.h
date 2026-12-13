/**
 * @file arm_math.h
 * @brief Host-test stub providing CMSIS-DSP float32_t and reference biquad/FIR
 *        implementations so all audio effects can be unit-tested on the host.
 */

#pragma once

#include <cstdint>
#include <cstring>

typedef float float32_t;

struct arm_biquad_casd_df1_inst_f32 {
  uint32_t numStages;
  float32_t *pState;
  const float32_t *pCoeffs;
};

inline void arm_biquad_cascade_df1_init_f32(arm_biquad_casd_df1_inst_f32 *S,
                                            uint8_t numStages,
                                            const float32_t *pCoeffs,
                                            float32_t *pState) {
  S->numStages = numStages;
  S->pCoeffs = pCoeffs;
  S->pState = pState;
  std::memset(pState, 0, sizeof(float32_t) * 4U * numStages);
}

inline void arm_biquad_cascade_df1_f32(const arm_biquad_casd_df1_inst_f32 *S,
                                       const float32_t *pSrc, float32_t *pDst,
                                       uint32_t blockSize) {
  const float32_t *in = pSrc;
  for (uint32_t stage = 0U; stage < S->numStages; ++stage) {
    const float32_t *c = S->pCoeffs + stage * 5U;
    float32_t *st = S->pState + stage * 4U;
    float32_t x1 = st[0], x2 = st[1], y1 = st[2], y2 = st[3];
    for (uint32_t n = 0U; n < blockSize; ++n) {
      const float32_t x0 = in[n];
      const float32_t y0 =
          c[0] * x0 + c[1] * x1 + c[2] * x2 + c[3] * y1 + c[4] * y2;
      x2 = x1;
      x1 = x0;
      y2 = y1;
      y1 = y0;
      pDst[n] = y0;
    }
    st[0] = x1;
    st[1] = x2;
    st[2] = y1;
    st[3] = y2;
    in = pDst;
  }
}

struct arm_fir_instance_f32 {
  uint16_t numTaps;
  float32_t *pState;
  const float32_t *pCoeffs;
};

inline void arm_fir_init_f32(arm_fir_instance_f32 *S, uint16_t numTaps,
                             const float32_t *pCoeffs, float32_t *pState,
                             uint32_t blockSize) {
  S->numTaps = numTaps;
  S->pCoeffs = pCoeffs;
  S->pState = pState;
  std::memset(pState, 0, sizeof(float32_t) * (numTaps + blockSize - 1U));
}

inline void arm_fir_f32(const arm_fir_instance_f32 *S, const float32_t *pSrc,
                        float32_t *pDst, uint32_t blockSize) {
  const uint16_t numTaps = S->numTaps;
  float32_t *pState = S->pState;
  float32_t *pStateCurnt = pState + (numTaps - 1U);
  for (uint32_t n = 0U; n < blockSize; ++n) {
    pStateCurnt[n] = pSrc[n];
  }
  for (uint32_t n = 0U; n < blockSize; ++n) {
    float32_t acc = 0.0f;
    for (uint16_t k = 0U; k < numTaps; ++k) {
      // CMSIS-DSP stores pCoeffs in time-reversed order: {b[M-1], ..., b[0]}
      acc += pState[n + k] * S->pCoeffs[k];
    }
    pDst[n] = acc;
  }
  std::memmove(pState, pState + blockSize, sizeof(float32_t) * (numTaps - 1U));
}
