/**
 * @file cabinet_sim.cpp
 * @brief Lightweight bass cabinet IR simulator implementation (32-tap FIR + voicing).
 */

#include "fx/cabinet_sim.hpp"
#include <cmath>
#include <cstdio>

namespace {
constexpr std::array<const char *, CabinetSim::kNumCabTypes> kCabNames{{
    "8x10",
    "4x10",
    "1x15",
    "2x12",
}};

// Time-reversed 32-tap speaker cone/enclosure short IR kernels (DC gain ~1.0).
// Stored in CMSIS-DSP arm_fir_f32 order: {h[31], h[30], ..., h[0]}.
constexpr std::array<std::array<float32_t, CabinetSim::kNumTaps>,
                     CabinetSim::kNumCabTypes>
    kCabIrKernels{{
        // 0: 8x10 Sealed Fridge (tight punch, smooth roll-off above ~3.8 kHz)
        {{-0.002f, -0.003f, -0.002f, 0.001f, 0.004f, 0.005f, 0.003f, -0.002f,
          -0.007f, -0.008f, -0.004f, 0.005f, 0.014f, 0.018f, 0.012f, -0.004f,
          -0.022f, -0.032f, -0.024f, 0.004f, 0.044f, 0.078f, 0.092f, 0.080f,
          0.048f, 0.024f, 0.042f, 0.115f, 0.215f, 0.255f, 0.130f, -0.088f}},
        // 1: 4x10 Modern Ported (crisp transient attack, extended top end)
        {{-0.001f, -0.002f, -0.001f, 0.002f, 0.003f, 0.002f, -0.002f, -0.005f,
          -0.004f, 0.001f, 0.008f, 0.010f, 0.006f, -0.005f, -0.015f, -0.016f,
          -0.005f, 0.014f, 0.028f, 0.026f, 0.006f, -0.020f, -0.032f, -0.018f,
          0.024f, 0.078f, 0.118f, 0.125f, 0.145f, 0.255f, 0.245f, 0.020f}},
        // 2: 1x15 Vintage Warm (deep low-mid body, mellow top roll-off)
        {{0.003f, 0.005f, 0.007f, 0.008f, 0.008f, 0.007f, 0.004f, 0.001f,
          -0.002f, -0.004f, -0.003f, 0.001f, 0.009f, 0.018f, 0.027f, 0.035f,
          0.040f, 0.043f, 0.044f, 0.046f, 0.051f, 0.060f, 0.072f, 0.086f,
          0.098f, 0.106f, 0.108f, 0.098f, 0.076f, 0.044f, 0.010f, -0.106f}},
        // 3: 2x12 Mid-Forward (rock grit & punchy upper-mid focus)
        {{-0.002f, -0.003f, -0.001f, 0.003f, 0.006f, 0.005f, 0.000f, -0.006f,
          -0.009f, -0.006f, 0.003f, 0.013f, 0.017f, 0.010f, -0.006f, -0.022f,
          -0.026f, -0.012f, 0.016f, 0.045f, 0.058f, 0.046f, 0.014f, -0.018f,
          -0.022f, 0.016f, 0.092f, 0.178f, 0.238f, 0.228f, 0.128f, 0.012f}},
    }};

struct CabProfile {
  float32_t hpfHz;
  float32_t resoHz;
  float32_t resoBaseDb;
  float32_t scoopHz;
  float32_t scoopDb;
  float32_t hornHz;
  float32_t hornBaseDb;
};

constexpr std::array<CabProfile, CabinetSim::kNumCabTypes> kCabProfiles{{
    // 8x10: tight 42 Hz roll-off, 105 Hz punch, slight 550 Hz scoop
    {42.0f, 105.0f, 2.5f, 550.0f, -2.0f, 3400.0f, -2.0f},
    // 4x10: 38 Hz ported low, 90 Hz resonance, airy 4 kHz horn
    {38.0f, 90.0f, 1.5f, 450.0f, -1.5f, 4000.0f, 1.0f},
    // 1x15: 35 Hz deep low, 75 Hz thump, rolled-off top
    {35.0f, 75.0f, 3.0f, 800.0f, -2.5f, 2800.0f, -4.5f},
    // 2x12: 45 Hz tight, 115 Hz punch, forward 700 Hz midrange
    {45.0f, 115.0f, 2.0f, 700.0f, 2.0f, 3200.0f, -1.5f},
}};
} // namespace

CabinetSim::CabinetSim(float32_t sampleRate) : sampleRate_(sampleRate) {
  resetDefaults();
  updateVoicing();
  needsUpdate_.store(false, std::memory_order_relaxed);
  resetState();
}

EffectParamDesc CabinetSim::paramDesc(size_t index) const {
  switch (index) {
  case 0U:
    return EffectParamDesc{"TYPE", "", 0.0f,
                           static_cast<float32_t>(kNumCabTypes - 1U), 1.0f, 0U};
  case 1U:
    return EffectParamDesc{"RESO", "dB", -6.0f, 6.0f, 1.0f, 0U};
  case 2U:
    return EffectParamDesc{"HORN", "dB", -12.0f, 6.0f, 1.0f, 0U};
  case 3U:
    return EffectParamDesc{"LEVEL", "%", 50.0f, 150.0f, 5.0f, 0U};
  default:
    return Effector::paramDesc(index);
  }
}

float32_t CabinetSim::getParam(size_t index) const {
  switch (index) {
  case 0U:
    return static_cast<float32_t>(cabType_.load(std::memory_order_relaxed));
  case 1U:
    return resoDb_.load(std::memory_order_relaxed);
  case 2U:
    return hornDb_.load(std::memory_order_relaxed);
  case 3U:
    return level_.load(std::memory_order_relaxed) * 100.0f;
  default:
    return 0.0f;
  }
}

void CabinetSim::setParam(size_t index, float32_t value) {
  switch (index) {
  case 0U: {
    const int idx{static_cast<int>(std::floor(value + 0.5f))};
    const uint8_t clamped{static_cast<uint8_t>(
        (idx < 0)
            ? 0
            : ((idx >= static_cast<int>(kNumCabTypes))
                   ? static_cast<int>(kNumCabTypes - 1U)
                   : idx))};
    cabType_.store(clamped, std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
    break;
  }
  case 1U:
    resoDb_.store(FxDsp::clampf(value, -6.0f, 6.0f),
                  std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
    break;
  case 2U:
    hornDb_.store(FxDsp::clampf(value, -12.0f, 6.0f),
                  std::memory_order_relaxed);
    needsUpdate_.store(true, std::memory_order_release);
    break;
  case 3U:
    level_.store(FxDsp::clampf(value, 50.0f, 150.0f) * 0.01f,
                 std::memory_order_relaxed);
    break;
  default:
    break;
  }
}

const char *CabinetSim::formatParamValue(size_t index, float32_t value,
                                         char *buf, size_t bufSize) const {
  if (index == 0U && buf != nullptr && bufSize > 0U) {
    const int idx{static_cast<int>(std::floor(value + 0.5f))};
    const size_t safeIdx{
        (idx < 0) ? 0U
                  : ((static_cast<size_t>(idx) >= kNumCabTypes)
                         ? (kNumCabTypes - 1U)
                         : static_cast<size_t>(idx))};
    std::snprintf(buf, bufSize, "%s", kCabNames[safeIdx]);
    return buf;
  }
  return nullptr;
}

void CabinetSim::resetDefaults() {
  setParam(0U, 0.0f);
  setParam(1U, 0.0f);
  setParam(2U, 0.0f);
  setParam(3U, 100.0f);
}

void CabinetSim::resetState() {
  stateL_.fill(0.0f);
  stateR_.fill(0.0f);
  subHpf_.reset();
  cabReso_.reset();
  cabScoop_.reset();
  hornShelf_.reset();
}

void CabinetSim::updateVoicing() {
  const size_t type{
      static_cast<size_t>(cabType_.load(std::memory_order_relaxed))};
  const size_t safeType{(type < kNumCabTypes) ? type : 0U};
  const CabProfile &prof{kCabProfiles[safeType]};

  arm_fir_init_f32(&firL_, kNumTaps, kCabIrKernels[safeType].data(),
                   stateL_.data(), AudioConfig::FramesPerBlock);
  arm_fir_init_f32(&firR_, kNumTaps, kCabIrKernels[safeType].data(),
                   stateR_.data(), AudioConfig::FramesPerBlock);

  subHpf_.setCoeffs(FxDsp::makeHighPass(sampleRate_, prof.hpfHz, 0.707f));
  cabReso_.setCoeffs(FxDsp::makePeakingEq(
      sampleRate_, prof.resoHz, 1.4f,
      prof.resoBaseDb + resoDb_.load(std::memory_order_relaxed)));
  cabScoop_.setCoeffs(
      FxDsp::makePeakingEq(sampleRate_, prof.scoopHz, 1.0f, prof.scoopDb));
  hornShelf_.setCoeffs(FxDsp::makeHighShelf(
      sampleRate_, prof.hornHz, 0.707f,
      prof.hornBaseDb + hornDb_.load(std::memory_order_relaxed)));
}

FX_HOT_FUNC void CabinetSim::process(float32_t *pLeft, float32_t *pRight,
                                     uint32_t numFrames) {
  if (needsUpdate_.exchange(false, std::memory_order_acquire)) {
    updateVoicing();
  }

  const uint32_t frames{(numFrames <= AudioConfig::FramesPerBlock)
                            ? numFrames
                            : AudioConfig::FramesPerBlock};
  if (frames == 0U) {
    return;
  }

  std::array<float32_t, AudioConfig::FramesPerBlock> tmpL{};
  std::array<float32_t, AudioConfig::FramesPerBlock> tmpR{};

  arm_fir_f32(&firL_, pLeft, tmpL.data(), frames);
  arm_fir_f32(&firR_, pRight, tmpR.data(), frames);

  subHpf_.processBlock(tmpL.data(), tmpR.data(), frames);
  cabReso_.processBlock(tmpL.data(), tmpR.data(), frames);
  cabScoop_.processBlock(tmpL.data(), tmpR.data(), frames);
  hornShelf_.processBlock(tmpL.data(), tmpR.data(), frames);

  const float32_t level{level_.load(std::memory_order_relaxed)};
  for (uint32_t i = 0U; i < frames; ++i) {
    pLeft[i] = tmpL[i] * level;
    pRight[i] = tmpR[i] * level;
  }
}
