/**
 * @file test_effects.cpp
 * @brief Comprehensive unit tests for the 15-effect catalog and 5-slot dynamic chain.
 */

#include "audio/audio_system.hpp"
#include "fx/effects_chain.hpp"
#include "test_framework.hpp"
#include <array>
#include <cmath>
#include <cstring>

namespace {
constexpr uint32_t kBlockFrames{AudioConfig::FramesPerBlock};
constexpr float32_t kSampleRate{static_cast<float32_t>(AudioConfig::SampleRate)};

bool isBlockFiniteAndBounded(const std::array<float32_t, kBlockFrames> &buf,
                             float32_t maxAbs) {
  for (float32_t s : buf) {
    if (!std::isfinite(s) || std::fabs(s) > maxAbs) {
      return false;
    }
  }
  return true;
}

float32_t blockRms(const std::array<float32_t, kBlockFrames> &buf) {
  float32_t sumSq{0.0f};
  for (float32_t s : buf) {
    sumSq += s * s;
  }
  return std::sqrt(sumSq / static_cast<float32_t>(kBlockFrames));
}

float32_t blockPeak(const std::array<float32_t, kBlockFrames> &buf) {
  float32_t pk{0.0f};
  for (float32_t s : buf) {
    const float32_t a{std::fabs(s)};
    if (a > pk) {
      pk = a;
    }
  }
  return pk;
}

void fillSine(std::array<float32_t, kBlockFrames> &left,
              std::array<float32_t, kBlockFrames> &right, float32_t freqHz,
              float32_t amp, uint32_t &sampleIndex) {
  const float32_t w{2.0f * Audio::Math::Pi * freqHz / kSampleRate};
  for (uint32_t i = 0U; i < kBlockFrames; ++i) {
    const float32_t s{amp * std::sin(w * static_cast<float32_t>(sampleIndex++))};
    left[i] = s;
    right[i] = s;
  }
}
} // namespace

TEST_CASE(fx_catalog_integrity) {
  FX::initializeChain();

  CHECK(FX::getCatalogEffect(FX::EffectId::None) == nullptr);
  CHECK(FX::getCatalogEffect(FX::EffectId::Count) == nullptr);

  for (size_t idRaw = 1U; idRaw < FX::CatalogCount; ++idRaw) {
    const auto id{static_cast<FX::EffectId>(idRaw)};
    Effector *fx{FX::getCatalogEffect(id)};
    CHECK(fx != nullptr);
    if (fx == nullptr) {
      continue;
    }

    CHECK(fx->name() != nullptr && std::strlen(fx->name()) > 0U);
    CHECK(fx->shortName() != nullptr && std::strlen(fx->shortName()) <= 3U);
    CHECK(fx->category() != EffectCategory::None);

    const size_t pCount{fx->paramCount()};
    CHECK(pCount >= 1U && pCount <= 6U); // Must fit SettingsStorage limit (6)

    for (size_t p = 0U; p < pCount; ++p) {
      const EffectParamDesc desc{fx->paramDesc(p)};
      CHECK(desc.name != nullptr && std::strlen(desc.name) > 0U);
      CHECK(desc.minVal < desc.maxVal);
      CHECK(desc.step > 0.0f);

      const float32_t defVal{fx->getParam(p)};
      CHECK(defVal >= desc.minVal - 1.0e-3f && defVal <= desc.maxVal + 1.0e-3f);

      // Verify clamping at extreme low/high values
      fx->setParam(p, desc.minVal - 9999.0f);
      CHECK_NEAR(fx->getParam(p), desc.minVal, 1.0e-2f);
      fx->setParam(p, desc.maxVal + 9999.0f);
      CHECK_NEAR(fx->getParam(p), desc.maxVal, 1.0e-2f);
    }
    fx->resetDefaults();
  }

  // Verify CabinetSim enum label formatting
  char buf[16]{};
  CHECK(std::strcmp(FX::cabinetSim.formatParamValue(0U, 0.0f, buf, sizeof(buf)),
                    "8x10") == 0);
  CHECK(std::strcmp(FX::cabinetSim.formatParamValue(0U, 1.0f, buf, sizeof(buf)),
                    "4x10") == 0);
  CHECK(std::strcmp(FX::cabinetSim.formatParamValue(0U, 2.0f, buf, sizeof(buf)),
                    "1x15") == 0);
  CHECK(std::strcmp(FX::cabinetSim.formatParamValue(0U, 3.0f, buf, sizeof(buf)),
                    "2x12") == 0);
}

TEST_CASE(fx_chain_dynamic_slots) {
  FX::initializeChain();

  CHECK(FX::populatedSlotCount() == FX::MaxChainCount);
  CHECK(FX::activeEffectCount() == 0U); // All bypassed on init

  // Bit-exact passthrough when bypassed
  std::array<float32_t, kBlockFrames> l{}, r{}, origL{}, origR{};
  uint32_t idx{0U};
  fillSine(l, r, 110.0f, 0.5f, idx);
  origL = l;
  origR = r;
  FX::processChain(l.data(), r.data(), kBlockFrames);
  for (uint32_t i = 0U; i < kBlockFrames; ++i) {
    CHECK_NEAR(l[i], origL[i], 1.0e-7f);
    CHECK_NEAR(r[i], origR[i], 1.0e-7f);
  }

  // Reject duplicate non-None assignment across slots
  const FX::EffectId slot0Id{FX::getSlotEffectId(0U)};
  CHECK(slot0Id != FX::EffectId::None);
  CHECK(!FX::setSlotEffect(1U, slot0Id));

  // Multiple empty slots are allowed
  CHECK(FX::setSlotEffect(3U, FX::EffectId::None));
  CHECK(FX::setSlotEffect(4U, FX::EffectId::None));
  CHECK(FX::populatedSlotCount() == 3U);

  // Cycling slot 3 skips already-assigned effects (slots 0, 1, 2)
  const FX::EffectId firstCycled{FX::cycleSlotEffect(3U, +1)};
  CHECK(firstCycled != FX::EffectId::None);
  CHECK(!FX::isEffectAssignedElsewhere(firstCycled, 3U));

  // Toggle bypass activates and deactivates cleanly
  FX::setBypass(0U, false);
  CHECK(FX::activeEffectCount() == 1U);
  FX::toggleBypass(0U);
  CHECK(FX::activeEffectCount() == 0U);
}

TEST_CASE(fx_all_15_stability_and_silence) {
  FX::initializeChain();

  std::array<float32_t, kBlockFrames> l{}, r{};

  for (size_t idRaw = 1U; idRaw < FX::CatalogCount; ++idRaw) {
    Effector *fx{FX::getCatalogEffect(static_cast<FX::EffectId>(idRaw))};
    CHECK(fx != nullptr);
    fx->resetDefaults();
    fx->resetState();

    // 1. Silence stability
    for (int blk = 0; blk < 20; ++blk) {
      l.fill(0.0f);
      r.fill(0.0f);
      fx->process(l.data(), r.data(), kBlockFrames);
      CHECK(isBlockFiniteAndBounded(l, 1.0e-4f));
      CHECK(isBlockFiniteAndBounded(r, 1.0e-4f));
    }

    // 2. Active bass tone stability (110 Hz @ -6 dBFS for 80 ms)
    uint32_t idx{0U};
    for (int blk = 0; blk < 80; ++blk) {
      fillSine(l, r, 110.0f, 0.5f, idx);
      fx->process(l.data(), r.data(), kBlockFrames);
      CHECK(isBlockFiniteAndBounded(l, 12.0f));
      CHECK(isBlockFiniteAndBounded(r, 12.0f));
    }

    // 3. Stress test at maximum parameter values (feedback/drive/gain)
    for (size_t p = 0U; p < fx->paramCount(); ++p) {
      fx->setParam(p, fx->paramDesc(p).maxVal);
    }
    for (int blk = 0; blk < 60; ++blk) {
      fillSine(l, r, 82.4f, 0.7f, idx);
      fx->process(l.data(), r.data(), kBlockFrames);
      CHECK(isBlockFiniteAndBounded(l, 20.0f));
      CHECK(isBlockFiniteAndBounded(r, 20.0f));
    }

    // 4. Tail decay without divergence on silence
    for (int blk = 0; blk < 120; ++blk) {
      l.fill(0.0f);
      r.fill(0.0f);
      fx->process(l.data(), r.data(), kBlockFrames);
      CHECK(isBlockFiniteAndBounded(l, 20.0f));
      CHECK(isBlockFiniteAndBounded(r, 20.0f));
    }

    fx->resetDefaults();
    fx->resetState();
  }
}

TEST_CASE(fx_noise_gate_and_compressor) {
  std::array<float32_t, kBlockFrames> l{}, r{};

  // NoiseGate: attenuate low-level hum (-70 dBFS), pass loud signal (-6 dBFS)
  NoiseGate gate{kSampleRate};
  gate.setParam(0U, -40.0f); // THRESH
  gate.setParam(1U, -60.0f); // RANGE
  gate.setParam(2U, 2.0f);   // ATTACK
  gate.setParam(3U, 0.0f);   // HOLD
  gate.setParam(4U, 20.0f);  // RELEASE

  uint32_t idx{0U};
  for (int blk = 0; blk < 150; ++blk) {
    fillSine(l, r, 60.0f, 0.0003f, idx); // ~-70 dBFS
    gate.process(l.data(), r.data(), kBlockFrames);
  }
  const float32_t gatedRms{blockRms(l)};
  CHECK(gatedRms < 0.00005f);

  for (int blk = 0; blk < 30; ++blk) {
    fillSine(l, r, 110.0f, 0.5f, idx); // -6 dBFS
    gate.process(l.data(), r.data(), kBlockFrames);
  }
  CHECK(blockRms(l) > 0.30f);

  // BassCompressor: engage GR when input exceeds threshold
  BassCompressor comp{kSampleRate};
  comp.setParam(0U, -24.0f); // THRESH
  comp.setParam(1U, 8.0f);   // RATIO
  comp.setParam(2U, 2.0f);   // ATTACK
  comp.setParam(4U, 0.0f);   // MAKEUP 0 dB
  comp.setParam(5U, 100.0f); // MIX 100%

  for (int blk = 0; blk < 50; ++blk) {
    fillSine(l, r, 110.0f, 0.6f, idx);
    comp.process(l.data(), r.data(), kBlockFrames);
  }
  CHECK(comp.getMeterValue() < -3.0f);
  CHECK(blockRms(l) < 0.30f);
}

TEST_CASE(fx_drive_eq_octaver_cab_functional) {
  std::array<float32_t, kBlockFrames> l{}, r{};
  uint32_t idx{0U};

  // SubOctaver produces non-zero sub output with DRY = 0%
  SubOctaver oct{kSampleRate};
  oct.setParam(0U, 0.0f);   // DRY 0%
  oct.setParam(1U, 100.0f); // OCT1 100%
  oct.setParam(2U, 0.0f);   // OCT2 0%
  float32_t subRms{0.0f};
  for (int blk = 0; blk < 60; ++blk) {
    fillSine(l, r, 110.0f, 0.5f, idx);
    oct.process(l.data(), r.data(), kBlockFrames);
    subRms = blockRms(l);
  }
  CHECK(subRms > 0.05f);

  // GraphicEq: +12 dB low boost > -12 dB low cut at 80 Hz
  GraphicEq eq{kSampleRate};
  eq.setParam(0U, 12.0f);
  for (int blk = 0; blk < 40; ++blk) {
    fillSine(l, r, 80.0f, 0.2f, idx);
    eq.process(l.data(), r.data(), kBlockFrames);
  }
  const float32_t boostRms{blockRms(l)};

  eq.resetState();
  eq.setParam(0U, -12.0f);
  for (int blk = 0; blk < 40; ++blk) {
    fillSine(l, r, 80.0f, 0.2f, idx);
    eq.process(l.data(), r.data(), kBlockFrames);
  }
  const float32_t cutRms{blockRms(l)};
  CHECK(boostRms > cutRms * 3.0f);

  // CabinetSim: all 4 IR types produce finite non-zero impulse response
  CabinetSim cab{kSampleRate};
  for (int t = 0; t < 4; ++t) {
    cab.setParam(0U, static_cast<float32_t>(t));
    cab.resetState();
    l.fill(0.0f);
    r.fill(0.0f);
    l[0] = 1.0f;
    r[0] = 1.0f;
    cab.process(l.data(), r.data(), kBlockFrames);
    CHECK(isBlockFiniteAndBounded(l, 4.0f));
    CHECK(blockPeak(l) > 0.05f);
  }
}

TEST_CASE(fx_delay_pingpong_and_reverb_tail) {
  std::array<float32_t, kBlockFrames> l{}, r{};

  // StereoDelay: 40 ms ping-pong -> L echo at ~20 ms, R echo at ~40 ms
  StereoDelay delay{kSampleRate};
  delay.setParam(0U, 40.0f);  // TIME 40 ms
  delay.setParam(1U, 40.0f);  // FDBK 40%
  delay.setParam(3U, 100.0f); // PONG 100%
  delay.setParam(4U, 100.0f); // MIX 100%
  delay.resetState();

  float32_t peakLAt20ms{0.0f};
  float32_t peakRAt40ms{0.0f};
  for (int ms = 0; ms < 50; ++ms) {
    l.fill(0.0f);
    r.fill(0.0f);
    if (ms == 0) {
      l[0] = 0.8f;
      r[0] = 0.8f;
    }
    delay.process(l.data(), r.data(), kBlockFrames);
    if (ms >= 19 && ms <= 21) {
      const float32_t p{blockPeak(l)};
      if (p > peakLAt20ms) {
        peakLAt20ms = p;
      }
    }
    if (ms >= 39 && ms <= 41) {
      const float32_t p{blockPeak(r)};
      if (p > peakRAt40ms) {
        peakRAt40ms = p;
      }
    }
  }
  CHECK(peakLAt20ms > 0.3f);
  CHECK(peakRAt40ms > 0.3f);

  // HallReverb: impulse produces stereo decorrelated decaying tail
  HallReverb rev{kSampleRate};
  rev.setParam(0U, 1.5f);   // DECAY 1.5 s
  rev.setParam(3U, 0.0f);   // PREDLY 0 ms
  rev.setParam(4U, 100.0f); // MIX 100%
  rev.resetState();

  float32_t earlyEnergy{0.0f};
  float32_t lateEnergy{0.0f};
  float32_t lrDiffMax{0.0f};

  for (int ms = 0; ms < 600; ++ms) {
    l.fill(0.0f);
    r.fill(0.0f);
    if (ms == 0) {
      l[0] = 0.9f;
      r[0] = 0.9f;
    }
    rev.process(l.data(), r.data(), kBlockFrames);
    const float32_t rms{blockRms(l)};
    if (ms >= 30 && ms < 120) {
      earlyEnergy += rms;
      for (uint32_t i = 0U; i < kBlockFrames; ++i) {
        const float32_t d{std::fabs(l[i] - r[i])};
        if (d > lrDiffMax) {
          lrDiffMax = d;
        }
      }
    } else if (ms >= 450 && ms < 540) {
      lateEnergy += rms;
    }
  }
  CHECK(earlyEnergy > 0.1f);
  CHECK(lrDiffMax > 0.01f); // Decorrelated stereo taps
  CHECK(lateEnergy < earlyEnergy);
}

TEST_CASE(fx_dsp_budget_and_auto_shedding) {
  FX::initializeChain();

  // Assign heavy effects across all 5 slots (28 + 24 + 22 + 16 + 16 = 106 > 80)
  for (size_t s = 0U; s < FX::MaxChainCount; ++s) {
    FX::setSlotEffect(s, FX::EffectId::None);
  }
  CHECK(FX::setSlotEffect(0U, FX::EffectId::Reverb));     // 28
  CHECK(FX::setSlotEffect(1U, FX::EffectId::Delay));      // 24
  CHECK(FX::setSlotEffect(2U, FX::EffectId::CabinetSim)); // 22
  CHECK(FX::setSlotEffect(3U, FX::EffectId::Overdrive));  // 16
  CHECK(FX::setSlotEffect(4U, FX::EffectId::Chorus));     // 16

  // First 3 slots sum to 74 <= 80 -> all allowed
  CHECK(FX::setBypass(0U, false));
  CHECK(FX::setBypass(1U, false));
  CHECK(FX::setBypass(2U, false));
  CHECK(FX::activeBudgetUnits() == 74U);

  // 4th heavy slot (74 + 16 = 90 > 80) must be blocked by DSP budget guard
  CHECK(!FX::canEnableEffect(3U));
  CHECK(!FX::toggleBypass(3U));
  CHECK(FX::isBypassedEffect(3U));
  CHECK(FX::gDspStats.deniedEnableCount == 1U);
  CHECK(FX::consumeOverloadNotice());

  // Swapping slot 3 to lightweight Tremolo (6 -> 74 + 6 = 80) is allowed
  CHECK(FX::setSlotEffect(3U, FX::EffectId::Tremolo));
  CHECK(FX::canEnableEffect(3U));
  CHECK(FX::setBypass(3U, false));
  CHECK(FX::activeBudgetUnits() == 80U);
  CHECK(FX::activeEffectCount() == 4U);

  // Sustained measured overload (>82% for 50 blocks) auto-sheds the last active slot
  for (uint32_t b = 0U; b < FX::AutoShedHoldBlocks; ++b) {
    FX::recordAudioBlockCycles(480000U, 420000U, 550000U); // ~87%
  }
  CHECK(FX::gDspStats.autoShedCount == 1U);
  CHECK(FX::isBypassedEffect(3U));
  CHECK(FX::activeEffectCount() == 3U);
  CHECK(FX::consumeOverloadNotice());

  // High measured CPU load (>72%) blocks enabling even if static budget has room
  CHECK(FX::setBypass(2U, true)); // Static budget drops to 52
  CHECK(FX::gDspStats.audioLoadPct > FX::MaxMeasuredLoadForEnablePct);
  CHECK(!FX::canEnableEffect(2U));

  // Once measured load settles back down, enabling works again
  for (int b = 0; b < 200; ++b) {
    FX::recordAudioBlockCycles(60000U, 30000U, 550000U); // ~10%
  }
  CHECK(FX::gDspStats.audioLoadPct < 20U);
  CHECK(FX::canEnableEffect(2U));
  CHECK(FX::setBypass(2U, false));
}

TEST_CASE(fx_auto_sleep_and_tail_preserve) {
  FX::initializeChain();
  FX::setAutoSleepEnabled(true);

  // Activate HallReverb on slot 4 with short 0.5 s decay
  FX::hallReverb.setParam(0U, 0.5f); // DECAY 0.5 s
  FX::hallReverb.setParam(3U, 0.0f); // PREDLY 0 ms
  FX::hallReverb.setParam(4U, 60.0f);
  CHECK(FX::setBypass(4U, false));
  CHECK(!FX::isSleeping());

  std::array<float32_t, kBlockFrames> l{}, r{};

  // 1. Constant DC offset (+0.02f, simulating analog/ADC offset with no bass)
  //    must converge through the DC tracker and enter FX sleep without false wake.
  for (uint32_t ms = 0U; ms < FX::AutoSleepHoldBlocks + 400U; ++ms) {
    l.fill(0.02f);
    r.fill(0.02f);
    FX::processChain(l.data(), r.data(), kBlockFrames);
  }
  CHECK(FX::isSleeping());
  CHECK(FX::gDspStats.sleepTransitions >= 1U);

  // 2. First 1 ms block of a 41.2 Hz (E1) bass note wakes FX with zero latency
  uint32_t idx{0U};
  fillSine(l, r, 41.2f, 0.4f, idx);
  FX::processChain(l.data(), r.data(), kBlockFrames);
  CHECK(!FX::isSleeping());

  // Feed a few blocks to excite the reverb tail
  for (int ms = 0; ms < 20; ++ms) {
    fillSine(l, r, 110.0f, 0.5f, idx);
    FX::processChain(l.data(), r.data(), kBlockFrames);
  }

  // 3. During audible reverb tail (300 ms after input stops), FX stays awake
  float32_t tailPeak{0.0f};
  for (int ms = 0; ms < 300; ++ms) {
    l.fill(0.0f);
    r.fill(0.0f);
    FX::processChain(l.data(), r.data(), kBlockFrames);
    if (ms == 100) {
      tailPeak = blockPeak(l);
    }
  }
  CHECK(tailPeak > 0.01f);
  CHECK(!FX::isSleeping());

  // 4. After reverb tail dies out + 1.5 s hold, FX cleanly re-enters sleep
  for (uint32_t ms = 0U; ms < FX::AutoSleepHoldBlocks + 2500U; ++ms) {
    l.fill(0.0f);
    r.fill(0.0f);
    FX::processChain(l.data(), r.data(), kBlockFrames);
  }
  CHECK(FX::isSleeping());
}
