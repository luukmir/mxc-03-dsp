/**
 * @file effects_chain.cpp
 * @brief Thread-safe dynamic 5-slot effects chain, 15-effect catalog, and
 *        automatic DSP resource management (budget guard + overload auto-shedding).
 */

#include "fx/effects_chain.hpp"
#include "audio/audio_system.hpp"

namespace FX {
namespace {
constexpr float32_t kFs{static_cast<float32_t>(AudioConfig::SampleRate)};

std::array<std::atomic<uint8_t>, MaxChainCount> slotEffectIds{};
std::atomic<bool> overloadNoticePending{false};

uint32_t emaLoadQ8{0U};
uint32_t peakHoldCounter{0U};
uint32_t consecutiveOverloadBlocks{0U};

constexpr std::array<EffectId, MaxChainCount> kDefaultSlots{{
    EffectId::Compressor,
    EffectId::Overdrive,
    EffectId::BassPreAmp,
    EffectId::Chorus,
    EffectId::Reverb,
}};

bool isValidId(uint8_t rawId) {
  return rawId < static_cast<uint8_t>(EffectId::Count);
}

void refreshBudgetTelemetry() {
  uint32_t sum{0U};
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    if (!isBypassed[i].load(std::memory_order_relaxed)) {
      Effector *fx{getEffect(i)};
      if (fx != nullptr) {
        sum += fx->dspCostUnits();
      }
    }
  }
  gDspStats.budgetUsedUnits = static_cast<uint8_t>((sum > 100U) ? 100U : sum);
}

bool shedLastActiveEffect() {
  // Shed from the tail of the chain first (spatial/reverb/delay usually sit last).
  for (size_t rev = MaxChainCount; rev > 0U; --rev) {
    const size_t idx{rev - 1U};
    if (!isBypassed[idx].load(std::memory_order_relaxed) &&
        getEffect(idx) != nullptr) {
      isBypassed[idx].store(true, std::memory_order_release);
      refreshBudgetTelemetry();
      ++gDspStats.autoShedCount;
      overloadNoticePending.store(true, std::memory_order_release);
      return true;
    }
  }
  return false;
}
} // namespace

// ========================================================================
// Effect Catalog Instances & Telemetry
// ========================================================================
DspStats gDspStats{};

NoiseGate noiseGate{kFs};
BassCompressor bassCompressor{kFs};
SubOctaver subOctaver{kFs};
AutoWah autoWah{kFs};
BassOverdrive bassOverdrive{kFs};
BassFuzz bassFuzz{kFs};
BassPreAmp sadowskyPreAmp{kFs};
GraphicEq graphicEq{kFs};
CabinetSim cabinetSim{kFs};
StereoChorus stereoChorus{kFs};
Flanger flanger{kFs};
Phaser phaser{kFs};
Tremolo tremolo{kFs};
StereoDelay stereoDelay{kFs};
HallReverb hallReverb{kFs};

std::array<std::atomic<bool>, MaxChainCount> isBypassed{};

// ========================================================================
// Catalog Lookup
// ========================================================================
Effector *getCatalogEffect(EffectId id) {
  switch (id) {
  case EffectId::NoiseGate:
    return &noiseGate;
  case EffectId::Compressor:
    return &bassCompressor;
  case EffectId::SubOctaver:
    return &subOctaver;
  case EffectId::AutoWah:
    return &autoWah;
  case EffectId::Overdrive:
    return &bassOverdrive;
  case EffectId::Fuzz:
    return &bassFuzz;
  case EffectId::BassPreAmp:
    return &sadowskyPreAmp;
  case EffectId::GraphicEq:
    return &graphicEq;
  case EffectId::CabinetSim:
    return &cabinetSim;
  case EffectId::Chorus:
    return &stereoChorus;
  case EffectId::Flanger:
    return &flanger;
  case EffectId::Phaser:
    return &phaser;
  case EffectId::Tremolo:
    return &tremolo;
  case EffectId::Delay:
    return &stereoDelay;
  case EffectId::Reverb:
    return &hallReverb;
  case EffectId::None:
  case EffectId::Count:
  default:
    return nullptr;
  }
}

// ========================================================================
// Chain Management & Resource Guard Implementation
// ========================================================================
void resetDspStats() {
  gDspStats.audioBlockCycles = 0U;
  gDspStats.fxChainCycles = 0U;
  gDspStats.budgetCycles = 550000U;
  gDspStats.audioLoadPct = 0U;
  gDspStats.peakLoadPct = 0U;
  gDspStats.autoShedCount = 0U;
  gDspStats.deniedEnableCount = 0U;
  emaLoadQ8 = 0U;
  peakHoldCounter = 0U;
  consecutiveOverloadBlocks = 0U;
  overloadNoticePending.store(false, std::memory_order_relaxed);
  refreshBudgetTelemetry();
}

void initializeChain() {
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    isBypassed[i].store(true, std::memory_order_release);
    slotEffectIds[i].store(static_cast<uint8_t>(EffectId::None),
                           std::memory_order_release);
  }

  for (size_t rawId = 1U; rawId < CatalogCount; ++rawId) {
    Effector *fx{getCatalogEffect(static_cast<EffectId>(rawId))};
    if (fx != nullptr) {
      fx->resetDefaults();
      fx->resetState();
    }
  }

  for (size_t i = 0U; i < MaxChainCount; ++i) {
    slotEffectIds[i].store(static_cast<uint8_t>(kDefaultSlots[i]),
                           std::memory_order_release);
    isBypassed[i].store(true, std::memory_order_release); // Bypassed by default
  }

  resetDspStats();
}

FX_HOT_FUNC void processChain(float32_t *pLeft, float32_t *pRight,
                              uint32_t numFrames) {
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    if (isBypassed[i].load(std::memory_order_acquire)) {
      continue;
    }
    const uint8_t rawId{slotEffectIds[i].load(std::memory_order_acquire)};
    if (!isValidId(rawId)) {
      continue;
    }
    Effector *fx{getCatalogEffect(static_cast<EffectId>(rawId))};
    if (fx != nullptr) {
      fx->process(pLeft, pRight, numFrames);
    }
  }
}

uint8_t activeBudgetUnits() {
  uint32_t sum{0U};
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    if (!isBypassed[i].load(std::memory_order_relaxed)) {
      Effector *fx{getEffect(i)};
      if (fx != nullptr) {
        sum += fx->dspCostUnits();
      }
    }
  }
  return static_cast<uint8_t>((sum > 100U) ? 100U : sum);
}

bool canEnableEffect(size_t index) {
  if (index >= MaxChainCount) {
    return false;
  }
  Effector *fx{getEffect(index)};
  if (fx == nullptr) {
    return false;
  }
  if (!isBypassed[index].load(std::memory_order_relaxed)) {
    return true; // Already active
  }
  const uint32_t projectedBudget{
      static_cast<uint32_t>(activeBudgetUnits()) + fx->dspCostUnits()};
  if (projectedBudget > MaxDspBudgetUnits) {
    return false;
  }
  if (gDspStats.audioLoadPct > MaxMeasuredLoadForEnablePct) {
    return false;
  }
  return true;
}

bool toggleBypass(size_t index) {
  if (index >= MaxChainCount || getEffect(index) == nullptr) {
    return false;
  }
  const bool prev{isBypassed[index].load(std::memory_order_relaxed)};
  return setBypass(index, !prev);
}

bool setBypass(size_t index, bool bypass) {
  if (index >= MaxChainCount) {
    return false;
  }
  Effector *fx{getEffect(index)};
  if (fx == nullptr) {
    isBypassed[index].store(true, std::memory_order_release);
    refreshBudgetTelemetry();
    return bypass;
  }

  const bool prev{isBypassed[index].load(std::memory_order_relaxed)};
  if (!bypass && prev) {
    if (!canEnableEffect(index)) {
      ++gDspStats.deniedEnableCount;
      overloadNoticePending.store(true, std::memory_order_release);
      return false;
    }
    fx->resetState();
  }

  isBypassed[index].store(bypass, std::memory_order_release);
  refreshBudgetTelemetry();
  return true;
}

bool isBypassedEffect(size_t index) {
  if (index < MaxChainCount) {
    return isBypassed[index].load(std::memory_order_relaxed);
  }
  return true;
}

FX_HOT_FUNC void recordAudioBlockCycles(uint32_t audioCycles, uint32_t fxCycles,
                                        uint32_t budgetCycles) {
  if (budgetCycles == 0U) {
    return;
  }

  gDspStats.audioBlockCycles = audioCycles;
  gDspStats.fxChainCycles = fxCycles;
  gDspStats.budgetCycles = budgetCycles;

  uint32_t instPct{
      static_cast<uint32_t>((static_cast<uint64_t>(audioCycles) * 100ULL) /
                            static_cast<uint64_t>(budgetCycles))};
  if (instPct > 100U) {
    instPct = 100U;
  }

  // Smooth over ~32 ms (alpha = 1/32) in Q8 fixed point for jitter-free display.
  const uint32_t instQ8{instPct << 8U};
  if (emaLoadQ8 == 0U) {
    emaLoadQ8 = instQ8;
  } else {
    emaLoadQ8 = emaLoadQ8 - (emaLoadQ8 >> 5U) + (instQ8 >> 5U);
  }
  const uint8_t smoothedPct{static_cast<uint8_t>((emaLoadQ8 + 128U) >> 8U)};
  gDspStats.audioLoadPct = smoothedPct;

  if (instPct >= gDspStats.peakLoadPct) {
    gDspStats.peakLoadPct = static_cast<uint8_t>(instPct);
    peakHoldCounter = 600U; // Hold peak for 600 ms
  } else if (peakHoldCounter > 0U) {
    --peakHoldCounter;
  } else if (gDspStats.peakLoadPct > smoothedPct) {
    gDspStats.peakLoadPct = static_cast<uint8_t>(gDspStats.peakLoadPct - 1U);
    peakHoldCounter = 30U;
  }

  // Failsafe auto-shedding: if real-time audio ISR load stays above 82% for
  // 50 ms straight, automatically bypass the last active effect before audio
  // breaks up or starves the main loop / UI.
  if (instPct >= AutoShedLoadThresholdPct) {
    ++consecutiveOverloadBlocks;
    if (consecutiveOverloadBlocks >= AutoShedHoldBlocks) {
      consecutiveOverloadBlocks = 0U;
      shedLastActiveEffect();
    }
  } else {
    consecutiveOverloadBlocks = 0U;
  }
}

bool consumeOverloadNotice() {
  return overloadNoticePending.exchange(false, std::memory_order_acquire);
}

EffectId getSlotEffectId(size_t index) {
  if (index < MaxChainCount) {
    const uint8_t raw{slotEffectIds[index].load(std::memory_order_acquire)};
    if (isValidId(raw)) {
      return static_cast<EffectId>(raw);
    }
  }
  return EffectId::None;
}

bool isEffectAssignedElsewhere(EffectId id, size_t ignoreSlot) {
  if (id == EffectId::None || id == EffectId::Count) {
    return false;
  }
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    if (i == ignoreSlot) {
      continue;
    }
    if (getSlotEffectId(i) == id) {
      return true;
    }
  }
  return false;
}

bool setSlotEffect(size_t index, EffectId id) {
  if (index >= MaxChainCount || !isValidId(static_cast<uint8_t>(id))) {
    return false;
  }
  const EffectId current{getSlotEffectId(index)};
  if (current == id) {
    return true;
  }
  if (id != EffectId::None && isEffectAssignedElsewhere(id, index)) {
    return false;
  }

  const bool prevBypass{isBypassed[index].load(std::memory_order_relaxed)};

  // Temporarily bypass & detach before resetting state to stay ISR-safe.
  isBypassed[index].store(true, std::memory_order_release);
  slotEffectIds[index].store(static_cast<uint8_t>(EffectId::None),
                             std::memory_order_release);

  Effector *nextFx{getCatalogEffect(id)};
  if (nextFx != nullptr) {
    nextFx->resetState();
    slotEffectIds[index].store(static_cast<uint8_t>(id),
                               std::memory_order_release);
    // Preserve active state when replacing an existing active slot only if
    // the new effect fits within the DSP budget; otherwise keep safely bypassed.
    bool nextBypass{(current == EffectId::None) ? true : prevBypass};
    if (!nextBypass && !canEnableEffect(index)) {
      nextBypass = true;
      ++gDspStats.deniedEnableCount;
      overloadNoticePending.store(true, std::memory_order_release);
    }
    isBypassed[index].store(nextBypass, std::memory_order_release);
  }
  refreshBudgetTelemetry();
  return true;
}

EffectId cycleSlotEffect(size_t index, int delta) {
  if (index >= MaxChainCount) {
    return EffectId::None;
  }
  const int step{(delta >= 0) ? +1 : -1};
  const int total{static_cast<int>(CatalogCount)};
  int cur{static_cast<int>(getSlotEffectId(index))};

  for (int tries = 0; tries < total; ++tries) {
    cur = (cur + step) % total;
    if (cur < 0) {
      cur += total;
    }
    const EffectId candidate{static_cast<EffectId>(cur)};
    if (candidate == EffectId::None ||
        !isEffectAssignedElsewhere(candidate, index)) {
      setSlotEffect(index, candidate);
      return candidate;
    }
  }
  return getSlotEffectId(index);
}

Effector *getEffect(size_t index) {
  if (index < MaxChainCount) {
    return getCatalogEffect(getSlotEffectId(index));
  }
  return nullptr;
}

size_t populatedSlotCount() {
  size_t count{0U};
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    if (getEffect(i) != nullptr) {
      ++count;
    }
  }
  return count;
}

size_t activeEffectCount() {
  size_t count{0U};
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    if (getEffect(i) != nullptr &&
        !isBypassed[i].load(std::memory_order_relaxed)) {
      ++count;
    }
  }
  return count;
}
} // namespace FX
