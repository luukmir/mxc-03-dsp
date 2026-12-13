/**
 * @file effects_chain.cpp
 * @brief Thread-safe dynamic 5-slot effects chain & 15-effect catalog.
 */

#include "fx/effects_chain.hpp"
#include "audio/audio_system.hpp"

namespace FX {
namespace {
constexpr float32_t kFs{static_cast<float32_t>(AudioConfig::SampleRate)};

std::array<std::atomic<uint8_t>, MaxChainCount> slotEffectIds{};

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
} // namespace

// ========================================================================
// Effect Catalog Instances
// ========================================================================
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
// Chain Management Implementation
// ========================================================================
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

void toggleBypass(size_t index) {
  if (index < MaxChainCount && getEffect(index) != nullptr) {
    const bool prev{isBypassed[index].load(std::memory_order_relaxed)};
    const bool next{!prev};
    if (!next) {
      Effector *fx{getEffect(index)};
      if (fx != nullptr) {
        fx->resetState();
      }
    }
    isBypassed[index].store(next, std::memory_order_release);
  }
}

void setBypass(size_t index, bool bypass) {
  if (index < MaxChainCount) {
    if (getEffect(index) == nullptr) {
      isBypassed[index].store(true, std::memory_order_release);
      return;
    }
    const bool prev{isBypassed[index].load(std::memory_order_relaxed)};
    if (prev && !bypass) {
      Effector *fx{getEffect(index)};
      if (fx != nullptr) {
        fx->resetState();
      }
    }
    isBypassed[index].store(bypass, std::memory_order_release);
  }
}

bool isBypassedEffect(size_t index) {
  if (index < MaxChainCount) {
    return isBypassed[index].load(std::memory_order_relaxed);
  }
  return true;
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
    // Preserve previous bypass state when replacing an existing effect;
    // newly populated empty slots start bypassed until enabled by user.
    const bool nextBypass{(current == EffectId::None) ? true : prevBypass};
    isBypassed[index].store(nextBypass, std::memory_order_release);
  }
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
