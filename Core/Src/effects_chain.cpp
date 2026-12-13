/**
 * @file effects_chain.cpp
 * @brief Thread-safe effects chain implementation.
 */

#include "effects_chain.hpp"
#include "audio_system.hpp"

namespace FX {
// ========================================================================
// Effect Instances (Definitions)
// ========================================================================
std::array<Effector *, MaxChainCount> effectChain{};
std::array<std::atomic<bool>, MaxChainCount> isBypassed{};

BassPreAmp sadowskyPreAmp{static_cast<float>(AudioConfig::SampleRate)};
AutoWah autoWah{static_cast<float>(AudioConfig::SampleRate)};

// ========================================================================
// Chain Management Implementation
// ========================================================================
void initializeChain() {
  for (auto &b : isBypassed) {
    b.store(true, std::memory_order_relaxed);
  }

  effectChain[0] = &sadowskyPreAmp;
  isBypassed[0].store(true, std::memory_order_relaxed); // Bypassed by default

  effectChain[1] = &autoWah;
  isBypassed[1].store(true, std::memory_order_relaxed); // Bypassed by default

  for (size_t i = 2U; i < MaxChainCount; ++i) {
    effectChain[i] = nullptr;
    isBypassed[i].store(true, std::memory_order_relaxed);
  }
}

void processChain(float32_t *pLeft, float32_t *pRight, uint32_t numFrames) {
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    if (effectChain[i] != nullptr &&
        !isBypassed[i].load(std::memory_order_relaxed)) {
      effectChain[i]->process(pLeft, pRight, numFrames);
    }
  }
}

void toggleBypass(size_t index) {
  if (index < MaxChainCount && effectChain[index] != nullptr) {
    const bool prev{isBypassed[index].load(std::memory_order_relaxed)};
    isBypassed[index].store(!prev, std::memory_order_relaxed);
  }
}

void setBypass(size_t index, bool bypass) {
  if (index < MaxChainCount && effectChain[index] != nullptr) {
    isBypassed[index].store(bypass, std::memory_order_relaxed);
  }
}

bool isBypassedEffect(size_t index) {
  if (index < MaxChainCount) {
    return isBypassed[index].load(std::memory_order_relaxed);
  }
  return true;
}

Effector *getEffect(size_t index) {
  if (index < MaxChainCount) {
    return effectChain[index];
  }
  return nullptr;
}

size_t populatedSlotCount() {
  size_t count{0U};
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    if (effectChain[i] != nullptr) {
      ++count;
    }
  }
  return count;
}

size_t activeEffectCount() {
  size_t count{0U};
  for (size_t i = 0U; i < MaxChainCount; ++i) {
    if (effectChain[i] != nullptr &&
        !isBypassed[i].load(std::memory_order_relaxed)) {
      ++count;
    }
  }
  return count;
}
} // namespace FX
