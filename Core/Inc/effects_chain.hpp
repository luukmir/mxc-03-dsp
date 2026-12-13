/**
 * @file effects_chain.hpp
 * @brief Effect chain configuration and public thread-safe control API.
 */

#pragma once

#include "arm_math.h"
#include "auto_wah.hpp"
#include "bass_preamp.hpp"
#include "effector.hpp"
#include <array>
#include <atomic>
#include <cstddef>

namespace FX {
// ========================================================================
// Effects Chain Configuration
// ========================================================================
/** @brief Maximum number of effect slots in chain. */
constexpr size_t MaxChainCount{5U};

// ========================================================================
// Effect Instances and State
// ========================================================================
/** @brief Ordered pointers to active effects. */
extern std::array<Effector *, MaxChainCount> effectChain;
/** @brief Thread-safe bypass state for each effect slot. */
extern std::array<std::atomic<bool>, MaxChainCount> isBypassed;

/** @brief Bass preamp effect instance. */
extern BassPreAmp sadowskyPreAmp;
/** @brief Auto-wah effect instance. */
extern AutoWah autoWah;

// ========================================================================
// Chain Management Interface
// ========================================================================
void initializeChain();
void processChain(float32_t *pLeft, float32_t *pRight, uint32_t numFrames);

void toggleBypass(size_t index);
void setBypass(size_t index, bool bypass);
bool isBypassedEffect(size_t index);

/** @brief Return effect pointer at slot @p index, or nullptr if empty. */
Effector *getEffect(size_t index);

/** @brief Return number of populated (non-null) slots in chain. */
size_t populatedSlotCount();

/** @brief Return number of currently active (non-null && not bypassed) slots. */
size_t activeEffectCount();
} // namespace FX
