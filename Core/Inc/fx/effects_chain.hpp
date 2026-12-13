/**
 * @file effects_chain.hpp
 * @brief Dynamic 5-slot effect chain and 15-effect catalog with thread-safe API.
 */

#pragma once

#include "arm_math.h"
#include "fx/auto_wah.hpp"
#include "fx/bass_compressor.hpp"
#include "fx/bass_fuzz.hpp"
#include "fx/bass_overdrive.hpp"
#include "fx/bass_preamp.hpp"
#include "fx/cabinet_sim.hpp"
#include "fx/effector.hpp"
#include "fx/flanger.hpp"
#include "fx/graphic_eq.hpp"
#include "fx/hall_reverb.hpp"
#include "fx/noise_gate.hpp"
#include "fx/phaser.hpp"
#include "fx/stereo_chorus.hpp"
#include "fx/stereo_delay.hpp"
#include "fx/sub_octaver.hpp"
#include "fx/tremolo.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace FX {
// ========================================================================
// Effects Catalog & Chain Configuration
// ========================================================================
/** @brief Maximum number of effect slots in the active processing chain. */
constexpr size_t MaxChainCount{5U};

/** @brief Unique identifier for every effect in the built-in catalog. */
enum class EffectId : uint8_t {
  None = 0U,
  // Dynamics
  NoiseGate = 1U,
  Compressor = 2U,
  // Pitch / Filter
  SubOctaver = 3U,
  AutoWah = 4U,
  // Drive / Saturation
  Overdrive = 5U,
  Fuzz = 6U,
  // Preamp / EQ / Cabinet
  BassPreAmp = 7U,
  GraphicEq = 8U,
  CabinetSim = 9U,
  // Modulation
  Chorus = 10U,
  Flanger = 11U,
  Phaser = 12U,
  Tremolo = 13U,
  // Spatial / Time
  Delay = 14U,
  Reverb = 15U,
  Count = 16U
};

/** @brief Total entries in the catalog (including None = empty slot). */
constexpr size_t CatalogCount{static_cast<size_t>(EffectId::Count)};

// ========================================================================
// Effect Instances (Catalog)
// ========================================================================
extern NoiseGate noiseGate;
extern BassCompressor bassCompressor;
extern SubOctaver subOctaver;
extern AutoWah autoWah;
extern BassOverdrive bassOverdrive;
extern BassFuzz bassFuzz;
extern BassPreAmp sadowskyPreAmp;
extern GraphicEq graphicEq;
extern CabinetSim cabinetSim;
extern StereoChorus stereoChorus;
extern Flanger flanger;
extern Phaser phaser;
extern Tremolo tremolo;
extern StereoDelay stereoDelay;
extern HallReverb hallReverb;

// ========================================================================
// Chain State & Thread-Safe Control Interface
// ========================================================================
extern std::array<std::atomic<bool>, MaxChainCount> isBypassed;

/** @brief Reset all catalog effects and assign the default 5-slot chain (all bypassed). */
void initializeChain();

/** @brief Process the active 5-slot chain in-place (called from audio ISR). */
void processChain(float32_t *pLeft, float32_t *pRight, uint32_t numFrames);

void toggleBypass(size_t index);
void setBypass(size_t index, bool bypass);
bool isBypassedEffect(size_t index);

/** @brief Get the EffectId currently assigned to slot @p index. */
EffectId getSlotEffectId(size_t index);

/** @brief Assign @p id to slot @p index. Rejects duplicate non-None assignments. */
bool setSlotEffect(size_t index, EffectId id);

/** @brief Cycle slot @p index by @p delta (+1/-1), skipping already-assigned effects. */
EffectId cycleSlotEffect(size_t index, int delta);

/** @brief Return true if @p id (non-None) is assigned to any slot other than @p ignoreSlot. */
bool isEffectAssignedElsewhere(EffectId id, size_t ignoreSlot);

/** @brief Return Effector pointer for a catalog @p id, or nullptr for None/invalid. */
Effector *getCatalogEffect(EffectId id);

/** @brief Return effect pointer at slot @p index, or nullptr if empty. */
Effector *getEffect(size_t index);

/** @brief Return number of populated (non-null) slots in chain. */
size_t populatedSlotCount();

/** @brief Return number of currently active (non-null && not bypassed) slots. */
size_t activeEffectCount();
} // namespace FX
