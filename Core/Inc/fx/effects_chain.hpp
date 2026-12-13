/**
 * @file effects_chain.hpp
 * @brief Dynamic 5-slot effect chain, 15-effect catalog, and real-time DSP
 *        resource management (budget guard + DWT overload auto-shedding).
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

/** @brief Maximum combined DSP budget units allowed across active effects (out of 100). */
constexpr uint8_t MaxDspBudgetUnits{80U};

/** @brief Measured audio ISR load ceiling above which enabling more FX is blocked. */
constexpr uint8_t MaxMeasuredLoadForEnablePct{72U};

/** @brief Sustained measured audio ISR load threshold that triggers auto-shedding. */
constexpr uint8_t AutoShedLoadThresholdPct{82U};

/** @brief Consecutive 1 ms overload blocks required before auto-shedding triggers. */
constexpr uint32_t AutoShedHoldBlocks{50U};

/** @brief Consecutive silent 1 ms blocks (both input and wet tail) before FX sleep. */
constexpr uint32_t AutoSleepHoldBlocks{1500U};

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

/** @brief Live DSP resource telemetry (watchable in STM32CubeIDE Live Expressions). */
struct DspStats {
  volatile uint32_t audioBlockCycles{0U}; ///< Last 1 ms AudioPipeline block cycles
  volatile uint32_t fxChainCycles{0U};    ///< Last 1 ms FX::processChain cycles
  volatile uint32_t budgetCycles{550000U};///< 1 ms CPU cycle budget
  volatile uint8_t audioLoadPct{0U};      ///< Smoothed measured audio CPU load (%)
  volatile uint8_t peakLoadPct{0U};       ///< Decaying peak audio CPU load (%)
  volatile uint8_t budgetUsedUnits{0U};   ///< Active effects static budget sum (0..100)
  volatile uint8_t fxSleeping{0U};        ///< 1 when FX chain is auto-sleeping on silence
  volatile uint32_t sleepTransitions{0U}; ///< Number of times FX entered auto-sleep
  volatile uint32_t autoShedCount{0U};    ///< Count of overload auto-bypasses
  volatile uint32_t deniedEnableCount{0U};///< Count of ON attempts blocked by DSP limit
};

/** @brief Global DSP telemetry instance. */
extern DspStats gDspStats;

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

/**
 * @brief Toggle bypass state of slot @p index.
 * @return True if the requested state change was applied; false if activating
 *         was denied by the DSP resource budget guard.
 */
bool toggleBypass(size_t index);

/**
 * @brief Set bypass state of slot @p index.
 * @return True if applied; false if activating (@p bypass == false) was
 *         denied by the DSP resource budget guard.
 */
bool setBypass(size_t index, bool bypass);

bool isBypassedEffect(size_t index);

/** @brief Return true if slot @p index can safely be enabled within the DSP budget. */
bool canEnableEffect(size_t index);

/** @brief Sum of dspCostUnits() across all currently active (non-bypassed) slots. */
uint8_t activeBudgetUnits();

/** @brief Record 1 ms audio ISR cycle counts & trigger overload auto-shedding if needed. */
void recordAudioBlockCycles(uint32_t audioCycles, uint32_t fxCycles,
                            uint32_t budgetCycles);

/** @brief Consume one-shot DSP limit/auto-shed notice flag for UI toast display. */
bool consumeOverloadNotice();

/** @brief Reset DSP load telemetry counters (for init / unit tests). */
void resetDspStats();

/** @brief Enable or disable automatic FX sleep when instrument input & tails are silent. */
void setAutoSleepEnabled(bool enabled);

/** @brief Return true if automatic FX sleep on silence is enabled. */
bool isAutoSleepEnabled();

/** @brief Return true if active FX processing is currently suspended due to silence. */
bool isSleeping();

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
