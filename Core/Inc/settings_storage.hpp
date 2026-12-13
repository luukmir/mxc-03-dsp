/**
 * @file settings_storage.hpp
 * @brief Power-fail-safe log-structured settings persistence in STM32H723
 *        internal Flash Sector 7 (0x080E0000, 128 KB) with CRC32 verification
 *        and 3-second debounced auto-save.
 */

#pragma once

#include <cstdint>

namespace SettingsStorage {
/**
 * @brief Scan Flash Sector 7 and apply the newest valid settings record.
 *        Also performs boot-time sector compaction (before audio DMA starts)
 *        when used slots exceed the compaction threshold.
 * @return True if a valid saved record was found and applied.
 */
bool loadAndApply();

/**
 * @brief Mark runtime settings as modified to arm the 3-second auto-save timer.
 * @param nowMs Current system tick in milliseconds (HAL_GetTick).
 */
void markDirty(uint32_t nowMs);

/**
 * @brief Poll debounced auto-save from the main loop (no-op unless 3s elapsed).
 *        Skips programming if current values match the last persisted snapshot.
 * @param nowMs Current system tick in milliseconds (HAL_GetTick).
 */
void pollAutoSave(uint32_t nowMs);

/**
 * @brief Immediately snapshot current settings and append to Flash.
 * @return True if programming and read-back verification succeeded.
 */
bool saveCurrent();

/**
 * @brief Restore all runtime parameters to factory defaults and erase Sector 7.
 * @return True if Flash erase succeeded.
 */
bool factoryReset();

/** @brief Return true if a valid record exists in Flash. */
bool hasSavedSettings();

/** @brief Return true while an auto-save debounce timer is pending. */
bool isAutoSavePending();

/** @brief Return number of slots currently used in Sector 7 (0..682). */
uint32_t usedSlotCount();
} // namespace SettingsStorage
