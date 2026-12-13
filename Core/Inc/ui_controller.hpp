/**
 * @file ui_controller.hpp
 * @brief 1-encoder 1-button 4-tab OLED UI state machine (MIX / FX / TUNE / SYS).
 */

#pragma once

#include <cstdint>

namespace UI {
/** @brief Normalized input events from encoder/button or UART simulator. */
enum class Event : uint8_t {
  RotateCw = 0U,
  RotateCcw = 1U,
  Click = 2U,
  LongPress = 3U
};

/** @brief Top-level UI tabs displayed in the header bar. */
enum class Tab : uint8_t {
  Mix = 0U,
  Fx = 1U,
  Tune = 2U,
  Sys = 3U,
  Count = 4U
};

/** @brief Render request flag toggled by UI events or periodic tick. */
extern volatile bool isRenderNeeded;

/** @brief Initialize UI state machine to Home (MIX tab, MasterQuick mode). */
void initialize();

/**
 * @brief Handle one normalized 1-encoder 1-button input event.
 * @param event Event kind (rotate / click / long press).
 * @param accelStep Velocity-based step multiplier (>= 1) applied only to
 *                  continuous parameter edits (ignored for discrete menus).
 */
void handleEvent(Event event, int8_t accelStep = 1);

/**
 * @brief Periodic main-loop tick for live meter/tuner updates & ~30 fps pacing.
 * @param nowMs Current system tick in milliseconds (HAL_GetTick).
 */
void tick(uint32_t nowMs);

/** @brief Render the active screen into Display VRAM and queue transfer. */
void render();

/** @brief Request an immediate UI redraw on the next loop pass. */
inline void requestRender() { isRenderNeeded = true; }
} // namespace UI
