/**
 * @file display_engine.hpp
 * @brief 320x172 color display engine (1.47" ST7789 IPS target) with diff-RLE
 *        UART simulator transport and clean backend separation for SPI DMA.
 */

#pragma once

#include "stm32h7xx_hal.h"
#include <array>
#include <cstdint>

namespace Display {
// ========================================================================
// Display Configuration (1.47" ST7789 IPS Landscape)
// ========================================================================
/** @brief Display width in pixels. */
constexpr int DisplayWidth{320};
/** @brief Display height in pixels. */
constexpr int DisplayHeight{172};
/** @brief Indexed-color VRAM size in bytes (1 byte/pixel -> RGB565 LUT). */
constexpr int VramSize{DisplayWidth * DisplayHeight};

/** @brief Curated dark-studio UI color palette (maps 1:1 to RGB565 / RGB888). */
enum class Color : uint8_t {
  Bg = 0U,          ///< #0A0D12 Deep matte black background
  Surface = 1U,     ///< #141923 Header & card surface
  SurfaceHi = 2U,   ///< #202938 Highlighted row / active card background
  Border = 3U,      ///< #3A4659 Subtle hairline borders
  Muted = 4U,       ///< #64748B Secondary text & inactive ticks
  DimSeg = 5U,      ///< #1C2330 Unlit meter block / subtle divider
  Text = 6U,        ///< #E2E8F0 Primary crisp light text
  White = 7U,       ///< #FFFFFF Pure white accent
  Accent = 8U,      ///< #38BDF8 Sky cyan (selection / active fader)
  AccentDim = 9U,   ///< #164E63 Dim cyan (inactive fader fill)
  Green = 10U,      ///< #22C55E Meter low-mid / IN TUNE / FX ON
  GreenBright = 11U,///< #4ADE80 Bright green peak / lock highlight
  Yellow = 12U,     ///< #FACC15 Meter upper-mid / slight detune
  Orange = 13U,     ///< #FB923C Tuner moderate detune
  Red = 14U,        ///< #EF4444 Meter clip / REC / MUTE
  BlueFx = 15U,     ///< #3B82F6 Preamp pedal accent
  PurpleFx = 16U,   ///< #A855F7 AutoWah pedal accent
  TealFx = 17U,     ///< #14B8A6 Future FX accent
  Count = 18U
};

/** @brief High-resolution proportional sans-serif font sizes. */
enum class Font : uint8_t {
  Small = 0U,  ///< 11 px proportional sans-serif
  Medium = 1U, ///< 15 px proportional sans-serif
  Large = 2U   ///< 33 px proportional sans-serif (tuner note letters/digits)
};

// ========================================================================
// Display State
// ========================================================================
/** @brief Indexed-color VRAM buffer (row-major: y * DisplayWidth + x). */
extern std::array<uint8_t, VramSize> vram;

// ========================================================================
// Graphics Primitives
// ========================================================================
/** @brief Fill entire VRAM with background color. */
void clear(Color bg = Color::Bg);

/** @brief Set a single pixel at (x, y). */
void drawPixel(int x, int y, Color color);

/** @brief Draw a horizontal line starting at (x, y) with width w. */
void drawHLine(int x, int y, int w, Color color);

/** @brief Draw a vertical line starting at (x, y) with height h. */
void drawVLine(int x, int y, int h, Color color);

/** @brief Draw a dotted horizontal line. */
void drawDottedHLine(int x, int y, int w, int step, Color color);

/** @brief Draw an unfilled rectangle outline. */
void drawRect(int x, int y, int w, int h, Color color);

/** @brief Draw a dotted rectangle outline. */
void drawDottedRect(int x, int y, int w, int h, Color color);

/** @brief Draw a filled rectangle. */
void fillRect(int x, int y, int w, int h, Color color);

/** @brief Draw a rectangle outline with chamfered corners (radius r). */
void drawRoundedRect(int x, int y, int w, int h, int r, Color color);

/** @brief Draw a filled rectangle with chamfered corners (radius r). */
void fillRoundedRect(int x, int y, int w, int h, int r, Color color);

/** @brief Draw a filled circle centered at (cx, cy) with radius r. */
void fillCircle(int cx, int cy, int r, Color color);

/** @brief Draw a filled downward triangle centered at centerX, top at topY. */
void fillDownTriangle(int centerX, int topY, int halfWidth, Color color);

/** @brief Draw a filled upward triangle centered at centerX, bottom at bottomY. */
void fillUpTriangle(int centerX, int bottomY, int halfWidth, Color color);

/** @brief Draw a filled left-pointing triangle (<) with tip at (tipX, centerY). */
void fillLeftTriangle(int tipX, int centerY, int width, Color color);

/** @brief Draw a single 5x7 ASCII character with integer scaling. */
void drawChar(int x, int y, char c, Color color, int scale = 1);

/** @brief Measure pixel width of a null-terminated string at given scale. */
int measureStringWidth(const char *str, int scale = 1);

/** @brief Draw a null-terminated ASCII string. */
void drawString(int x, int y, const char *str, Color color, int scale = 1);

/** @brief Draw a right-aligned string ending at rightX (inclusive). */
void drawStringRight(int rightX, int y, const char *str, Color color,
                     int scale = 1);

/** @brief Draw a horizontally centered string around centerX. */
void drawStringCentered(int centerX, int y, const char *str, Color color,
                        int scale = 1);

/** @brief Return line height in pixels for a proportional high-res font. */
int fontLineHeight(Font font);

/** @brief Measure pixel width of a string rendered with a proportional font. */
int measureTextWidth(const char *str, Font font);

/** @brief Draw a string using a high-resolution proportional font. */
void drawText(int x, int y, const char *str, Color color, Font font);

/** @brief Draw a right-aligned string using a high-resolution proportional font. */
void drawTextRight(int rightX, int y, const char *str, Color color, Font font);

/** @brief Draw a horizontally centered string using a high-resolution font. */
void drawTextCentered(int centerX, int y, const char *str, Color color,
                      Font font);

// ========================================================================
// Transport Backend (Diff-RLE UART Simulator / Future ST7789 SPI DMA)
// ========================================================================
/** @brief Mark all rows dirty so the next update transmits a full keyframe. */
void invalidateAll();

/** @brief Queue a non-blocking differential transfer of changed rows. */
void updateDisplay();

/** @brief Continue transmitting remaining dirty rows when transport is idle. */
void processPendingTx();

/** @brief Return true if a display transfer is currently in flight. */
bool isBusy();

/** @brief Notify display engine that a UART TX interrupt transfer finished. */
void onUartTxComplete(UART_HandleTypeDef *huart);

/** @brief Recover display TX state if a UART error occurs. */
void onUartError(UART_HandleTypeDef *huart);
} // namespace Display
