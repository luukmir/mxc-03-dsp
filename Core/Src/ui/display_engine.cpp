/**
 * @file display_engine.cpp
 * @brief 320x172 indexed-color display engine with horizontal dirty-span RLE
 *        UART transport (frame-atomic, tear-free).
 *
 * Wire packet format v2 (921600 bps):
 *   [0xFF][0xAC][payloadLenLo][payloadLenHi][flags]
 *   [span records: (rowY:1B)(xStartLo:1B)(xStartHi:1B)(rleLenLo:1B)(rleLenHi:1B)(len:1B, color:1B)*]
 *   [xorChecksum:1B]
 *
 * flags bit0: 1 = final chunk of current frame (simulator flips on bit0 == 1).
 */

#include "ui/display_engine.hpp"
#include "ui/font5x7_ascii.hpp"
#include "ui/font_modern.hpp"
#include "stm32h7xx_nucleo.h"
#include <algorithm>
#include <cstring>

// External UART handle from BSP
extern UART_HandleTypeDef hcom_uart[];

namespace Display {
// ========================================================================
// Display State (Definition)
// ========================================================================
std::array<uint8_t, VramSize> vram{};

namespace {
constexpr uint8_t SyncHeader0{0xFFU};
constexpr uint8_t SyncHeader1{0xADU}; // v3: dirty-span hybrid 1B/2B RLE
constexpr size_t HeaderSize{5U};      // sync(2) + len(2) + flags(1)
constexpr size_t SpanHeaderSize{5U};  // rowY(1) + xStart(2) + rleLen(2)
constexpr size_t TrailerSize{1U};     // xor checksum(1)
constexpr size_t TxBufferSize{16384U};

struct DirtySpan {
  uint16_t xStart{0U};
  uint16_t xEnd{0U}; // exclusive; xStart >= xEnd means clean
};

// Shadow buffer holding the last pixels transmitted to the simulator.
std::array<uint8_t, VramSize> sentVram{};
std::array<DirtySpan, DisplayHeight> rowSpans{};
std::array<uint8_t, TxBufferSize> txPacketBuffer{};

volatile bool txInProgress{false};
volatile bool pendingRefresh{false};
volatile bool fullInvalidateRequested{true};

size_t encodeSpanRle(const uint8_t *row, uint16_t xStart, uint16_t xEnd,
                     uint8_t *dst) {
  // Hybrid 1B/2B RLE (supports up to 32 palette colors):
  //   runLen 1..4:   1 byte  = ((runLen - 1) << 5) | (color & 0x1F)  [bit7 = 0]
  //   runLen 5..255: 2 bytes = [0x80 | (color & 0x1F)], [runLen]     [bit7 = 1]
  size_t outPos{0U};
  uint16_t x{xStart};
  while (x < xEnd) {
    const uint8_t color{static_cast<uint8_t>(row[x] & 0x1FU)};
    uint16_t runLen{1U};
    while ((x + runLen) < xEnd && runLen < 255U && row[x + runLen] == color) {
      ++runLen;
    }
    if (runLen <= 4U) {
      dst[outPos++] =
          static_cast<uint8_t>(((runLen - 1U) << 5U) | color);
    } else {
      dst[outPos++] = static_cast<uint8_t>(0x80U | color);
      dst[outPos++] = static_cast<uint8_t>(runLen);
    }
    x = static_cast<uint16_t>(x + runLen);
  }
  return outPos;
}

void computeDirtySpans() {
  if (fullInvalidateRequested) {
    fullInvalidateRequested = false;
    for (int y = 0; y < DisplayHeight; ++y) {
      rowSpans[static_cast<size_t>(y)] =
          DirtySpan{0U, static_cast<uint16_t>(DisplayWidth)};
    }
    return;
  }

  for (int y = 0; y < DisplayHeight; ++y) {
    auto &span{rowSpans[static_cast<size_t>(y)]};
    if (span.xStart < span.xEnd) {
      // Preserve any unsent dirty span from an earlier chunked frame.
      continue;
    }

    const size_t offset{static_cast<size_t>(y * DisplayWidth)};
    const uint8_t *cur{&vram[offset]};
    const uint8_t *prev{&sentVram[offset]};

    if (std::memcmp(cur, prev, static_cast<size_t>(DisplayWidth)) == 0) {
      continue;
    }

    int left{0};
    while (left < DisplayWidth && cur[left] == prev[left]) {
      ++left;
    }
    int right{DisplayWidth - 1};
    while (right > left && cur[right] == prev[right]) {
      --right;
    }
    span.xStart = static_cast<uint16_t>(left);
    span.xEnd = static_cast<uint16_t>(right + 1);
  }
}

void startNonBlockingTransfer() {
  UART_HandleTypeDef &uart = hcom_uart[COM1];
  if (uart.Instance == nullptr) {
    pendingRefresh = true;
    return;
  }

  if (txInProgress) {
    pendingRefresh = true;
    return;
  }

  computeDirtySpans();

  size_t payloadPos{HeaderSize};
  bool anyRowPacked{false};
  bool moreRowsRemain{false};
  std::array<uint8_t, DisplayWidth * 2U> rowTmp{};

  for (int y = 0; y < DisplayHeight; ++y) {
    auto &span{rowSpans[static_cast<size_t>(y)]};
    if (span.xStart >= span.xEnd) {
      continue;
    }

    const size_t offset{static_cast<size_t>(y * DisplayWidth)};
    const size_t rleLen{
        encodeSpanRle(&vram[offset], span.xStart, span.xEnd, rowTmp.data())};
    const size_t recordLen{SpanHeaderSize + rleLen};

    if ((payloadPos + recordLen + TrailerSize) > TxBufferSize) {
      moreRowsRemain = true;
      break;
    }

    txPacketBuffer[payloadPos++] = static_cast<uint8_t>(y);
    txPacketBuffer[payloadPos++] = static_cast<uint8_t>(span.xStart & 0xFFU);
    txPacketBuffer[payloadPos++] =
        static_cast<uint8_t>((span.xStart >> 8U) & 0xFFU);
    txPacketBuffer[payloadPos++] = static_cast<uint8_t>(rleLen & 0xFFU);
    txPacketBuffer[payloadPos++] =
        static_cast<uint8_t>((rleLen >> 8U) & 0xFFU);
    std::memcpy(&txPacketBuffer[payloadPos], rowTmp.data(), rleLen);
    payloadPos += rleLen;

    std::memcpy(&sentVram[offset + span.xStart], &vram[offset + span.xStart],
                static_cast<size_t>(span.xEnd - span.xStart));
    span = DirtySpan{0U, 0U};
    anyRowPacked = true;
  }

  if (!anyRowPacked) {
    pendingRefresh = false;
    return;
  }

  const uint16_t payloadLen{static_cast<uint16_t>(payloadPos - HeaderSize)};
  txPacketBuffer[0] = SyncHeader0;
  txPacketBuffer[1] = SyncHeader1;
  txPacketBuffer[2] = static_cast<uint8_t>(payloadLen & 0xFFU);
  txPacketBuffer[3] = static_cast<uint8_t>((payloadLen >> 8U) & 0xFFU);
  txPacketBuffer[4] = moreRowsRemain ? 0x00U : 0x01U; // bit0: frame complete

  uint8_t checksum{txPacketBuffer[4]};
  for (size_t i = HeaderSize; i < payloadPos; ++i) {
    checksum ^= txPacketBuffer[i];
  }
  txPacketBuffer[payloadPos++] = checksum;

  pendingRefresh = moreRowsRemain;
  txInProgress = true;

  if (HAL_UART_Transmit_IT(&uart, txPacketBuffer.data(),
                           static_cast<uint16_t>(payloadPos)) != HAL_OK) {
    txInProgress = false;
    pendingRefresh = true;
    fullInvalidateRequested = true;
  }
}

const ModernFont::FontFace &getFontFace(Font font) {
  switch (font) {
  case Font::Small:
    return ModernFont::SmallFace;
  case Font::Medium:
    return ModernFont::MediumFace;
  case Font::Large:
    return ModernFont::LargeFace;
  }
  return ModernFont::SmallFace;
}

const ModernFont::Glyph *findGlyph(const ModernFont::FontFace &face, char c) {
  const uint8_t target{static_cast<uint8_t>(c)};
  if (face.glyphCount == 95U && target >= 0x20U && target <= 0x7EU) {
    return &face.glyphs[target - 0x20U];
  }
  for (uint16_t i = 0U; i < face.glyphCount; ++i) {
    if (face.glyphs[i].code == target) {
      return &face.glyphs[i];
    }
  }
  return nullptr;
}
} // namespace

// ========================================================================
// Graphics Implementation
// ========================================================================
void clear(Color bg) { vram.fill(static_cast<uint8_t>(bg)); }

void drawPixel(int x, int y, Color color) {
  if (x < 0 || x >= DisplayWidth || y < 0 || y >= DisplayHeight) {
    return;
  }
  vram[static_cast<size_t>(y * DisplayWidth + x)] = static_cast<uint8_t>(color);
}

void drawHLine(int x, int y, int w, Color color) {
  if (w <= 0 || y < 0 || y >= DisplayHeight) {
    return;
  }
  const int xStart{std::max(x, 0)};
  const int xEnd{std::min(x + w, DisplayWidth)};
  if (xStart >= xEnd) {
    return;
  }
  std::memset(&vram[static_cast<size_t>(y * DisplayWidth + xStart)],
              static_cast<uint8_t>(color), static_cast<size_t>(xEnd - xStart));
}

void drawVLine(int x, int y, int h, Color color) {
  if (h <= 0 || x < 0 || x >= DisplayWidth) {
    return;
  }
  const int yStart{std::max(y, 0)};
  const int yEnd{std::min(y + h, DisplayHeight)};
  const uint8_t c{static_cast<uint8_t>(color)};
  for (int yi = yStart; yi < yEnd; ++yi) {
    vram[static_cast<size_t>(yi * DisplayWidth + x)] = c;
  }
}

void drawDottedHLine(int x, int y, int w, int step, Color color) {
  if (w <= 0 || step <= 0 || y < 0 || y >= DisplayHeight) {
    return;
  }
  for (int i = 0; i < w; i += step) {
    drawPixel(x + i, y, color);
  }
}

void drawRect(int x, int y, int w, int h, Color color) {
  if (w <= 0 || h <= 0) {
    return;
  }
  drawHLine(x, y, w, color);
  if (h > 1) {
    drawHLine(x, y + h - 1, w, color);
  }
  if (h > 2) {
    drawVLine(x, y + 1, h - 2, color);
    if (w > 1) {
      drawVLine(x + w - 1, y + 1, h - 2, color);
    }
  }
}

void drawDottedRect(int x, int y, int w, int h, Color color) {
  if (w <= 0 || h <= 0) {
    return;
  }
  drawDottedHLine(x, y, w, 3, color);
  if (h > 1) {
    drawDottedHLine(x, y + h - 1, w, 3, color);
  }
  for (int i = 3; i < h - 1; i += 3) {
    drawPixel(x, y + i, color);
    if (w > 1) {
      drawPixel(x + w - 1, y + i, color);
    }
  }
}

void fillRect(int x, int y, int w, int h, Color color) {
  if (w <= 0 || h <= 0) {
    return;
  }
  const int xStart{std::max(x, 0)};
  const int xEnd{std::min(x + w, DisplayWidth)};
  const int yStart{std::max(y, 0)};
  const int yEnd{std::min(y + h, DisplayHeight)};
  if (xStart >= xEnd || yStart >= yEnd) {
    return;
  }
  const size_t span{static_cast<size_t>(xEnd - xStart)};
  const uint8_t c{static_cast<uint8_t>(color)};
  for (int yi = yStart; yi < yEnd; ++yi) {
    std::memset(&vram[static_cast<size_t>(yi * DisplayWidth + xStart)], c,
                span);
  }
}

void drawRoundedRect(int x, int y, int w, int h, int r, Color color) {
  if (w <= 0 || h <= 0) {
    return;
  }
  const int cr{std::max(0, std::min(r, std::min(w / 2, h / 2)))};
  if (cr <= 0) {
    drawRect(x, y, w, h, color);
    return;
  }
  drawHLine(x + cr, y, w - 2 * cr, color);
  drawHLine(x + cr, y + h - 1, w - 2 * cr, color);
  drawVLine(x, y + cr, h - 2 * cr, color);
  drawVLine(x + w - 1, y + cr, h - 2 * cr, color);
  for (int i = 1; i < cr; ++i) {
    const int d{cr - i};
    drawPixel(x + d, y + i, color);
    drawPixel(x + w - 1 - d, y + i, color);
    drawPixel(x + d, y + h - 1 - i, color);
    drawPixel(x + w - 1 - d, y + h - 1 - i, color);
  }
}

void fillRoundedRect(int x, int y, int w, int h, int r, Color color) {
  if (w <= 0 || h <= 0) {
    return;
  }
  const int cr{std::max(0, std::min(r, std::min(w / 2, h / 2)))};
  if (cr <= 0) {
    fillRect(x, y, w, h, color);
    return;
  }
  for (int i = 0; i < cr; ++i) {
    const int inset{cr - i};
    drawHLine(x + inset, y + i, w - 2 * inset, color);
    drawHLine(x + inset, y + h - 1 - i, w - 2 * inset, color);
  }
  fillRect(x, y + cr, w, h - 2 * cr, color);
}

void fillCircle(int cx, int cy, int r, Color color) {
  if (r <= 0) {
    drawPixel(cx, cy, color);
    return;
  }
  const int rSq{r * r};
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      if ((dx * dx + dy * dy) <= rSq) {
        drawPixel(cx + dx, cy + dy, color);
      }
    }
  }
}

void fillDownTriangle(int centerX, int topY, int halfWidth, Color color) {
  for (int row = 0; row <= halfWidth; ++row) {
    const int hw{halfWidth - row};
    drawHLine(centerX - hw, topY + row, 2 * hw + 1, color);
  }
}

void fillUpTriangle(int centerX, int bottomY, int halfWidth, Color color) {
  for (int row = 0; row <= halfWidth; ++row) {
    const int hw{halfWidth - row};
    drawHLine(centerX - hw, bottomY - row, 2 * hw + 1, color);
  }
}

void fillLeftTriangle(int tipX, int centerY, int width, Color color) {
  if (width <= 0) {
    return;
  }
  for (int col = 0; col < width; ++col) {
    drawVLine(tipX + col, centerY - col, 2 * col + 1, color);
  }
}

void drawChar(int x, int y, char c, Color color, int scale) {
  if (scale < 1) {
    return;
  }
  const uint8_t uc{static_cast<uint8_t>(c)};
  if (uc < Font5x7::FirstChar || uc > Font5x7::LastChar) {
    return;
  }

  const auto &bitmap{Font5x7::Glyphs[uc - Font5x7::FirstChar]};
  for (int col = 0; col < 5; ++col) {
    const uint8_t bits{bitmap[static_cast<size_t>(col)]};
    for (int row = 0; row < 7; ++row) {
      if ((bits & (1U << row)) != 0U) {
        if (scale == 1) {
          drawPixel(x + col, y + row, color);
        } else {
          fillRect(x + col * scale, y + row * scale, scale, scale, color);
        }
      }
    }
  }
}

int measureStringWidth(const char *str, int scale) {
  if (str == nullptr || *str == '\0' || scale < 1) {
    return 0;
  }
  const int len{static_cast<int>(std::strlen(str))};
  return len * (6 * scale) - scale;
}

void drawString(int x, int y, const char *str, Color color, int scale) {
  if (str == nullptr || scale < 1) {
    return;
  }
  const int advance{6 * scale};
  while (*str != '\0') {
    drawChar(x, y, *str++, color, scale);
    x += advance;
  }
}

void drawStringRight(int rightX, int y, const char *str, Color color,
                     int scale) {
  const int w{measureStringWidth(str, scale)};
  drawString(rightX - w + 1, y, str, color, scale);
}

void drawStringCentered(int centerX, int y, const char *str, Color color,
                        int scale) {
  const int w{measureStringWidth(str, scale)};
  drawString(centerX - (w / 2), y, str, color, scale);
}

int fontLineHeight(Font font) {
  return static_cast<int>(getFontFace(font).lineHeight);
}

int measureTextWidth(const char *str, Font font) {
  if (str == nullptr || *str == '\0') {
    return 0;
  }
  const auto &face{getFontFace(font)};
  int total{0};
  int lastGap{0};
  while (*str != '\0') {
    const auto *g{findGlyph(face, *str++)};
    if (g != nullptr) {
      total += static_cast<int>(g->advance);
      lastGap = (g->width > 0U && g->advance > g->width)
                    ? static_cast<int>(g->advance - g->width)
                    : 0;
    }
  }
  return std::max(0, total - lastGap);
}

void drawText(int x, int y, const char *str, Color color, Font font) {
  if (str == nullptr) {
    return;
  }
  const auto &face{getFontFace(font)};
  int cursorX{x};

  while (*str != '\0') {
    const auto *g{findGlyph(face, *str++)};
    if (g == nullptr) {
      continue;
    }
    if (g->width > 0U && g->height > 0U) {
      const int stride{(static_cast<int>(g->width) + 7) / 8};
      const uint8_t *src{&face.bitmap[g->bitmapOffset]};
      const int baseY{y + static_cast<int>(g->yOffset)};

      for (int row = 0; row < static_cast<int>(g->height); ++row) {
        const uint8_t *rowPtr{&src[row * stride]};
        const int py{baseY + row};
        if (py < 0 || py >= DisplayHeight) {
          continue;
        }
        for (int col = 0; col < static_cast<int>(g->width); ++col) {
          if ((rowPtr[col >> 3] & (0x80U >> (col & 7))) != 0U) {
            drawPixel(cursorX + col, py, color);
          }
        }
      }
    }
    cursorX += static_cast<int>(g->advance);
  }
}

void drawTextRight(int rightX, int y, const char *str, Color color, Font font) {
  const int w{measureTextWidth(str, font)};
  drawText(rightX - w + 1, y, str, color, font);
}

void drawTextCentered(int centerX, int y, const char *str, Color color,
                      Font font) {
  const int w{measureTextWidth(str, font)};
  drawText(centerX - (w / 2), y, str, color, font);
}

// ========================================================================
// Transport Implementation
// ========================================================================
void invalidateAll() {
  fullInvalidateRequested = true;
  pendingRefresh = true;
}

void updateDisplay() { startNonBlockingTransfer(); }

void processPendingTx() {
  if (pendingRefresh && !txInProgress) {
    startNonBlockingTransfer();
  }
}

bool isBusy() { return txInProgress || pendingRefresh; }

void onUartTxComplete(UART_HandleTypeDef *huart) {
  if (huart == &hcom_uart[COM1]) {
    txInProgress = false;
  }
}

void onUartError(UART_HandleTypeDef *huart) {
  if (huart == &hcom_uart[COM1]) {
    txInProgress = false;
    fullInvalidateRequested = true;
    pendingRefresh = true;
  }
}
} // namespace Display
