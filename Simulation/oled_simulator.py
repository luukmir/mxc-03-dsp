# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "pyserial",
#   "pygame-ce",
# ]
# ///
"""
STM32H723 MXC-03 1.47" (320x172) ST7789 IPS Color Display Simulator

Usage:
  uv run Simulation/oled_simulator.py [COM_PORT] [--baud 2000000] [--scale 3]

Controls:
  A / Left  / Wheel Down : Rotate CCW
  D / Right / Wheel Up   : Rotate CW
  E / Enter / Space      : Short Click (Confirm / Toggle)
  R / Esc / Backspace    : Long Press  (Back / Tab Bar)
  S                      : Force full-frame resync
"""

import argparse
import sys
import time
import pygame
import serial
import serial.tools.list_ports

WIDTH = 320
HEIGHT = 172
DEFAULT_BAUD = 2000000
DEFAULT_SCALE = 3
CORNER_RADIUS = 16  # Approximate physical corner radius of 1.47" ST7789 IPS

SYNC_HEADER = b"\xff\xad"  # v3: horizontal dirty-span hybrid 1B/2B RLE

# Must match Display::Color enum order in Core/Inc/display_engine.hpp
PALETTE_RGB = [
    bytes((10, 13, 18)),     # 0:  Bg (#0A0D12)
    bytes((20, 25, 35)),     # 1:  Surface (#141923)
    bytes((32, 41, 56)),     # 2:  SurfaceHi (#202938)
    bytes((58, 70, 89)),     # 3:  Border (#3A4659)
    bytes((100, 116, 139)),  # 4:  Muted (#64748B)
    bytes((28, 35, 48)),     # 5:  DimSeg (#1C2330)
    bytes((226, 232, 240)),  # 6:  Text (#E2E8F0)
    bytes((255, 255, 255)),  # 7:  White (#FFFFFF)
    bytes((56, 189, 248)),   # 8:  Accent (#38BDF8)
    bytes((22, 78, 99)),     # 9:  AccentDim (#164E63)
    bytes((34, 197, 94)),    # 10: Green (#22C55E)
    bytes((74, 222, 128)),   # 11: GreenBright (#4ADE80)
    bytes((250, 204, 21)),   # 12: Yellow (#FACC15)
    bytes((251, 146, 60)),   # 13: Orange (#FB923C)
    bytes((239, 68, 68)),    # 14: Red (#EF4444)
    bytes((59, 130, 246)),   # 15: BlueFx (#3B82F6)
    bytes((168, 85, 247)),   # 16: PurpleFx (#A855F7)
    bytes((20, 184, 166)),   # 17: TealFx (#14B8A6)
]


def detect_port(explicit_port: str | None) -> str:
    if explicit_port:
        return explicit_port
    for p in serial.tools.list_ports.comports():
        desc = (p.description or "").upper()
        if "STLINK" in desc or "STM" in desc:
            return p.device
    return "COM3"


def build_bezel_overlay(width: int, height: int, radius: int) -> pygame.Surface:
    """Create a 1.47" rounded-corner bezel mask overlay."""
    overlay = pygame.Surface((width, height), pygame.SRCALPHA)
    overlay.fill((0, 0, 0, 255))
    pygame.draw.rect(
        overlay,
        (0, 0, 0, 0),
        pygame.Rect(0, 0, width, height),
        border_radius=radius,
    )
    pygame.draw.rect(
        overlay,
        (45, 52, 66, 255),
        pygame.Rect(0, 0, width, height),
        width=2,
        border_radius=radius,
    )
    return overlay


def apply_diff_rle_packet(payload: bytes, rgb_buf: bytearray) -> bool:
    """Fast slice-based hybrid 1B/2B RLE decoder directly into RGB24 buffer."""
    pos = 0
    total = len(payload)
    pal = PALETTE_RGB
    pal_len = len(pal)
    row_stride = WIDTH * 3
    updated = False

    while pos + 5 <= total:
        row_y = payload[pos]
        x_start = payload[pos + 1] | (payload[pos + 2] << 8)
        rle_len = payload[pos + 3] | (payload[pos + 4] << 8)
        pos += 5
        end = pos + rle_len
        if end > total:
            break

        if row_y < HEIGHT and x_start < WIDTH:
            row_base = row_y * row_stride
            x = x_start
            p = pos
            while p < end and x < WIDTH:
                tag = payload[p]
                p += 1
                if (tag & 0x80) == 0:
                    run_len = (tag >> 5) + 1
                    color_idx = tag & 0x1F
                else:
                    if p >= end:
                        break
                    color_idx = tag & 0x1F
                    run_len = payload[p]
                    p += 1

                span = WIDTH - x if (x + run_len > WIDTH) else run_len
                if span > 0:
                    c_bytes = pal[color_idx] if color_idx < pal_len else pal[0]
                    dst = row_base + x * 3
                    rgb_buf[dst : dst + span * 3] = c_bytes * span
                    x += span
            updated = True

        pos = end

    return updated


def main() -> None:
    parser = argparse.ArgumentParser(
        description='MXC-03 1.47" (320x172) ST7789 Color Simulator'
    )
    parser.add_argument("port", nargs="?", default=None, help="Serial port (e.g. COM3)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="UART baud rate")
    parser.add_argument("--scale", type=int, default=DEFAULT_SCALE, help="Pixel scale factor")
    args = parser.parse_args()

    port = detect_port(args.port)
    print(f'Opening {port} @ {args.baud} bps (320x172 ST7789 IPS Simulator)...')
    try:
        ser = serial.Serial(port, args.baud, timeout=0.005)
    except Exception as exc:
        print(f"COM Port Opening Error: {exc}")
        sys.exit(1)

    pygame.init()
    scale = max(1, args.scale)
    win_w = WIDTH * scale
    win_h = HEIGHT * scale
    screen = pygame.display.set_mode((win_w, win_h))
    pygame.display.set_caption(f'MXC-03 1.47" ST7789 Simulator ({port} @ {args.baud})')
    clock = pygame.time.Clock()

    rgb_buf = bytearray(PALETTE_RGB[0] * (WIDTH * HEIGHT))
    bezel = build_bezel_overlay(win_w, win_h, CORNER_RADIUS * scale)

    print("Simulator running.")
    print("  [A/Left/WheelDown]: CCW   [D/Right/WheelUp]: CW")
    print("  [E/Space/Enter]:    Click [R/Esc/Backspace]: Long Press")
    print("  [S]:                Force full-frame resync")

    ser.reset_input_buffer()
    ser.write(b"S")
    last_sync_retry = time.monotonic()
    got_any_frame = False
    rx_buf = bytearray()

    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                ser.close()
                pygame.quit()
                sys.exit(0)
            elif event.type == pygame.KEYDOWN:
                if event.key in (pygame.K_a, pygame.K_LEFT):
                    ser.write(b"A")
                elif event.key in (pygame.K_d, pygame.K_RIGHT):
                    ser.write(b"D")
                elif event.key in (pygame.K_e, pygame.K_RETURN, pygame.K_SPACE):
                    ser.write(b"E")
                elif event.key in (pygame.K_r, pygame.K_ESCAPE, pygame.K_BACKSPACE):
                    ser.write(b"R")
                elif event.key == pygame.K_s:
                    ser.write(b"S")
            elif event.type == pygame.MOUSEWHEEL:
                if event.y > 0:
                    ser.write(b"D")
                elif event.y < 0:
                    ser.write(b"A")

        if not got_any_frame and (time.monotonic() - last_sync_retry) > 0.5:
            ser.write(b"S")
            last_sync_retry = time.monotonic()

        waiting = ser.in_waiting
        if waiting > 0:
            rx_buf += ser.read(waiting)
            present_now = False

            while len(rx_buf) >= 6:
                idx = rx_buf.find(SYNC_HEADER)
                if idx == -1:
                    rx_buf = rx_buf[-1:]
                    break
                if idx > 0:
                    del rx_buf[:idx]
                if len(rx_buf) < 6:
                    break

                payload_len = rx_buf[2] | (rx_buf[3] << 8)
                flags = rx_buf[4]
                total_len = 5 + payload_len + 1
                if payload_len > 16384:
                    del rx_buf[:2]
                    continue
                if len(rx_buf) < total_len:
                    break

                payload = bytes(rx_buf[5 : 5 + payload_len])
                expected_xor = rx_buf[5 + payload_len]
                del rx_buf[:total_len]

                calc_xor = flags
                for b in payload:
                    calc_xor ^= b

                if calc_xor == expected_xor:
                    if apply_diff_rle_packet(payload, rgb_buf):
                        got_any_frame = True
                        if (flags & 0x01) != 0:
                            present_now = True
                else:
                    ser.write(b"S")

            if present_now:
                fb = pygame.image.frombuffer(rgb_buf, (WIDTH, HEIGHT), "RGB")
                scaled = pygame.transform.scale(fb, (win_w, win_h))
                screen.blit(scaled, (0, 0))
                screen.blit(bezel, (0, 0))
                pygame.display.flip()

        clock.tick(180)


if __name__ == "__main__":
    main()
