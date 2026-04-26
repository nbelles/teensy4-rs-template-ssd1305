# SSD1305 OLED Display Template — Teensy 4.1

Standalone template for driving an SSD1305 128×32 OLED display over I2C (Wire2) on the Teensy 4.1. Includes a full framebuffer driver with drawing primitives and text rendering.

## Hardware

- Teensy 4.1
- SSD1305 128×32 OLED display (I2C mode, address 0x3C)
- Pin 28 connected to the display's reset pin

## Pins Used

| Function | Teensy Pin | Notes                                |
| -------- | ---------- | ------------------------------------ |
| SCL      | 24         | Wire2 (LPI2C4), open-drain + pull-up |
| SDA      | 25         | Wire2 (LPI2C4), open-drain + pull-up |
| RST      | 28         | Display hardware reset (active low)  |

External 4.7kΩ pull-up resistors on SCL/SDA are recommended for reliability, though the internal 22kΩ pull-ups are enabled by default.

## What It Does

1. Initializes LPI2C4 with open-drain pad configuration
2. Retries display init up to 20 times with I2C bus recovery
3. Runs a character-cycling demo filling all 84 character positions (4 rows × 21 columns) at ~30 fps

## Driver Features

The `ssd1305.rs` module provides:

- **Framebuffer**: 512-byte buffer, flushed with `display()`
- **Primitives**: `draw_pixel`, `draw_line`, `draw_hline`, `draw_vline`
- **Shapes**: `draw_rect`, `fill_rect`, `draw_round_rect`, `fill_round_rect`, `draw_circle`, `fill_circle`, `draw_ellipse`, `fill_ellipse`, `draw_triangle`, `fill_triangle`
- **Text**: `draw_char`, `draw_str`, `draw_char_scaled`, `draw_str_scaled` with built-in 5×8 font (95 printable ASCII characters)
- **Reliability**: Write retry with hardware reset and automatic re-init

## Build & Flash

```bash
cargo objcopy --release -- -O ihex target/ssd1305-template.hex
teensy_loader_cli --mcu=TEENSY41 -w target/ssd1305-template.hex -v
```

## USB Serial Monitor

```bash
screen /dev/cu.usbmodem*
```

## Dependencies

- `teensy4-bsp` — Board support package
- `embedded-hal` 0.2 — I2C `Write` and `OutputPin` traits
- `imxrt-log` — USB serial logging
- `rtic` v2 — Real-time task framework
