//! Minimal SSD1305 128×32 OLED display driver over I2C.
//!
//! Ported from the Adafruit SSD1305 + GFX libraries.
//! Provides a framebuffer with pixel, line, hline, and vline drawing,
//! flushed to the display via [`Ssd1305::display`].

use embedded_hal::blocking::i2c::Write as I2cWrite;
use embedded_hal::digital::v2::OutputPin;

pub const WIDTH: usize = 128;
pub const HEIGHT: usize = 32;
const PAGES: usize = HEIGHT / 8; // 4 pages of 8 vertical pixels
const BUF_SIZE: usize = WIDTH * PAGES; // 512 bytes

// I2C protocol bytes
const DEFAULT_ADDR: u8 = 0x3C;
const CTRL_CMD: u8 = 0x00; // Co=0, D/C=0 → command stream
const CTRL_DATA: u8 = 0x40; // Co=0, D/C=1 → data stream

// SSD1305 hardware offsets for the 128×32 module
const PAGE_OFFSET: u8 = 4;
const COL_OFFSET: u8 = 4;

// SSD1305 command bytes
const DISPLAY_OFF: u8 = 0xAE;
const DISPLAY_ON: u8 = 0xAF;
const SET_LOW_COL: u8 = 0x00;
const SET_HIGH_COL: u8 = 0x10;
const SET_START_LINE: u8 = 0x40;
const SET_CONTRAST: u8 = 0x81;
const SET_BRIGHTNESS: u8 = 0x82;
const SEG_REMAP: u8 = 0xA0;
const NORMAL_DISPLAY: u8 = 0xA6;
const SET_MULTIPLEX: u8 = 0xA8;
const MASTER_CONFIG: u8 = 0xAD;
const COM_SCAN_DEC: u8 = 0xC8;
const SET_DISPLAY_OFFSET: u8 = 0xD3;
const SET_CLOCK_DIV: u8 = 0xD5;
const SET_AREA_COLOR: u8 = 0xD8;
const SET_PRECHARGE: u8 = 0xD9;
const SET_COM_PINS: u8 = 0xDA;
const SET_LUT: u8 = 0x91;
const SET_PAGE_START: u8 = 0xB0;

/// Framebuffer-backed SSD1305 128×32 OLED driver.
///
/// Generic over any I2C peripheral implementing `embedded_hal::blocking::i2c::Write`
/// and an optional reset pin implementing `OutputPin`.
pub struct Ssd1305<I2C, RST: OutputPin> {
    i2c: I2C,
    addr: u8,
    rst: RST,
    buffer: [u8; BUF_SIZE],
}

impl<I2C, RST, E> Ssd1305<I2C, RST>
where
    I2C: I2cWrite<Error = E>,
    RST: OutputPin,
{
    /// Create a new driver with the default I2C address (0x3C).
    pub fn new(i2c: I2C, rst: RST) -> Self {
        Self {
            i2c,
            addr: DEFAULT_ADDR,
            rst,
            buffer: [0; BUF_SIZE],
        }
    }

    /// Create a new driver with a custom I2C address.
    pub fn new_with_addr(i2c: I2C, rst: RST, addr: u8) -> Self {
        Self {
            i2c,
            addr,
            rst,
            buffer: [0; BUF_SIZE],
        }
    }

    /// Send the 128×32 initialisation sequence and turn the display on.
    ///
    /// A ~100 ms delay after calling this (before the first `display()`) is
    /// recommended by the datasheet but not enforced here.
    pub fn init(&mut self) -> Result<(), E> {
        // Exact init sequence from Adafruit_SSD1305.cpp for 128×32.
        // Sent as (command, arg) pairs to keep each I2C transaction small
        // and avoid FIFO/bus issues.
        self.command(DISPLAY_OFF)?;
        self.command(SET_LOW_COL | 0x0)?;
        self.command(SET_HIGH_COL | 0x0)?;
        self.command(SET_START_LINE | 0x0)?;
        self.command(0x2E)?; // deactivate scroll
        self.send_commands(&[SET_CONTRAST, 0x32])?;
        self.send_commands(&[SET_BRIGHTNESS, 0x10])?;
        self.command(SEG_REMAP | 0x01)?;
        self.command(NORMAL_DISPLAY)?;
        self.send_commands(&[SET_MULTIPLEX, 0x3F])?; // 1/64 duty
        self.send_commands(&[MASTER_CONFIG, 0x8E])?; // external Vcc
        self.command(COM_SCAN_DEC)?;
        self.send_commands(&[SET_DISPLAY_OFFSET, 0x40])?;
        self.send_commands(&[SET_CLOCK_DIV, 0xF0])?;
        self.send_commands(&[SET_AREA_COLOR, 0x05])?;
        self.send_commands(&[SET_PRECHARGE, 0xF1])?;
        self.send_commands(&[SET_COM_PINS, 0x12])?;
        self.send_commands(&[SET_LUT, 0x3F, 0x3F, 0x3F, 0x3F])?;
        self.command(DISPLAY_ON)?;
        self.send_commands(&[SET_CONTRAST, 0x2F])?;
        Ok(())
    }

    /// Clear the framebuffer to black (all pixels off).
    pub fn clear(&mut self) {
        self.buffer = [0; BUF_SIZE];
    }

    /// Flush the entire framebuffer to the display over I2C.
    pub fn display(&mut self) -> Result<(), E> {
        for page in 0..PAGES {
            // Set page address and column start
            let cmd_buf = [
                CTRL_CMD,
                SET_PAGE_START + page as u8 + PAGE_OFFSET,
                SET_HIGH_COL | ((COL_OFFSET >> 4) & 0x0F),
                SET_LOW_COL | (COL_OFFSET & 0x0F),
            ];
            self.write_retry(&cmd_buf)?;

            // Copy page data into a buffer prefixed with the data control byte
            let mut data_buf = [0u8; 1 + WIDTH];
            data_buf[0] = CTRL_DATA;
            let start = page * WIDTH;
            data_buf[1..].copy_from_slice(&self.buffer[start..start + WIDTH]);
            self.write_retry(&data_buf)?;
        }
        Ok(())
    }

    // -- Drawing primitives --------------------------------------------------

    /// Set or clear a single pixel in the framebuffer.
    pub fn draw_pixel(&mut self, x: i16, y: i16, color: bool) {
        if x < 0 || x >= WIDTH as i16 || y < 0 || y >= HEIGHT as i16 {
            return;
        }
        let x = x as usize;
        let y = y as usize;
        let idx = x + (y / 8) * WIDTH;
        if color {
            self.buffer[idx] |= 1 << (y & 7);
        } else {
            self.buffer[idx] &= !(1 << (y & 7));
        }
    }

    /// Draw a line between two points using Bresenham's algorithm.
    pub fn draw_line(&mut self, mut x0: i16, mut y0: i16, mut x1: i16, mut y1: i16, color: bool) {
        // Fast-path: perfectly vertical
        if x0 == x1 {
            if y0 > y1 {
                core::mem::swap(&mut y0, &mut y1);
            }
            self.draw_vline(x0, y0, y1 - y0 + 1, color);
            return;
        }
        // Fast-path: perfectly horizontal
        if y0 == y1 {
            if x0 > x1 {
                core::mem::swap(&mut x0, &mut x1);
            }
            self.draw_hline(x0, y0, x1 - x0 + 1, color);
            return;
        }

        let steep = (y1 - y0).abs() > (x1 - x0).abs();
        if steep {
            core::mem::swap(&mut x0, &mut y0);
            core::mem::swap(&mut x1, &mut y1);
        }
        if x0 > x1 {
            core::mem::swap(&mut x0, &mut x1);
            core::mem::swap(&mut y0, &mut y1);
        }

        let dx = x1 - x0;
        let dy = (y1 - y0).abs();
        let mut err = dx / 2;
        let ystep: i16 = if y0 < y1 { 1 } else { -1 };

        let mut y = y0;
        for x in x0..=x1 {
            if steep {
                self.draw_pixel(y, x, color);
            } else {
                self.draw_pixel(x, y, color);
            }
            err -= dy;
            if err < 0 {
                y += ystep;
                err += dx;
            }
        }
    }

    /// Draw a horizontal line starting at (x, y) with width `w` pixels.
    pub fn draw_hline(&mut self, x: i16, y: i16, w: i16, color: bool) {
        for i in 0..w {
            self.draw_pixel(x + i, y, color);
        }
    }

    /// Draw a vertical line starting at (x, y) with height `h` pixels.
    pub fn draw_vline(&mut self, x: i16, y: i16, h: i16, color: bool) {
        for i in 0..h {
            self.draw_pixel(x, y + i, color);
        }
    }

    /// Fill the entire screen with a color.
    pub fn fill_screen(&mut self, color: bool) {
        let val = if color { 0xFF } else { 0x00 };
        self.buffer = [val; BUF_SIZE];
    }

    // -- Rectangles ----------------------------------------------------------

    /// Draw an outlined rectangle.
    pub fn draw_rect(&mut self, x: i16, y: i16, w: i16, h: i16, color: bool) {
        self.draw_hline(x, y, w, color);
        self.draw_hline(x, y + h - 1, w, color);
        self.draw_vline(x, y, h, color);
        self.draw_vline(x + w - 1, y, h, color);
    }

    /// Draw a filled rectangle.
    pub fn fill_rect(&mut self, x: i16, y: i16, w: i16, h: i16, color: bool) {
        for i in 0..h {
            self.draw_hline(x, y + i, w, color);
        }
    }

    /// Draw an outlined rounded rectangle.
    pub fn draw_round_rect(&mut self, x: i16, y: i16, w: i16, h: i16, r: i16, color: bool) {
        let r = r.min(w / 2).min(h / 2);
        // Straight edges
        self.draw_hline(x + r, y, w - 2 * r, color);
        self.draw_hline(x + r, y + h - 1, w - 2 * r, color);
        self.draw_vline(x, y + r, h - 2 * r, color);
        self.draw_vline(x + w - 1, y + r, h - 2 * r, color);
        // Four corners
        self.draw_circle_corner(x + r, y + r, r, 1, color);
        self.draw_circle_corner(x + w - r - 1, y + r, r, 2, color);
        self.draw_circle_corner(x + w - r - 1, y + h - r - 1, r, 4, color);
        self.draw_circle_corner(x + r, y + h - r - 1, r, 8, color);
    }

    /// Draw a filled rounded rectangle.
    pub fn fill_round_rect(&mut self, x: i16, y: i16, w: i16, h: i16, r: i16, color: bool) {
        let r = r.min(w / 2).min(h / 2);
        // Central filled rect
        self.fill_rect(x + r, y, w - 2 * r, h, color);
        // Filled corners
        self.fill_circle_sides(x + w - r - 1, y + r, r, 1, h - 2 * r - 1, color);
        self.fill_circle_sides(x + r, y + r, r, 2, h - 2 * r - 1, color);
    }

    // -- Circles -------------------------------------------------------------

    /// Draw an outlined circle.
    pub fn draw_circle(&mut self, x0: i16, y0: i16, r: i16, color: bool) {
        let mut f = 1 - r;
        let mut dd_f_x: i16 = 1;
        let mut dd_f_y: i16 = -2 * r;
        let mut x: i16 = 0;
        let mut y: i16 = r;

        self.draw_pixel(x0, y0 + r, color);
        self.draw_pixel(x0, y0 - r, color);
        self.draw_pixel(x0 + r, y0, color);
        self.draw_pixel(x0 - r, y0, color);

        while x < y {
            if f >= 0 {
                y -= 1;
                dd_f_y += 2;
                f += dd_f_y;
            }
            x += 1;
            dd_f_x += 2;
            f += dd_f_x;

            self.draw_pixel(x0 + x, y0 + y, color);
            self.draw_pixel(x0 - x, y0 + y, color);
            self.draw_pixel(x0 + x, y0 - y, color);
            self.draw_pixel(x0 - x, y0 - y, color);
            self.draw_pixel(x0 + y, y0 + x, color);
            self.draw_pixel(x0 - y, y0 + x, color);
            self.draw_pixel(x0 + y, y0 - x, color);
            self.draw_pixel(x0 - y, y0 - x, color);
        }
    }

    /// Draw a filled circle.
    pub fn fill_circle(&mut self, x0: i16, y0: i16, r: i16, color: bool) {
        self.draw_vline(x0, y0 - r, 2 * r + 1, color);
        self.fill_circle_sides(x0, y0, r, 3, 0, color);
    }

    // -- Ellipses ------------------------------------------------------------

    /// Draw an outlined ellipse.
    pub fn draw_ellipse(&mut self, x0: i16, y0: i16, rx: i16, ry: i16, color: bool) {
        let mut x: i16 = 0;
        let mut y: i16 = ry;
        let rx2 = (rx as i32) * (rx as i32);
        let ry2 = (ry as i32) * (ry as i32);
        let two_rx2 = 2 * rx2;
        let two_ry2 = 2 * ry2;
        let mut d = ry2 - rx2 * ry as i32 + rx2 / 4;

        // Region 1
        while two_ry2 * x as i32 <= two_rx2 * y as i32 {
            self.draw_pixel(x0 + x, y0 + y, color);
            self.draw_pixel(x0 - x, y0 + y, color);
            self.draw_pixel(x0 + x, y0 - y, color);
            self.draw_pixel(x0 - x, y0 - y, color);
            x += 1;
            if d < 0 {
                d += ry2 * (2 * x as i32 + 1);
            } else {
                y -= 1;
                d += ry2 * (2 * x as i32 + 1) - two_rx2 * y as i32;
            }
        }

        // Region 2
        d = ry2 * ((2 * x as i32 + 1) * (2 * x as i32 + 1)) / 4
            + rx2 * ((y as i32 - 1) * (y as i32 - 1))
            - rx2 * ry2;
        while y >= 0 {
            self.draw_pixel(x0 + x, y0 + y, color);
            self.draw_pixel(x0 - x, y0 + y, color);
            self.draw_pixel(x0 + x, y0 - y, color);
            self.draw_pixel(x0 - x, y0 - y, color);
            y -= 1;
            if d > 0 {
                d += rx2 * (1 - 2 * y as i32);
            } else {
                x += 1;
                d += two_ry2 * x as i32 + rx2 * (1 - 2 * y as i32);
            }
        }
    }

    /// Draw a filled ellipse.
    pub fn fill_ellipse(&mut self, x0: i16, y0: i16, rx: i16, ry: i16, color: bool) {
        let mut x: i16 = 0;
        let mut y: i16 = ry;
        let rx2 = (rx as i32) * (rx as i32);
        let ry2 = (ry as i32) * (ry as i32);
        let two_rx2 = 2 * rx2;
        let two_ry2 = 2 * ry2;
        let mut d = ry2 - rx2 * ry as i32 + rx2 / 4;
        let mut last_y = y;

        // Region 1
        while two_ry2 * x as i32 <= two_rx2 * y as i32 {
            x += 1;
            if d < 0 {
                d += ry2 * (2 * x as i32 + 1);
            } else {
                // Fill horizontal spans when y changes
                self.draw_hline(x0 - (x - 1), y0 + last_y, 2 * (x - 1) + 1, color);
                self.draw_hline(x0 - (x - 1), y0 - last_y, 2 * (x - 1) + 1, color);
                y -= 1;
                last_y = y;
                d += ry2 * (2 * x as i32 + 1) - two_rx2 * y as i32;
            }
        }

        // Region 2
        d = ry2 * ((2 * x as i32 + 1) * (2 * x as i32 + 1)) / 4
            + rx2 * ((y as i32 - 1) * (y as i32 - 1))
            - rx2 * ry2;
        while y >= 0 {
            self.draw_hline(x0 - x, y0 + y, 2 * x + 1, color);
            self.draw_hline(x0 - x, y0 - y, 2 * x + 1, color);
            y -= 1;
            if d > 0 {
                d += rx2 * (1 - 2 * y as i32);
            } else {
                x += 1;
                d += two_ry2 * x as i32 + rx2 * (1 - 2 * y as i32);
            }
        }
    }

    // -- Triangles -----------------------------------------------------------

    /// Draw an outlined triangle.
    pub fn draw_triangle(
        &mut self,
        x0: i16,
        y0: i16,
        x1: i16,
        y1: i16,
        x2: i16,
        y2: i16,
        color: bool,
    ) {
        self.draw_line(x0, y0, x1, y1, color);
        self.draw_line(x1, y1, x2, y2, color);
        self.draw_line(x2, y2, x0, y0, color);
    }

    /// Draw a filled triangle.
    pub fn fill_triangle(
        &mut self,
        mut x0: i16,
        mut y0: i16,
        mut x1: i16,
        mut y1: i16,
        mut x2: i16,
        mut y2: i16,
        color: bool,
    ) {
        // Sort vertices by y-coordinate ascending
        if y0 > y1 {
            core::mem::swap(&mut x0, &mut x1);
            core::mem::swap(&mut y0, &mut y1);
        }
        if y1 > y2 {
            core::mem::swap(&mut x1, &mut x2);
            core::mem::swap(&mut y1, &mut y2);
        }
        if y0 > y1 {
            core::mem::swap(&mut x0, &mut x1);
            core::mem::swap(&mut y0, &mut y1);
        }

        if y0 == y2 {
            // Degenerate: all on same line
            let a = x0.min(x1).min(x2);
            let b = x0.max(x1).max(x2);
            self.draw_hline(a, y0, b - a + 1, color);
            return;
        }

        let dx01 = x1 - x0;
        let dy01 = y1 - y0;
        let dx02 = x2 - x0;
        let dy02 = y2 - y0;
        let dx12 = x2 - x1;
        let dy12 = y2 - y1;
        let mut sa: i32 = 0;
        let mut sb: i32 = 0;

        let last = if y1 == y2 { y1 } else { y1 - 1 };

        let mut y = y0;
        while y <= last {
            let mut a = x0 + (sa / dy01 as i32) as i16;
            let mut b = x0 + (sb / dy02 as i32) as i16;
            sa += dx01 as i32;
            sb += dx02 as i32;
            if a > b {
                core::mem::swap(&mut a, &mut b);
            }
            self.draw_hline(a, y, b - a + 1, color);
            y += 1;
        }

        sa = dx12 as i32 * (y - y1) as i32;
        sb = dx02 as i32 * (y - y0) as i32;
        while y <= y2 {
            let mut a = x1 + (sa / dy12 as i32) as i16;
            let mut b = x0 + (sb / dy02 as i32) as i16;
            sa += dx12 as i32;
            sb += dx02 as i32;
            if a > b {
                core::mem::swap(&mut a, &mut b);
            }
            self.draw_hline(a, y, b - a + 1, color);
            y += 1;
        }
    }

    // -- Helpers for circles / rounded rects ---------------------------------

    /// Draw quarter-circle arcs. `corners` is a bitmask:
    /// bit 0 = top-left, bit 1 = top-right, bit 2 = bottom-right, bit 3 = bottom-left.
    fn draw_circle_corner(&mut self, x0: i16, y0: i16, r: i16, corners: u8, color: bool) {
        let mut f = 1 - r;
        let mut dd_f_x: i16 = 1;
        let mut dd_f_y: i16 = -2 * r;
        let mut x: i16 = 0;
        let mut y: i16 = r;

        while x < y {
            if f >= 0 {
                y -= 1;
                dd_f_y += 2;
                f += dd_f_y;
            }
            x += 1;
            dd_f_x += 2;
            f += dd_f_x;
            if corners & 4 != 0 {
                self.draw_pixel(x0 + x, y0 + y, color);
                self.draw_pixel(x0 + y, y0 + x, color);
            }
            if corners & 2 != 0 {
                self.draw_pixel(x0 + x, y0 - y, color);
                self.draw_pixel(x0 + y, y0 - x, color);
            }
            if corners & 8 != 0 {
                self.draw_pixel(x0 - y, y0 + x, color);
                self.draw_pixel(x0 - x, y0 + y, color);
            }
            if corners & 1 != 0 {
                self.draw_pixel(x0 - y, y0 - x, color);
                self.draw_pixel(x0 - x, y0 - y, color);
            }
        }
    }

    /// Fill circle sides (used for filled circles and rounded rects).
    /// `sides`: bit 0 = right half, bit 1 = left half.
    /// `delta` extends the vertical fill for round-rect usage.
    fn fill_circle_sides(&mut self, x0: i16, y0: i16, r: i16, sides: u8, delta: i16, color: bool) {
        let mut f = 1 - r;
        let mut dd_f_x: i16 = 1;
        let mut dd_f_y: i16 = -2 * r;
        let mut x: i16 = 0;
        let mut y: i16 = r;
        let mut px: i16 = x;
        let mut py: i16 = y;
        let delta = delta + 1;

        while x < y {
            if f >= 0 {
                y -= 1;
                dd_f_y += 2;
                f += dd_f_y;
            }
            x += 1;
            dd_f_x += 2;
            f += dd_f_x;
            if x < y + 1 {
                if sides & 1 != 0 {
                    self.draw_vline(x0 + x, y0 - y, 2 * y + delta, color);
                }
                if sides & 2 != 0 {
                    self.draw_vline(x0 - x, y0 - y, 2 * y + delta, color);
                }
            }
            if y != py {
                if sides & 1 != 0 {
                    self.draw_vline(x0 + py, y0 - px, 2 * px + delta, color);
                }
                if sides & 2 != 0 {
                    self.draw_vline(x0 - py, y0 - px, 2 * px + delta, color);
                }
                py = y;
            }
            px = x;
        }
    }

    /// Get a mutable reference to the underlying I2C peripheral.
    ///
    /// Useful for bus recovery (reset, clear FIFO, clear status).
    pub fn i2c_mut(&mut self) -> &mut I2C {
        &mut self.i2c
    }

    /// Release the I2C peripheral, consuming the driver.
    pub fn release(self) -> I2C {
        self.i2c
    }

    // -- Text / character drawing --------------------------------------------

    /// Draw a single 5×8 character at pixel position (x, y).
    ///
    /// - `color = true`: set pixels where the glyph has bits (normal white-on-black).
    /// - `color = false`: clear pixels where the glyph has bits (inverted / knockout).
    ///
    /// Characters outside printable ASCII (32–126) are drawn as a solid block.
    /// Returns the width consumed (6 px: 5 glyph + 1 spacing) for chaining.
    pub fn draw_char(&mut self, x: i16, y: i16, ch: u8, color: bool) -> i16 {
        let idx = if ch >= 0x20 && ch <= 0x7E {
            (ch - 0x20) as usize
        } else {
            // Non-printable → index 95 is a solid block sentinel
            95
        };

        for col in 0..5u8 {
            let bits = FONT_5X8[idx * 5 + col as usize];
            for row in 0..8u8 {
                if bits & (1 << row) != 0 {
                    self.draw_pixel(x + col as i16, y + row as i16, color);
                }
            }
        }
        6 // 5 px glyph + 1 px spacing
    }

    /// Draw a string at pixel position (x, y).
    ///
    /// - `color = true`: normal (set pixels).
    /// - `color = false`: inverted (clear pixels where text appears).
    ///
    /// Newlines (`\n`) move to the next line (y += 8). Carriage returns are ignored.
    pub fn draw_str(&mut self, mut x: i16, mut y: i16, s: &str, color: bool) {
        let x_start = x;
        for &b in s.as_bytes() {
            match b {
                b'\n' => {
                    x = x_start;
                    y += 8;
                }
                b'\r' => {}
                _ => {
                    self.draw_char(x, y, b, color);
                    x += 6;
                }
            }
        }
    }

    /// Draw a single 5×8 character scaled by `scale` at pixel position (x, y).
    ///
    /// Each font pixel becomes a `scale × scale` block.
    /// Returns the width consumed: `(5 * scale + 1)`.
    pub fn draw_char_scaled(&mut self, x: i16, y: i16, ch: u8, color: bool, scale: i16) -> i16 {
        let idx = if ch >= 0x20 && ch <= 0x7E {
            (ch - 0x20) as usize
        } else {
            95
        };

        for col in 0..5i16 {
            let bits = FONT_5X8[idx * 5 + col as usize];
            for row in 0..8i16 {
                if bits & (1 << row) != 0 {
                    self.fill_rect(x + col * scale, y + row * scale, scale, scale, color);
                }
            }
        }
        5 * scale + 1
    }

    /// Draw a string scaled by `scale` at pixel position (x, y).
    pub fn draw_str_scaled(&mut self, mut x: i16, mut y: i16, s: &str, color: bool, scale: i16) {
        let x_start = x;
        let char_w = 6 * scale;
        let char_h = 8 * scale;
        for &b in s.as_bytes() {
            match b {
                b'\n' => {
                    x = x_start;
                    y += char_h;
                }
                b'\r' => {}
                _ => {
                    self.draw_char_scaled(x, y, b, color, scale);
                    x += char_w;
                }
            }
        }
    }

    // -- Internal helpers ----------------------------------------------------

    /// Send a single command byte.
    fn command(&mut self, cmd: u8) -> Result<(), E> {
        self.write_retry(&[CTRL_CMD, cmd])
    }

    /// Send a short sequence of command bytes (up to 15).
    fn send_commands(&mut self, cmds: &[u8]) -> Result<(), E> {
        let mut buf = [0u8; 16]; // control byte + up to 15 command bytes
        buf[0] = CTRL_CMD;
        let len = cmds.len().min(15);
        buf[1..1 + len].copy_from_slice(&cmds[..len]);
        self.write_retry(&buf[..1 + len])
    }

    /// Write with up to 3 retries on failure.
    /// If all 3 fail, re-initialises the display and tries once more.
    fn write_retry(&mut self, buf: &[u8]) -> Result<(), E> {
        for _ in 0..3 {
            match self.i2c.write(self.addr, buf) {
                Ok(()) => return Ok(()),
                Err(_) => {
                    cortex_m::asm::delay(1_000);
                }
            }
        }
        // All retries failed — hardware reset and re-init
        log::warn!("I2C write failed 3x, hardware-resetting display");
        self.hardware_reset();
        self.reinit_raw();
        self.i2c.write(self.addr, buf)
    }

    /// Toggle the hardware reset pin: LOW for ~10 µs, then HIGH, then wait ~10 µs.
    fn hardware_reset(&mut self) {
        let _ = self.rst.set_low();
        cortex_m::asm::delay(6_000); // ~10 µs at 600 MHz
        let _ = self.rst.set_high();
        cortex_m::asm::delay(6_000_000); // ~10 µs settle
    }

    /// Re-send the init sequence using raw writes (no retry) to avoid recursion.
    fn reinit_raw(&mut self) {
        let cmds: &[&[u8]] = &[
            &[CTRL_CMD, DISPLAY_OFF],
            &[CTRL_CMD, SET_LOW_COL | 0x0],
            &[CTRL_CMD, SET_HIGH_COL | 0x0],
            &[CTRL_CMD, SET_START_LINE | 0x0],
            &[CTRL_CMD, 0x2E],
            &[CTRL_CMD, SET_CONTRAST, 0x32],
            &[CTRL_CMD, SET_BRIGHTNESS, 0x10],
            &[CTRL_CMD, SEG_REMAP | 0x01],
            &[CTRL_CMD, NORMAL_DISPLAY],
            &[CTRL_CMD, SET_MULTIPLEX, 0x3F],
            &[CTRL_CMD, MASTER_CONFIG, 0x8E],
            &[CTRL_CMD, COM_SCAN_DEC],
            &[CTRL_CMD, SET_DISPLAY_OFFSET, 0x40],
            &[CTRL_CMD, SET_CLOCK_DIV, 0xF0],
            &[CTRL_CMD, SET_AREA_COLOR, 0x05],
            &[CTRL_CMD, SET_PRECHARGE, 0xF1],
            &[CTRL_CMD, SET_COM_PINS, 0x12],
            &[CTRL_CMD, SET_LUT, 0x3F, 0x3F, 0x3F, 0x3F],
            &[CTRL_CMD, DISPLAY_ON],
            &[CTRL_CMD, SET_CONTRAST, 0x2F],
        ];
        for cmd in cmds {
            let _ = self.i2c.write(self.addr, cmd);
            cortex_m::asm::delay(500);
        }
    }
}

/// Standard 5×8 bitmap font for printable ASCII (0x20 ' ' through 0x7E '~').
///
/// 96 entries × 5 bytes each = 480 bytes.  Entry 95 (index after '~') is a
/// solid-block sentinel used for non-printable characters.
///
/// Each character is 5 bytes (one per column, left-to-right).
/// Within each byte, bit 0 = top pixel row, bit 7 = bottom pixel row.
#[rustfmt::skip]
const FONT_5X8: [u8; 480] = [
    // 0x20 ' '
    0x00, 0x00, 0x00, 0x00, 0x00,
    // 0x21 '!'
    0x00, 0x00, 0x5F, 0x00, 0x00,
    // 0x22 '"'
    0x00, 0x07, 0x00, 0x07, 0x00,
    // 0x23 '#'
    0x14, 0x7F, 0x14, 0x7F, 0x14,
    // 0x24 '$'
    0x24, 0x2A, 0x7F, 0x2A, 0x12,
    // 0x25 '%'
    0x23, 0x13, 0x08, 0x64, 0x62,
    // 0x26 '&'
    0x36, 0x49, 0x55, 0x22, 0x50,
    // 0x27 '''
    0x00, 0x05, 0x03, 0x00, 0x00,
    // 0x28 '('
    0x00, 0x1C, 0x22, 0x41, 0x00,
    // 0x29 ')'
    0x00, 0x41, 0x22, 0x1C, 0x00,
    // 0x2A '*'
    0x14, 0x08, 0x3E, 0x08, 0x14,
    // 0x2B '+'
    0x08, 0x08, 0x3E, 0x08, 0x08,
    // 0x2C ','
    0x00, 0x50, 0x30, 0x00, 0x00,
    // 0x2D '-'
    0x08, 0x08, 0x08, 0x08, 0x08,
    // 0x2E '.'
    0x00, 0x60, 0x60, 0x00, 0x00,
    // 0x2F '/'
    0x20, 0x10, 0x08, 0x04, 0x02,
    // 0x30 '0'
    0x3E, 0x51, 0x49, 0x45, 0x3E,
    // 0x31 '1'
    0x00, 0x42, 0x7F, 0x40, 0x00,
    // 0x32 '2'
    0x42, 0x61, 0x51, 0x49, 0x46,
    // 0x33 '3'
    0x21, 0x41, 0x45, 0x4B, 0x31,
    // 0x34 '4'
    0x18, 0x14, 0x12, 0x7F, 0x10,
    // 0x35 '5'
    0x27, 0x45, 0x45, 0x45, 0x39,
    // 0x36 '6'
    0x3C, 0x4A, 0x49, 0x49, 0x30,
    // 0x37 '7'
    0x01, 0x71, 0x09, 0x05, 0x03,
    // 0x38 '8'
    0x36, 0x49, 0x49, 0x49, 0x36,
    // 0x39 '9'
    0x06, 0x49, 0x49, 0x29, 0x1E,
    // 0x3A ':'
    0x00, 0x36, 0x36, 0x00, 0x00,
    // 0x3B ';'
    0x00, 0x56, 0x36, 0x00, 0x00,
    // 0x3C '<'
    0x08, 0x14, 0x22, 0x41, 0x00,
    // 0x3D '='
    0x14, 0x14, 0x14, 0x14, 0x14,
    // 0x3E '>'
    0x00, 0x41, 0x22, 0x14, 0x08,
    // 0x3F '?'
    0x02, 0x01, 0x51, 0x09, 0x06,
    // 0x40 '@'
    0x32, 0x49, 0x79, 0x41, 0x3E,
    // 0x41 'A'
    0x7E, 0x11, 0x11, 0x11, 0x7E,
    // 0x42 'B'
    0x7F, 0x49, 0x49, 0x49, 0x36,
    // 0x43 'C'
    0x3E, 0x41, 0x41, 0x41, 0x22,
    // 0x44 'D'
    0x7F, 0x41, 0x41, 0x22, 0x1C,
    // 0x45 'E'
    0x7F, 0x49, 0x49, 0x49, 0x41,
    // 0x46 'F'
    0x7F, 0x09, 0x09, 0x09, 0x01,
    // 0x47 'G'
    0x3E, 0x41, 0x49, 0x49, 0x7A,
    // 0x48 'H'
    0x7F, 0x08, 0x08, 0x08, 0x7F,
    // 0x49 'I'
    0x00, 0x41, 0x7F, 0x41, 0x00,
    // 0x4A 'J'
    0x20, 0x40, 0x41, 0x3F, 0x01,
    // 0x4B 'K'
    0x7F, 0x08, 0x14, 0x22, 0x41,
    // 0x4C 'L'
    0x7F, 0x40, 0x40, 0x40, 0x40,
    // 0x4D 'M'
    0x7F, 0x02, 0x0C, 0x02, 0x7F,
    // 0x4E 'N'
    0x7F, 0x04, 0x08, 0x10, 0x7F,
    // 0x4F 'O'
    0x3E, 0x41, 0x41, 0x41, 0x3E,
    // 0x50 'P'
    0x7F, 0x09, 0x09, 0x09, 0x06,
    // 0x51 'Q'
    0x3E, 0x41, 0x51, 0x21, 0x5E,
    // 0x52 'R'
    0x7F, 0x09, 0x19, 0x29, 0x46,
    // 0x53 'S'
    0x46, 0x49, 0x49, 0x49, 0x31,
    // 0x54 'T'
    0x01, 0x01, 0x7F, 0x01, 0x01,
    // 0x55 'U'
    0x3F, 0x40, 0x40, 0x40, 0x3F,
    // 0x56 'V'
    0x1F, 0x20, 0x40, 0x20, 0x1F,
    // 0x57 'W'
    0x3F, 0x40, 0x38, 0x40, 0x3F,
    // 0x58 'X'
    0x63, 0x14, 0x08, 0x14, 0x63,
    // 0x59 'Y'
    0x07, 0x08, 0x70, 0x08, 0x07,
    // 0x5A 'Z'
    0x61, 0x51, 0x49, 0x45, 0x43,
    // 0x5B '['
    0x00, 0x7F, 0x41, 0x41, 0x00,
    // 0x5C '\'
    0x02, 0x04, 0x08, 0x10, 0x20,
    // 0x5D ']'
    0x00, 0x41, 0x41, 0x7F, 0x00,
    // 0x5E '^'
    0x04, 0x02, 0x01, 0x02, 0x04,
    // 0x5F '_'
    0x40, 0x40, 0x40, 0x40, 0x40,
    // 0x60 '`'
    0x00, 0x01, 0x02, 0x04, 0x00,
    // 0x61 'a'
    0x20, 0x54, 0x54, 0x54, 0x78,
    // 0x62 'b'
    0x7F, 0x48, 0x44, 0x44, 0x38,
    // 0x63 'c'
    0x38, 0x44, 0x44, 0x44, 0x20,
    // 0x64 'd'
    0x38, 0x44, 0x44, 0x48, 0x7F,
    // 0x65 'e'
    0x38, 0x54, 0x54, 0x54, 0x18,
    // 0x66 'f'
    0x08, 0x7E, 0x09, 0x01, 0x02,
    // 0x67 'g'
    0x0C, 0x52, 0x52, 0x52, 0x3E,
    // 0x68 'h'
    0x7F, 0x08, 0x04, 0x04, 0x78,
    // 0x69 'i'
    0x00, 0x44, 0x7D, 0x40, 0x00,
    // 0x6A 'j'
    0x20, 0x40, 0x44, 0x3D, 0x00,
    // 0x6B 'k'
    0x7F, 0x10, 0x28, 0x44, 0x00,
    // 0x6C 'l'
    0x00, 0x41, 0x7F, 0x40, 0x00,
    // 0x6D 'm'
    0x7C, 0x04, 0x18, 0x04, 0x78,
    // 0x6E 'n'
    0x7C, 0x08, 0x04, 0x04, 0x78,
    // 0x6F 'o'
    0x38, 0x44, 0x44, 0x44, 0x38,
    // 0x70 'p'
    0x7C, 0x14, 0x14, 0x14, 0x08,
    // 0x71 'q'
    0x08, 0x14, 0x14, 0x18, 0x7C,
    // 0x72 'r'
    0x7C, 0x08, 0x04, 0x04, 0x08,
    // 0x73 's'
    0x48, 0x54, 0x54, 0x54, 0x20,
    // 0x74 't'
    0x04, 0x3F, 0x44, 0x40, 0x20,
    // 0x75 'u'
    0x3C, 0x40, 0x40, 0x20, 0x7C,
    // 0x76 'v'
    0x1C, 0x20, 0x40, 0x20, 0x1C,
    // 0x77 'w'
    0x3C, 0x40, 0x30, 0x40, 0x3C,
    // 0x78 'x'
    0x44, 0x28, 0x10, 0x28, 0x44,
    // 0x79 'y'
    0x0C, 0x50, 0x50, 0x50, 0x3C,
    // 0x7A 'z'
    0x44, 0x64, 0x54, 0x4C, 0x44,
    // 0x7B '{'
    0x00, 0x08, 0x36, 0x41, 0x00,
    // 0x7C '|'
    0x00, 0x00, 0x7F, 0x00, 0x00,
    // 0x7D '}'
    0x00, 0x41, 0x36, 0x08, 0x00,
    // 0x7E '~'
    0x10, 0x08, 0x08, 0x10, 0x10,
    // Sentinel: solid block for non-printable chars
    0x7F, 0x7F, 0x7F, 0x7F, 0x7F,
];
