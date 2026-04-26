//! SSD1305 128×32 OLED display template for the Teensy 4.1.
//!
//! Connects via Wire2 (LPI2C4, pins 24=SCL / 25=SDA) with a
//! hardware reset on pin 28. Runs a character-cycling demo.

#![no_std]
#![no_main]

mod ssd1305;

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use board::t41 as my_board;
    use bsp::board;
    use imxrt_log as logging;
    use rtic_monotonics::systick::{Systick, *};
    use teensy4_bsp as bsp;

    /// Wire2 I2C type (LPI2C4, pins 24/25).
    type Lpi2c4 = bsp::hal::lpi2c::Lpi2c<
        bsp::hal::lpi2c::Pins<bsp::pins::common::P24, bsp::pins::common::P25>,
        4,
    >;
    /// Display reset pin type (pin 28 = GPIO3_IO18).
    type DisplayRst = bsp::hal::gpio::Output<bsp::pins::common::P28>;

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        led: board::Led,
        poller: logging::Poller,
        display: crate::ssd1305::Ssd1305<Lpi2c4, DisplayRst>,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources {
            mut gpio2,
            mut gpio3,
            mut pins,
            usb,
            mut ccm,
            ..
        } = my_board(cx.device);

        let poller = logging::log::usbd(usb, logging::Interrupts::Enabled).unwrap();
        let led = board::led(&mut gpio2, pins.p13);

        // Configure I2C pads: open-drain with pull-ups
        {
            use bsp::hal::iomuxc::{
                configure, Config, DriveStrength, OpenDrain, PullKeeper, Speed,
            };
            let i2c_pad = Config::zero()
                .set_open_drain(OpenDrain::Enabled)
                .set_pull_keeper(Some(PullKeeper::Pullup22k))
                .set_drive_strength(DriveStrength::R0_2)
                .set_speed(Speed::Max);
            configure(&mut pins.p24, i2c_pad);
            configure(&mut pins.p25, i2c_pad);
        }
        bsp::hal::ccm::clock_gate::lpi2c::<4>().set(&mut ccm, bsp::hal::ccm::clock_gate::ON);
        let lpi2c4 = unsafe { bsp::ral::lpi2c::LPI2C4::instance() };
        let i2c = board::lpi2c(lpi2c4, pins.p24, pins.p25, board::Lpi2cClockSpeed::MHz1);

        // Reset pin (pin 28) — start HIGH (not in reset)
        let rst = gpio3.output(pins.p28);
        rst.set();

        let display = crate::ssd1305::Ssd1305::new(i2c, rst);

        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
        );

        display_demo::spawn().unwrap();

        (Shared {}, Local { led, poller, display })
    }

    /// Init the display with retries, then run a character-cycling demo.
    #[task(local = [led, display])]
    async fn display_demo(cx: display_demo::Context) {
        use bsp::hal::lpi2c::ControllerStatus;

        let display = cx.local.display;

        Systick::delay(100.millis()).await;

        // Retry init up to 20 times with bus recovery
        for attempt in 1..=20u32 {
            let i2c = display.i2c_mut();
            i2c.set_controller_enable(false);
            cortex_m::asm::delay(10_000);
            i2c.clear_fifo();
            i2c.clear_controller_status(ControllerStatus::all());
            i2c.set_controller_enable(true);

            Systick::delay(50.millis()).await;

            match display.init() {
                Ok(()) => {
                    log::info!("SSD1305 init OK (attempt {})", attempt);
                    break;
                }
                Err(e) => {
                    log::warn!("SSD1305 init attempt {} failed: {:?}", attempt, e);
                    if attempt == 20 {
                        log::error!("SSD1305 init failed after 20 attempts");
                        return;
                    }
                }
            }

            Systick::delay(500.millis()).await;
        }

        log::info!("Running display demo");

        let w: i16 = 128;
        let h: i16 = 32;

        loop {
            // ── 1. Welcome text ──────────────────────────────────
            display.clear();
            display.draw_str(1, 0, "SSD1305 128x32", true);
            display.draw_str(1, 8, "Teensy 4.1 Demo", true);
            display.draw_str(1, 20, "I2C @ 0x3C", true);
            display.display().ok();
            Systick::delay(3000.millis()).await;

            // ── 2. Font showcase — all printable ASCII ─────────
            // 84 chars (4 rows × 21 cols at 6px each) — dropped space and
            // 10 less common symbols to fit one screen
            {
                let chars: &[u8; 84] = b"!\"#$%&'()*+,-./0123456789:<=>?ABCDEFGHIJKLMNOPQRSTUVWXYZ[]abcdefghijklmnopqrstuvwxyz";

                display.clear();
                for (i, &ch) in chars.iter().enumerate() {
                    let col = (i % 21) as i16;
                    let row = (i / 21) as i16;
                    display.draw_char(col * 6, row * 8, ch, true);
                }
                display.display().ok();
                Systick::delay(3000.millis()).await;
            }

            // ── 3. Scaled text ───────────────────────────────────
            display.clear();
            display.draw_str_scaled(0, 0, "BIG", true, 2);
            display.draw_str_scaled(38, 0, "txt", true, 2);
            display.draw_str(0, 17, "normal + scaled mix", true);
            display.display().ok();
            Systick::delay(2500.millis()).await;

            // ── 4. Lines ─────────────────────────────────────────
            display.clear();
            display.draw_str(0, 0, "Lines:", true);
            // Fan of lines from bottom-left
            for i in (0..w).step_by(12) {
                display.draw_line(0, h - 1, i, 8, true);
            }
            display.display().ok();
            Systick::delay(2500.millis()).await;

            // ── 5. Rectangles ────────────────────────────────────
            display.clear();
            display.draw_str(0, 0, "Rectangles:", true);
            display.draw_rect(0, 10, 30, 20, true);
            display.fill_rect(34, 10, 30, 20, true);
            display.draw_round_rect(68, 10, 30, 20, 5, true);
            display.fill_round_rect(102, 10, 24, 20, 5, true);
            display.display().ok();
            Systick::delay(2500.millis()).await;

            // ── 6. Circles ───────────────────────────────────────
            display.clear();
            display.draw_str(0, 0, "Circles:", true);
            display.draw_circle(20, 20, 10, true);
            display.fill_circle(50, 20, 10, true);
            display.draw_circle(80, 20, 10, true);
            display.draw_circle(80, 20, 7, true);
            display.draw_circle(80, 20, 4, true);
            display.fill_circle(110, 20, 10, true);
            // Cut out a smaller circle to make a ring
            display.fill_circle(110, 20, 6, false);
            display.display().ok();
            Systick::delay(2500.millis()).await;

            // ── 7. Ellipses ──────────────────────────────────────
            display.clear();
            display.draw_str(0, 0, "Ellipses:", true);
            display.draw_ellipse(30, 20, 25, 10, true);
            display.fill_ellipse(90, 20, 25, 10, true);
            display.display().ok();
            Systick::delay(2500.millis()).await;

            // ── 8. Triangles ─────────────────────────────────────
            display.clear();
            display.draw_str(0, 0, "Triangles:", true);
            display.draw_triangle(5, 30, 30, 10, 55, 30, true);
            display.fill_triangle(65, 30, 90, 10, 115, 30, true);
            display.display().ok();
            Systick::delay(2500.millis()).await;

            cx.local.led.toggle();
        }
    }

    #[task(binds = USB_OTG1, local = [poller])]
    fn log_over_usb(cx: log_over_usb::Context) {
        cx.local.poller.poll();
    }
}
