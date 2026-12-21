//! The XIAO's built-in RGB LED, as one [`RgbTarget`].
//!
//! Three active-low channels on PWM1: red P0.26, green P0.30, blue P0.06.
//! Ordinary PWM, not a one-wire waveform — an 8-bit top value makes a colour
//! component its own duty value.

use crimpdeq_core::{
    platform::RgbTarget,
    status::{FRAMES_PER_SECOND, Glow, Rgb},
};
use embassy_nrf::{
    Peri,
    gpio::{Level, Pin},
    pac,
    peripherals,
    pwm::{DutyCycle, Prescaler, SimpleConfig, SimplePwm},
};

/// How often this light wants a frame.
pub const REFRESH_HZ: u32 = FRAMES_PER_SECOND;

/// Brightness of a brief flash, out of 255.
///
/// Full, because a flash is lit for a tenth of the time: brightness here buys
/// visibility for microamps. It is what makes the status readable in daylight.
pub const FLASH_BRIGHTNESS: u8 = 255;

/// Brightness of a colour that stays lit, out of 255.
///
/// Low, because this one is a standing cost for as long as a run lasts. An
/// unloaded run is dimmed again by the colour model, so going much lower would
/// make it hard to see at all.
///
/// **Separate from the external LED's cap, which is the point.** That cap exists
/// because an addressable LED at full white draws tens of milliamps; these
/// channels are resistor-limited on the module and draw a small, fixed current
/// per channel, so there is nothing here to protect against.
///
/// They shared one number until this split, so the WS2812's ~2 mA budget dimmed
/// the built-in LED to under a tenth of its range — on a production board with
/// no external LED fitted, that is the *only* indicator, dimmed for the sake of
/// a part that is not present.
pub const STEADY_BRIGHTNESS: u8 = 64;

/// Polls of `EVENTS_STOPPED` before giving up on a clean stop.
///
/// The PWM stops at the end of its 16 us period, about a thousand CPU cycles, so
/// this is a generous bound on something that always happens.
const STOP_POLLS: usize = 4_000;

/// The XIAO's built-in RGB LED.
pub struct OnboardRgbLight<'d> {
    pwm: SimplePwm<'d>,
}

impl<'d> OnboardRgbLight<'d> {
    /// Claim PWM1 and the three channel pins.
    pub fn new(
        pwm: Peri<'d, peripherals::PWM1>,
        red: Peri<'d, impl Pin>,
        green: Peri<'d, impl Pin>,
        blue: Peri<'d, impl Pin>,
    ) -> Self {
        let mut config = SimpleConfig::default();
        config.max_duty = u8::MAX as u16;
        // 16 MHz, not the 1 MHz embassy defaults to. With a 255-tick period that
        // is a 15.9 us PWM period instead of 255 us, and the period is what
        // every duty update waits out — see `write`. Well above any flicker
        // threshold either way; the only thing this changes is how long the CPU
        // is held.
        config.prescaler = Prescaler::Div1;
        // The level the pins fall back to while the PWM is off between flashes.
        // Active low, so embassy's default of `Low` would light all three.
        config.ch0_idle_level = Level::High;
        config.ch1_idle_level = Level::High;
        config.ch2_idle_level = Level::High;
        let pwm = SimplePwm::new_3ch(pwm, red, green, blue, &config);
        let mut light = Self { pwm };
        light.write(Rgb::OFF);
        light
    }

    /// Stop the PWM and hand the pins back to the GPIO, which holds them dark.
    ///
    /// A running PWM keeps the 16 MHz clock on even at zero duty, so between
    /// flashes it is switched off rather than set to black.
    fn stop(&mut self) {
        // This light owns PWM1 for as long as it exists, so reaching past the
        // driver is safe. The driver has no stop of its own, only `disable`.
        let regs = pac::PWM1;
        regs.events_stopped().write_value(0);
        regs.tasks_stop().write_value(1);
        for _ in 0..STOP_POLLS {
            if regs.events_stopped().read() != 0 {
                break;
            }
        }
        self.pwm.disable();
    }

    /// Drive the three channels.
    ///
    /// The XIAO's built-in LED channels are active-low, so a channel is lit for
    /// the part of the period its pin is *low*.
    ///
    /// `DutyCycle::normal(v)` is high while the counter is at or **above** `v`,
    /// so it is low for exactly `v` of the period's 255 ticks — which makes the
    /// value the brightness directly, with the active-low inversion already
    /// accounted for.
    ///
    /// This used to pre-invert (`255 - colour`) and then hand that to `normal`,
    /// which inverts again: full red drove the red channel *off* and black drove
    /// all three fully on. Same root cause as the external LED — `normal` is
    /// named for the counter, not for the waveform — but it presented as
    /// complementary colours rather than as no colours, so it read as a
    /// colour-model problem rather than a polarity one. See `ws2812::INVERTED`.
    ///
    /// # One transfer, not three
    ///
    /// `set_duty` ends in `while events_seqend == 0 {}` — a genuine busy-wait,
    /// in thread mode, for a DMA sequence that loads at the end of a PWM period.
    /// Three of them at the old `Div16` prescaler was **~765 µs of spinning per
    /// frame**, thirty times a second: about 2% of all CPU, in a firmware whose
    /// own history (`ISSUES.md` §3) is a cooperative executor being starved by
    /// code that never yielded.
    ///
    /// `set_all_duties` is one DMA transfer and one wait, and `Div1` makes that
    /// wait 15.9 µs instead of 255 µs — together roughly fifty times less. The
    /// fourth channel has no pin (`new_3ch`), so its value goes nowhere.
    fn write(&mut self, colour: Rgb) {
        if colour == Rgb::OFF {
            if self.pwm.is_enabled() {
                self.stop();
            }
            return;
        }
        // Enabled before the transfer, not after: `set_all_duties` only waits for
        // the sequence to load when the peripheral is on.
        self.pwm.enable();
        self.pwm.set_all_duties([
            DutyCycle::normal(colour.r as u16),
            DutyCycle::normal(colour.g as u16),
            DutyCycle::normal(colour.b as u16),
            DutyCycle::normal(0),
        ]);
    }
}

impl RgbTarget for OnboardRgbLight<'_> {
    async fn show(&mut self, colour: Rgb, glow: Glow) {
        self.write(colour.scaled(match glow {
            Glow::Flash => FLASH_BRIGHTNESS,
            Glow::Steady => STEADY_BRIGHTNESS,
        }));
    }

    async fn off(&mut self) {
        self.write(Rgb::OFF);
    }

    fn refresh_hz(&self) -> u32 {
        REFRESH_HZ
    }
}
