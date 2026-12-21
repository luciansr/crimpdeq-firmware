//! The external WS2812-family LED on D6, as one [`RgbTarget`].
//!
//! PWM0 streams a complete frame by EasyDMA, so the 800 kHz waveform does not
//! depend on executor latency. The wire format and its polarity assertions live
//! in [`crate::ws2812`], shared with the `led-self-test` bench binary so both
//! drive the same encoder — a diagnostic built on a second implementation can
//! pass while the firmware's path is broken, which is exactly how `ISSUES.md` §6
//! survived as long as it did.

use crimpdeq_core::{
    platform::RgbTarget,
    status::{FRAMES_PER_SECOND, Glow, Rgb},
};
use defmt::warn;
use embassy_nrf::{
    Peri,
    gpio::Pin,
    peripherals,
    pwm::{SequenceConfig, SequencePwm, SingleSequenceMode, SingleSequencer},
};
use embassy_time::Timer;

use crate::ws2812::{self, FRAME_LEN, RESET_WORD};

/// How often this light wants a frame.
pub const REFRESH_HZ: u32 = FRAMES_PER_SECOND;

/// Overall brightness cap for the external LED, out of 255.
///
/// **This light's own, and deliberately not shared.** An addressable LED at full
/// white draws more than the rest of the board put together; at this setting a
/// single WS2812-family part sits around 2 mA on top of its ~1 mA quiescent
/// draw, instead of the ~60 mA it can reach. The onboard RGB is resistor-limited
/// and has no such problem, which is why it now carries a separate number —
/// sharing one meant this cap dimmed the *only* indicator on a board with no
/// WS2812 fitted.
pub const BRIGHTNESS: u8 = 24;

/// The external addressable LED.
pub struct Ws2812Light<'d> {
    pwm: SequencePwm<'d>,
    frame: [u16; FRAME_LEN],
}

impl<'d> Ws2812Light<'d> {
    /// Claim PWM0 and the data pin.
    pub fn new(pwm: Peri<'d, peripherals::PWM0>, data: Peri<'d, impl Pin>) -> Self {
        let pwm = SequencePwm::new_1ch(pwm, data, ws2812::pwm_config())
            .expect("status LED PWM initialization failed");
        Self {
            pwm,
            frame: [RESET_WORD; FRAME_LEN],
        }
    }

    async fn transmit(&mut self, colour: Rgb) {
        ws2812::encode(&mut self.frame, colour);

        let sequencer = SingleSequencer::new(&mut self.pwm, &self.frame, SequenceConfig::default());
        if let Err(error) = sequencer.start(SingleSequenceMode::Times(1)) {
            warn!("Status LED transmit failed: {:?}", error);
            return;
        }

        // Keep the RAM buffer borrowed until EasyDMA has consumed it, then stop
        // PWM with the output already latched low.
        Timer::after_micros(ws2812::LATCH_US).await;
        sequencer.stop();
    }
}

impl RgbTarget for Ws2812Light<'_> {
    /// One cap for flashes and steady colours alike: it limits this part's
    /// current, which a short flash does not excuse.
    async fn show(&mut self, colour: Rgb, _glow: Glow) {
        self.transmit(colour.scaled(BRIGHTNESS)).await;
    }

    async fn off(&mut self) {
        self.transmit(Rgb::OFF).await;
    }

    fn refresh_hz(&self) -> u32 {
        REFRESH_HZ
    }
}
