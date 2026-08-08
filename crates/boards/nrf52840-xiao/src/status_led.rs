//! Status LEDs: an external WS2812-family LED on D6 and the XIAO's built-in RGB LED.
//!
//! Nordic PWM0 streams a complete EasyDMA sequence, so the 800 kHz waveform is
//! independent of executor latency. The colour model remains in
//! `crimpdeq_core::status`.

use crimpdeq_core::status::{DEFAULT_BRIGHTNESS, DeviceStatus, PHASE_STEPS, Rgb, TEST_MODE_COLOR};
use defmt::warn;
use embassy_nrf::{
    Peri,
    gpio::Pin,
    peripherals,
    pwm::{
        DutyCycle,
        SequenceConfig,
        SequencePwm,
        SimpleConfig,
        SimplePwm,
        SingleSequenceMode,
        SingleSequencer,
    },
};
use embassy_time::Timer;

use crate::ws2812::{self, FRAME_LEN, RESET_WORD};

/// How often the LED animation is refreshed.
pub const REFRESH_HZ: u32 = 30;

/// Driver for both RGB indicators.
pub struct StatusLed<'d> {
    external: SequencePwm<'d>,
    onboard: SimplePwm<'d>,
    frame: [u16; FRAME_LEN],
    brightness: u8,
    phase: u16,
    test_mode: bool,
}

impl<'d> StatusLed<'d> {
    pub fn new(
        external_pwm: Peri<'d, peripherals::PWM0>,
        external_data: Peri<'d, impl Pin>,
        onboard_pwm: Peri<'d, peripherals::PWM1>,
        onboard_red: Peri<'d, impl Pin>,
        onboard_green: Peri<'d, impl Pin>,
        onboard_blue: Peri<'d, impl Pin>,
        test_mode: bool,
    ) -> Self {
        let config = ws2812::pwm_config();

        // The onboard channels are ordinary PWM, not a one-wire waveform: an
        // 8-bit top value makes a colour component its own duty value.
        let mut onboard_config = SimpleConfig::default();
        onboard_config.max_duty = u8::MAX as u16;

        let external = SequencePwm::new_1ch(external_pwm, external_data, config)
            .expect("status LED PWM initialization failed");
        let onboard = SimplePwm::new_3ch(
            onboard_pwm,
            onboard_red,
            onboard_green,
            onboard_blue,
            &onboard_config,
        );

        let mut leds = Self {
            external,
            onboard,
            frame: [RESET_WORD; FRAME_LEN],
            brightness: DEFAULT_BRIGHTNESS,
            phase: 0,
            test_mode,
        };
        leds.write_onboard(Rgb::OFF);
        leds
    }

    pub fn set_brightness(&mut self, brightness: u8) {
        self.brightness = brightness;
    }

    pub async fn update(&mut self, status: DeviceStatus) {
        let colour = self.colour_for(status).scaled(self.brightness);
        self.phase = self.phase.wrapping_add(1) % PHASE_STEPS;
        self.write_onboard(colour);
        self.show_external(colour).await;
    }

    fn colour_for(&self, status: DeviceStatus) -> Rgb {
        if !self.test_mode {
            return status.color(self.phase);
        }
        if self.phase.is_multiple_of(8) {
            TEST_MODE_COLOR
        } else {
            status.color(self.phase)
        }
    }

    async fn show_external(&mut self, colour: Rgb) {
        self.encode(colour);

        let sequencer =
            SingleSequencer::new(&mut self.external, &self.frame, SequenceConfig::default());
        if let Err(error) = sequencer.start(SingleSequenceMode::Times(1)) {
            warn!("Status LED transmit failed: {:?}", error);
            return;
        }

        // Keep the RAM buffer borrowed until EasyDMA has consumed it, then stop
        // PWM with the output already latched low.
        Timer::after_micros(ws2812::LATCH_US).await;
        sequencer.stop();
    }

    pub async fn off(&mut self) {
        self.write_onboard(Rgb::OFF);
        self.show_external(Rgb::OFF).await;
    }

    fn write_onboard(&mut self, colour: Rgb) {
        // The XIAO's built-in LED channels are active-low, so a channel is lit
        // for the part of the period its pin is *low*.
        //
        // `DutyCycle::normal(v)` is high while the counter is at or **above**
        // `v`, so it is low for exactly `v` of the period's 255 ticks — which
        // makes the value the brightness directly, with the active-low
        // inversion already accounted for.
        //
        // This used to pre-invert (`255 - colour`) and then hand that to
        // `normal`, which inverts again: full red drove the red channel *off*
        // and black drove all three fully on. Same root cause as the external
        // LED — `normal` is named for the counter, not for the waveform — but
        // it presented differently, as complementary colours rather than as no
        // colours, so it read as a colour-model problem rather than a polarity
        // one. See `ws2812::INVERTED`.
        self.onboard.set_duty(0, DutyCycle::normal(colour.r as u16));
        self.onboard.set_duty(1, DutyCycle::normal(colour.g as u16));
        self.onboard.set_duty(2, DutyCycle::normal(colour.b as u16));
    }

    /// Encode one LED in its GRB, most-significant-bit-first wire order.
    fn encode(&mut self, colour: Rgb) {
        ws2812::encode(&mut self.frame, colour);
    }
}
