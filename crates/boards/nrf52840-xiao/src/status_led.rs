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
        Config,
        DutyCycle,
        Prescaler,
        SequenceConfig,
        SequenceLoad,
        SequencePwm,
        SimpleConfig,
        SimplePwm,
        SingleSequenceMode,
        SingleSequencer,
    },
};
use embassy_time::Timer;

/// How often the LED animation is refreshed.
pub const REFRESH_HZ: u32 = 30;

/// WS2812 bit period at 800 kHz, in 16 MHz PWM ticks.
const BIT_TICKS: u16 = 20;
/// Logic-zero high time: 6 / 16 MHz = 375 ns.
const ZERO_HIGH_TICKS: u16 = 6;
/// Logic-one high time: 13 / 16 MHz = 812.5 ns.
const ONE_HIGH_TICKS: u16 = 13;
/// Low periods after the data, providing an 80 us latch/reset interval.
const RESET_PERIODS: usize = 64;
const DATA_BITS: usize = 24;
const FRAME_LEN: usize = DATA_BITS + RESET_PERIODS;

/// A zero-width high pulse holds the line low for a complete PWM period and
/// leaves it low when PWM stops.
const RESET_WORD: u16 = 0;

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
        let mut config = Config::default();
        config.max_duty = BIT_TICKS;
        config.prescaler = Prescaler::Div1;
        config.sequence_load = SequenceLoad::Common;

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

        // 88 periods take 110 us. Keep the RAM buffer borrowed until EasyDMA
        // has consumed it, then stop PWM with the output already latched low.
        Timer::after_micros(150).await;
        sequencer.stop();
    }

    pub async fn off(&mut self) {
        self.write_onboard(Rgb::OFF);
        self.show_external(Rgb::OFF).await;
    }

    fn write_onboard(&mut self, colour: Rgb) {
        // The XIAO's built-in LED channels are active-low, while SimplePwm's
        // duty value is the high portion of the waveform. `DutyCycle::normal`
        // is the plain 15-bit value the driver used to take directly, so the
        // waveform is unchanged — only the type is.
        self.onboard
            .set_duty(0, DutyCycle::normal(u8::MAX as u16 - colour.r as u16));
        self.onboard
            .set_duty(1, DutyCycle::normal(u8::MAX as u16 - colour.g as u16));
        self.onboard
            .set_duty(2, DutyCycle::normal(u8::MAX as u16 - colour.b as u16));
    }

    /// Encode one LED in its GRB, most-significant-bit-first wire order.
    fn encode(&mut self, colour: Rgb) {
        let bits = ((colour.g as u32) << 16) | ((colour.r as u32) << 8) | colour.b as u32;
        for index in 0..DATA_BITS {
            let mask = 1 << (DATA_BITS - 1 - index);
            self.frame[index] = if bits & mask == 0 {
                ZERO_HIGH_TICKS
            } else {
                ONE_HIGH_TICKS
            };
        }
        self.frame[DATA_BITS..].fill(RESET_WORD);
    }
}
