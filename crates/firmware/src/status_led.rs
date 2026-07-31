//! Addressable status LED, driven from the RMT peripheral.
//!
//! WS2812-family LEDs encode each bit as a pulse whose *width* carries the
//! value, with sub-microsecond tolerances. Bit-banging that from an embassy task
//! is not possible — the executor can preempt between pulses — so the RMT
//! peripheral clocks the whole 24-bit frame out in hardware from a pre-built
//! pulse list and the task only has to hand it the bytes.
//!
//! # Why not a smart-LED crate
//!
//! Espressif's `esp-hal-smartled` 0.17 requires `esp-hal = "~1.0"`, which
//! excludes the 1.1.1 this firmware pins, so it does not build here. A community
//! fork (`esp-hal-smartled2`) does support 1.1, but the encoding below is about
//! forty lines and lets the idle level and brightness cap be set directly, so it
//! is not worth taking a third-party dependency into firmware for.
//!
//! The colour model itself lives in [`crimpdeq_core::status`], where it is
//! host-tested.

use crimpdeq_core::status::{DEFAULT_BRIGHTNESS, DeviceStatus, PHASE_STEPS, Rgb, TEST_MODE_COLOR};
use defmt::{debug, warn};
use esp_hal::{
    Async,
    gpio::{Level, interconnect::PeripheralOutput},
    peripherals::RMT,
    rmt::{Channel, PulseCode, Rmt, Tx, TxChannelConfig, TxChannelCreator},
    time::Rate,
};

/// RMT source clock. At 80 MHz with no divider one tick is 12.5 ns, which
/// resolves every WS2812 interval to well inside its tolerance.
const RMT_CLOCK: Rate = Rate::from_mhz(80);
/// Nanoseconds per RMT tick at [`RMT_CLOCK`] with `clk_divider = 1`.
const NS_PER_TICK: u16 = 1000 / (RMT_CLOCK.as_mhz() as u16);

/// Convert a duration in nanoseconds to RMT ticks.
const fn ticks(nanoseconds: u16) -> u16 {
    nanoseconds / NS_PER_TICK
}

// WS2812B bit timings. The parts are tolerant to about +/-150 ns, and these sit
// mid-band, so they also work for the SK6812 and WS2812C variants that are
// happier at a 3.3 V supply.
/// High time for a zero bit: 400 ns.
const T0H: u16 = ticks(400);
/// Low time for a zero bit: 850 ns.
const T0L: u16 = ticks(850);
/// High time for a one bit: 800 ns.
const T1H: u16 = ticks(800);
/// Low time for a one bit: 450 ns.
const T1L: u16 = ticks(450);

/// Bits in one LED's colour data.
const BITS_PER_LED: usize = 24;
/// Pulse codes per frame: 24 data bits plus a terminating end marker.
const FRAME_LEN: usize = BITS_PER_LED + 1;

/// How often the LED is refreshed, in hertz.
///
/// Fast enough that a 1 Hz mocked sine reads as a smooth pulse, slow enough that
/// the RMT transfers are a rounding error in the power budget.
pub const REFRESH_HZ: u32 = 30;

/// Driver for a single addressable LED on an RMT transmit channel.
pub struct StatusLed<'d> {
    channel: Channel<'d, Async, Tx>,
    frame: [PulseCode; FRAME_LEN],
    brightness: u8,
    phase: u16,
    /// Set once test mode is confirmed, so the indicator can never present a
    /// mocked device as a real one.
    test_mode: bool,
}

impl<'d> StatusLed<'d> {
    /// Claim RMT channel 0 and drive `pin` as an LED data line.
    pub fn new(rmt: RMT<'d>, pin: impl PeripheralOutput<'d>, test_mode: bool) -> Option<Self> {
        let rmt = match Rmt::new(rmt, RMT_CLOCK) {
            Ok(rmt) => rmt.into_async(),
            Err(error) => {
                warn!("RMT init failed: {:?}", defmt::Debug2Format(&error));
                return None;
            }
        };

        // Idle low: the LED latches a frame only after the data line has been
        // low for >50 us, so the gap between refreshes is itself the latch.
        let config = TxChannelConfig::default()
            .with_clk_divider(1)
            .with_idle_output(true)
            .with_idle_output_level(Level::Low);

        let channel = match rmt.channel0.configure_tx(&config) {
            Ok(channel) => channel.with_pin(pin),
            Err(error) => {
                warn!(
                    "RMT channel config failed: {:?}",
                    defmt::Debug2Format(&error)
                );
                return None;
            }
        };

        debug!("Status LED ready ({} ns per RMT tick)", NS_PER_TICK);
        Some(Self {
            channel,
            frame: [PulseCode::end_marker(); FRAME_LEN],
            brightness: DEFAULT_BRIGHTNESS,
            phase: 0,
            test_mode,
        })
    }

    /// Override the overall brightness cap.
    pub fn set_brightness(&mut self, brightness: u8) {
        self.brightness = brightness;
    }

    /// Advance the animation and display the colour for `status`.
    pub async fn update(&mut self, status: DeviceStatus) {
        let colour = self.colour_for(status);
        self.phase = self.phase.wrapping_add(1) % PHASE_STEPS;
        self.show(colour).await;
    }

    /// Pick the colour for a status, folding in the test-mode indication.
    ///
    /// Test mode is an *overlay*, not a replacement: one magenta frame in every
    /// eight marks the device as mocked, and the other seven show the state it is
    /// actually in.
    ///
    /// This used to force every non-measuring state to solid magenta, which made
    /// the mock unmistakable but erased the distinction between advertising and
    /// connected — the two states you most need to tell apart when a link is
    /// flapping. A connection that drops and re-establishes repeatedly looked
    /// exactly like a device sitting idle. Now it reads as green flicking to blue.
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

    /// Send one colour to the LED.
    pub async fn show(&mut self, colour: Rgb) {
        let colour = colour.scaled(self.brightness);
        self.encode(colour);
        if let Err(error) = self.channel.transmit(&self.frame).await {
            warn!(
                "Status LED transmit failed: {:?}",
                defmt::Debug2Format(&error)
            );
        }
    }

    /// Turn the LED fully off and leave the data line idle low.
    ///
    /// Called before deep sleep. The LED's own controller still draws its
    /// quiescent current while VCC is connected — only cutting its supply
    /// removes that — but this at least stops it emitting.
    pub async fn off(&mut self) {
        self.encode(Rgb::OFF);
        if let Err(error) = self.channel.transmit(&self.frame).await {
            warn!(
                "Status LED blanking failed: {:?}",
                defmt::Debug2Format(&error)
            );
        }
    }

    /// Build the pulse list for one colour.
    ///
    /// WS2812 parts take **green first**, then red, then blue, each MSB first.
    fn encode(&mut self, colour: Rgb) {
        let bits = ((colour.g as u32) << 16) | ((colour.r as u32) << 8) | colour.b as u32;
        for index in 0..BITS_PER_LED {
            let set = bits & (1 << (BITS_PER_LED - 1 - index)) != 0;
            let (high, low) = if set { (T1H, T1L) } else { (T0H, T0L) };
            self.frame[index] = PulseCode::new(Level::High, high, Level::Low, low);
        }
        self.frame[BITS_PER_LED] = PulseCode::end_marker();
    }
}
