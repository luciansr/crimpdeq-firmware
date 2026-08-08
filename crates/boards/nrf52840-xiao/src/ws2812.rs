//! The WS2812 wire format, and the PWM configuration that produces it.
//!
//! Split out of [`crate::status_led`] so the bench diagnostic
//! (`src/bin/led_self_test.rs`) drives the *same* encoder and the *same* PWM
//! setup the firmware does. A diagnostic built on a second, parallel
//! implementation answers a question nobody asked: it can pass while the
//! firmware's path is broken, and fail while the firmware's path is fine.
//!
//! # The timing, against the datasheet
//!
//! Nordic's PWM base clock is 16 MHz, so [`Prescaler::Div1`] makes one tick
//! 62.5 ns. Every number below follows from that, and all four are inside the
//! WS2812B's ±150 ns windows:
//!
//! | Quantity | Ticks | Time | Datasheet |
//! | -------- | ----- | ---- | --------- |
//! | Bit period | 20 | 1.25 us | 1.25 us ±600 ns |
//! | Logic-zero high | 6 | 375 ns | 400 ns ±150 |
//! | Logic-one high | 13 | 812.5 ns | 800 ns ±150 |
//! | Latch (reset) | 64 periods | 80 us | > 50 us |
//!
//! The prescaler is the one to check first when the symptom is "random
//! colours": every duty value stays legal at the wrong prescaler, so nothing
//! errors — the bits are just the wrong length and the part resynchronises
//! wherever it happens to.
//!
//! PWM0 streams the whole frame by EasyDMA, so the 800 kHz waveform does not
//! depend on executor latency.

use crimpdeq_core::status::Rgb;
use embassy_nrf::pwm::{Config, Prescaler, SequenceLoad};

/// Bit period at 800 kHz, in 16 MHz PWM ticks.
pub const BIT_TICKS: u16 = 20;
/// Logic-zero high time: 6 / 16 MHz = 375 ns.
pub const ZERO_HIGH_TICKS: u16 = 6;
/// Logic-one high time: 13 / 16 MHz = 812.5 ns.
pub const ONE_HIGH_TICKS: u16 = 13;
/// Low periods after the data, providing an 80 us latch/reset interval.
pub const RESET_PERIODS: usize = 64;
/// Bits per LED: eight each of green, red and blue.
pub const DATA_BITS: usize = 24;
/// Words in one complete frame.
pub const FRAME_LEN: usize = DATA_BITS + RESET_PERIODS;

/// A zero-width high pulse holds the line low for a complete PWM period and
/// leaves it low when PWM stops.
pub const RESET_WORD: u16 = 0;

/// Microseconds to hold the RAM buffer borrowed while EasyDMA consumes it.
///
/// 88 periods take 110 us; the margin is so PWM is stopped with the output
/// already latched low rather than mid-frame.
pub const LATCH_US: u64 = 150;

/// The PWM configuration that makes a tick 62.5 ns and a period 1.25 us.
pub fn pwm_config() -> Config {
    let mut config = Config::default();
    config.max_duty = BIT_TICKS;
    config.prescaler = Prescaler::Div1;
    config.sequence_load = SequenceLoad::Common;
    config
}

/// Encode one LED into `frame`, in the part's **GRB** most-significant-bit-first
/// wire order.
///
/// GRB, not RGB. It is the single most likely thing to be wrong in a driver for
/// this family, and its signature is unmistakable once you know it: red and
/// green swap, and everything else looks plausible.
pub fn encode(frame: &mut [u16; FRAME_LEN], colour: Rgb) {
    let bits = ((colour.g as u32) << 16) | ((colour.r as u32) << 8) | colour.b as u32;
    for (index, word) in frame[..DATA_BITS].iter_mut().enumerate() {
        let mask = 1 << (DATA_BITS - 1 - index);
        *word = if bits & mask == 0 {
            ZERO_HIGH_TICKS
        } else {
            ONE_HIGH_TICKS
        };
    }
    frame[DATA_BITS..].fill(RESET_WORD);
}
