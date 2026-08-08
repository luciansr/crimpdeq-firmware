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

/// Marks a sequence word as *inverted* polarity, which is the one that means
/// "high while the counter is **below** this value".
///
/// This bit is the whole reason the external LED never worked. nRF PWM puts the
/// polarity in the sample's most significant bit, and embassy names the two
/// cases from the counter's point of view rather than the waveform's:
///
/// - `normal` (bit clear) — high while the counter is **at or above** the value
/// - `inverted` (bit set) — high while the counter is **below** the value
///
/// The frame words were written as bare tick counts, so every one of them was
/// `normal`: a "375 ns high pulse" was actually 375 ns *low* followed by 875 ns
/// *high*, and the 64-period reset — value `0`, therefore at-or-above always —
/// held the line **high** for the entire 80 us latch window instead of low.
///
/// The result is a data line that is high most of the time and never presents a
/// valid reset, so the part never latches and sits in whatever state it powered
/// up in. On the bench that was a steady white LED that ignored every frame,
/// which reads exactly like a wiring fault and is why this went unnoticed: the
/// symptom points at the one part of the system the firmware cannot see.
const INVERTED: u16 = 0x8000;

/// Bit period at 800 kHz, in 16 MHz PWM ticks.
pub const BIT_TICKS: u16 = 20;
/// Logic-zero high time: 6 / 16 MHz = 375 ns.
pub const ZERO_HIGH_TICKS: u16 = INVERTED | 6;
/// Logic-one high time: 13 / 16 MHz = 812.5 ns.
pub const ONE_HIGH_TICKS: u16 = INVERTED | 13;
/// Low periods after the data, providing an 80 us latch/reset interval.
pub const RESET_PERIODS: usize = 64;
/// Bits per LED: eight each of green, red and blue.
pub const DATA_BITS: usize = 24;
/// Words in one complete frame.
pub const FRAME_LEN: usize = DATA_BITS + RESET_PERIODS;

/// A zero-width high pulse holds the line low for a complete PWM period and
/// leaves it low when PWM stops.
///
/// Inverted polarity with a value of zero means "high while the counter is
/// below 0" — never — so the line is low for the whole period. Written as a
/// bare `0` this was the exact opposite, and held the line high through the
/// entire latch window.
pub const RESET_WORD: u16 = INVERTED;

// The polarity bit must be set on every word the sequencer sees. Without it the
// waveform is inverted, the latch window is high, and the part never decodes a
// frame — with no error anywhere, because every value is still legal.
const _: () = assert!(ZERO_HIGH_TICKS & INVERTED != 0);
const _: () = assert!(ONE_HIGH_TICKS & INVERTED != 0);
const _: () = assert!(RESET_WORD & INVERTED != 0);
// And the tick counts underneath it must still be the datasheet's.
const _: () = assert!(ZERO_HIGH_TICKS & !INVERTED == 6);
const _: () = assert!(ONE_HIGH_TICKS & !INVERTED == 13);
const _: () = assert!(RESET_WORD & !INVERTED == 0);
const _: () = assert!(ZERO_HIGH_TICKS & !INVERTED < BIT_TICKS);
const _: () = assert!(ONE_HIGH_TICKS & !INVERTED < BIT_TICKS);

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
