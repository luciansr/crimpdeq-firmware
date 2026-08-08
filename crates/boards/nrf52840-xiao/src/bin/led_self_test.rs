//! Bench diagnostic for **both** status indicators, independent of the firmware.
//!
//! It exists to answer one question the firmware cannot: *is the LED wired and
//! does the signal reach it?* Nothing here depends on BLE, the sensor, the USB
//! console or the application booting at all — so a board that fails this has a
//! hardware problem, and a board that passes it has a firmware problem.
//!
//! # What you should see
//!
//! Three passes, each in two phases, then the board drops into the factory
//! bootloader so it can be reflashed without a button press.
//!
//! **Phase 1 — the onboard RGB** (on the XIAO module itself, so it needs no
//! wiring at all): red, green, blue, white, one second each with a brief gap.
//! Nothing at all here means wrong pins or a variant with no LED fitted; wrong
//! colours mean the channel mapping is wrong.
//!
//! **Phase 2 — the external WS2812 on D6**, through the same PWM0/EasyDMA path
//! and the same encoder the firmware uses ([`crate::ws2812`]): red, green,
//! blue, white, one second each. The two phases are deliberately separated by a
//! longer dark gap so it is obvious which indicator is being driven.
//!
//! Read phase 2 in this order, because each rules out the next:
//!
//! 1. **Nothing.** Wiring or power. A WS2812 fed 5 V often will not latch a
//!    3.3 V data line, and the XIAO drives 3.3 V logic — so the part must be a
//!    3.3 V-tolerant one (SK6812 / WS2812B family) powered from 3V3, not VBUS.
//!    This is also what "no LED is fitted" looks like, which is worth ruling
//!    out first rather than last.
//! 2. **Red and green swapped.** Channel order. The family takes GRB, and
//!    `ws2812::encode` is the single place that is decided.
//! 3. **Random or flickering colours.** Bit timing — check the prescaler first.
//!    Every duty value stays legal at the wrong prescaler, so nothing errors;
//!    the bits are just the wrong length.
//! 4. **The right colour, but it will not go dark, or the first LED lags.** The
//!    latch gap. 64 periods is 80 us, above the 50 us the part needs.

#![no_std]
#![no_main]

use crimpdeq_board_nrf52840_xiao::ws2812::{self, FRAME_LEN, RESET_WORD};
use crimpdeq_core::status::Rgb;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::{
    gpio::{Level, Output, OutputDrive},
    pwm::{SequenceConfig, SequencePwm, SingleSequenceMode, SingleSequencer},
};

/// This binary has no USB console to retain a panic into, and resetting would
/// just replay the LED cycle. Stopping where it broke is the honest behaviour.
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo<'_>) -> ! {
    loop {
        cortex_m::asm::bkpt();
    }
}

/// One visible colour interval at the nRF52840's 64 MHz CPU clock.
const ONE_SECOND_CYCLES: u32 = 64_000_000;
const OFF_GAP_CYCLES: u32 = ONE_SECOND_CYCLES / 4;
/// Long enough to read as "the other indicator now".
const PHASE_GAP_CYCLES: u32 = ONE_SECOND_CYCLES;
/// Cycles covering [`ws2812::LATCH_US`] at 64 MHz.
const LATCH_CYCLES: u32 = (ws2812::LATCH_US as u32) * 64;

/// Brightness for the external LED.
///
/// Brighter than the firmware's 24/255 cap, which is sized for battery life
/// over hours; this runs for twelve seconds and wants to be unmistakable across
/// a room. Still well under a tenth of full scale, so a 3V3 rail is not being
/// asked for much.
const SELF_TEST_BRIGHTNESS: u8 = 64;

/// The four colours each phase walks, in order.
const SEQUENCE: [Rgb; 4] = [
    Rgb::new(255, 0, 0),
    Rgb::new(0, 255, 0),
    Rgb::new(0, 0, 255),
    Rgb::new(255, 255, 255),
];

struct LedSelfTestCriticalSection;

critical_section::set_impl!(LedSelfTestCriticalSection);

unsafe impl critical_section::Impl for LedSelfTestCriticalSection {
    unsafe fn acquire() -> critical_section::RawRestoreState {
        let interrupts_were_disabled = cortex_m::register::primask::read().is_active();
        cortex_m::interrupt::disable();
        interrupts_were_disabled
    }

    unsafe fn release(interrupts_were_disabled: critical_section::RawRestoreState) {
        if !interrupts_were_disabled {
            // SAFETY: `acquire` observed interrupts enabled before disabling
            // them, so restoring that state balances this critical section.
            unsafe { cortex_m::interrupt::enable() };
        }
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) -> ! {
    let peripherals = embassy_nrf::init(Default::default());
    let mut red = Output::new(peripherals.P0_26, Level::High, OutputDrive::Standard);
    let mut green = Output::new(peripherals.P0_30, Level::High, OutputDrive::Standard);
    let mut blue = Output::new(peripherals.P0_06, Level::High, OutputDrive::Standard);

    // The external data line on D6. `SequencePwm` is fallible — a PWM instance
    // that will not initialise is itself a finding, and one the old self-test
    // could not have reported because it never opened one.
    let mut external =
        SequencePwm::new_1ch(peripherals.PWM0, peripherals.P1_11, ws2812::pwm_config())
            .expect("external status LED PWM initialization failed");
    let mut frame = [RESET_WORD; FRAME_LEN];

    for _ in 0..3 {
        // Off marks the start of each cycle.
        set_rgb(&mut red, &mut green, &mut blue, false, false, false);
        show_external(&mut external, &mut frame, Rgb::OFF);
        cortex_m::asm::delay(ONE_SECOND_CYCLES);

        // Phase 1: the onboard RGB, which needs no wiring.
        for colour in SEQUENCE {
            set_rgb(
                &mut red,
                &mut green,
                &mut blue,
                colour.r > 0,
                colour.g > 0,
                colour.b > 0,
            );
            cortex_m::asm::delay(ONE_SECOND_CYCLES);
            blank(&mut red, &mut green, &mut blue);
        }

        cortex_m::asm::delay(PHASE_GAP_CYCLES);

        // Phase 2: the external WS2812 on D6, same encoder as the firmware.
        for colour in SEQUENCE {
            show_external(
                &mut external,
                &mut frame,
                colour.scaled(SELF_TEST_BRIGHTNESS),
            );
            cortex_m::asm::delay(ONE_SECOND_CYCLES);
            show_external(&mut external, &mut frame, Rgb::OFF);
            cortex_m::asm::delay(OFF_GAP_CYCLES);
        }

        cortex_m::asm::delay(PHASE_GAP_CYCLES);
    }

    set_rgb(&mut red, &mut green, &mut blue, false, false, false);
    show_external(&mut external, &mut frame, Rgb::OFF);
    // Adafruit/Seeed factory bootloader request. `0x57` is the UF2 magic, which
    // brings up both the mass-storage volume and the CDC port the uploader
    // needs; `0x4E` (serial-only) was tried first and produced no port at all
    // on this bootloader build.
    embassy_nrf::pac::POWER
        .gpregret()
        .write(|word| word.set_gpregret(0x57));
    cortex_m::peripheral::SCB::sys_reset();
}

/// Send one colour to the external LED and hold it.
///
/// A WS2812 latches what it is given and holds it with no refresh, so stopping
/// PWM after the frame leaves the colour lit — which is what makes a one-second
/// hold cost one transmission rather than a thousand.
///
/// Blocking rather than `Timer::after`, matching the rest of this binary: it
/// runs before anything that needs a working time driver, so it cannot depend
/// on one.
fn show_external(external: &mut SequencePwm<'_>, frame: &mut [u16; FRAME_LEN], colour: Rgb) {
    ws2812::encode(frame, colour);
    let sequencer = SingleSequencer::new(external, frame, SequenceConfig::default());
    if sequencer.start(SingleSequenceMode::Times(1)).is_err() {
        // Nothing to report it to — no console here by design. The visible
        // symptom is the LED not changing, which is what the caller is watching.
        return;
    }
    // Keep the buffer borrowed until EasyDMA has consumed it, then stop with the
    // output already latched low.
    cortex_m::asm::delay(LATCH_CYCLES);
    sequencer.stop();
}

fn blank(red: &mut Output<'_>, green: &mut Output<'_>, blue: &mut Output<'_>) {
    set_rgb(red, green, blue, false, false, false);
    cortex_m::asm::delay(OFF_GAP_CYCLES);
}

fn set_rgb(
    red: &mut Output<'_>,
    green: &mut Output<'_>,
    blue: &mut Output<'_>,
    red_on: bool,
    green_on: bool,
    blue_on: bool,
) {
    // The XIAO RGB LED is common-anode: LOW turns a channel on.
    red.set_level(if red_on { Level::Low } else { Level::High });
    green.set_level(if green_on { Level::Low } else { Level::High });
    blue.set_level(if blue_on { Level::Low } else { Level::High });
}
