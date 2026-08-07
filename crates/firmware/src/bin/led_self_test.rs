#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::gpio::{Level, Output, OutputDrive};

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

    for _ in 0..3 {
        // Off marks the start of each cycle.
        set_rgb(&mut red, &mut green, &mut blue, false, false, false);
        cortex_m::asm::delay(ONE_SECOND_CYCLES);

        set_rgb(&mut red, &mut green, &mut blue, true, false, false);
        cortex_m::asm::delay(ONE_SECOND_CYCLES);
        blank(&mut red, &mut green, &mut blue);

        set_rgb(&mut red, &mut green, &mut blue, false, true, false);
        cortex_m::asm::delay(ONE_SECOND_CYCLES);
        blank(&mut red, &mut green, &mut blue);

        set_rgb(&mut red, &mut green, &mut blue, false, false, true);
        cortex_m::asm::delay(ONE_SECOND_CYCLES);
        blank(&mut red, &mut green, &mut blue);

        set_rgb(&mut red, &mut green, &mut blue, true, true, true);
        cortex_m::asm::delay(ONE_SECOND_CYCLES);
    }

    set_rgb(&mut red, &mut green, &mut blue, false, false, false);
    // Adafruit/Seeed factory bootloader request. `0x57` is the UF2 magic, which
    // brings up both the mass-storage volume and the CDC port the uploader
    // needs; `0x4E` (serial-only) was tried first and produced no port at all
    // on this bootloader build.
    embassy_nrf::pac::POWER
        .gpregret()
        .write(|word| word.set_gpregret(0x57));
    cortex_m::peripheral::SCB::sys_reset();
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
