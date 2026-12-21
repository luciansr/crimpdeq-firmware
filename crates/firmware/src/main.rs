//! Crimpdeq: a portable digital force sensor for climbers.
//!
//! This binary is deliberately thin. It owns three things and nothing else:
//!
//! - **The handlers that must live in the binary** — `#[panic_handler]`,
//!   `HardFault` and `DefaultHandler` — because Rust requires them here.
//! - **One task shim per application loop.** `#[embassy_executor::task]` needs
//!   a concrete type and async trait methods are not object-safe, so every loop
//!   is monomorphised at exactly one place: here.
//! - **The build-time choices**: which controller (`type Board`), which
//!   converter is on its bus ([`sensor`]), and which bench concessions each
//!   policy carries.
//!
//! Everything hardware-specific is [`crimpdeq_board_nrf52840_xiao`]. Everything
//! hardware-independent is [`crimpdeq_core`]. Neither can reach the other except
//! through the ports in [`crimpdeq_core::platform`], and that is enforced by the
//! dependency graph rather than by convention — `crimpdeq-core` does not, and
//! cannot, depend on a board crate.
//!
//! Swapping controllers is changing the `use` below and the forwarded features.

#![no_std]
#![no_main]

use crimpdeq_board_nrf52840_xiao as board;
use crimpdeq_core::{app, platform::StateCell, progressor::state::OnShutdown};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_time::Delay;

use crate::board::{
    Board,
    BuildInfo,
    ports::{BoardBattery, BoardClock, BoardIndicator, BoardPower, SharedState},
    progressor::DataPointChannels,
    rates,
    usb_diag,
};

mod sensor;

/// Panics are retained across a reset and reported over USB on the next boot.
///
/// A spinning panic handler is indistinguishable from a hang once the LED is the
/// only instrument, and it takes the console down with it. Resetting into safe
/// mode means the message reaches a host that was not even attached when the
/// panic happened.
#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    usb_diag::retain_panic_and_reset(info)
}

/// A CPU fault becomes a reportable reset instead of a silent infinite loop.
///
/// cortex-m-rt's default `HardFault` handler spins. A fault during startup —
/// before `main`, before the LED, before USB, before the watchdog is armed —
/// therefore looks from outside like a board that is simply doing nothing: no
/// LED, no USB device on the bus, no BLE, and nothing to reset it. That is
/// indistinguishable from a dozen other failures, which is what makes it worth a
/// handler of its own.
#[cortex_m_rt::exception]
unsafe fn HardFault(frame: &cortex_m_rt::ExceptionFrame) -> ! {
    usb_diag::retain_fault_and_reset(format_args!(
        "HardFault pc={:#010x} lr={:#010x} r0={:#010x}",
        frame.pc(),
        frame.lr(),
        frame.r0()
    ))
}

/// An interrupt nobody bound. Also an infinite loop by default.
///
/// Resetting is the aggressive choice, and deliberate: an unexpected IRQ here is
/// a bug in the interrupt-priority split between the application and the radio,
/// and it should be read out rather than hung on. If a benign one ever shows up,
/// the report names its number.
#[cortex_m_rt::exception]
unsafe fn DefaultHandler(irqn: i16) -> ! {
    usb_diag::retain_fault_and_reset(format_args!("unhandled interrupt {irqn}"))
}

// ---------------------------------------------------------------------------
// Build-time choices.
// ---------------------------------------------------------------------------

/// The shared device state, as a [`StateCell`](crimpdeq_core::platform::StateCell).
const STATE: SharedState = SharedState;
/// The board clock, as a [`Clock`](crimpdeq_core::platform::Clock).
const CLOCK: BoardClock = BoardClock;

// The bench concessions, decided here and handed to the application as values.
// They used to be `#[cfg]` blocks inside the loops themselves, which is the one
// place a test can never reach; a test-mode build still resolves them exactly as
// it did, but every setting is now covered by host tests.
//
// A board running a mocked load cell is on a bench, and a bench board usually
// has no pack: the divider floats, apps read that as a flat battery, and a device
// that powers itself off over it costs a physical reset.
//
// `ON_SHUTDOWN` below is the odd one out: it is not a bench concession and does
// not vary with `test-mode`. It is a product decision that applies to every
// build, which is why it is a plain const rather than a policy pair.

/// How this build treats the battery.
const BATTERY_POLICY: app::battery::Policy = if cfg!(feature = "test-mode") {
    app::battery::Policy::BENCH
} else {
    app::battery::Policy::PRODUCTION
};

/// Whether this build lets an idle device put itself to sleep.
const SLEEP_POLICY: app::sleep::Policy = if cfg!(feature = "test-mode") {
    app::sleep::Policy::BENCH
} else {
    app::sleep::Policy::PRODUCTION
};

/// What a client's `Shutdown` (`0x6E`) does on this build.
///
/// **`GoIdle` is a deliberate deviation from the published protocol**, and the
/// one build-time choice here that changes how the device answers a documented
/// command. app.crimpdeq.com sends `0x6E` as *disconnect cleanup*, so obeying it
/// literally means closing a browser tab powers the device down — and System OFF
/// on this board arms no wake source, so it stays down until a power cycle.
///
/// A disconnect is not a user asking to power off. On a device with a physical
/// switch the user already has an unambiguous power-off affordance, and one that
/// gives genuinely zero draw rather than System OFF's residual microamps.
///
/// Set this to `OnShutdown::PowerOff` for a build with **no physical switch**,
/// where `0x6E` is the only way a user can power the device down. See
/// `ISSUES.md` §1.
const ON_SHUTDOWN: OnShutdown = OnShutdown::GoIdle;

/// Whether this build zeroes the cell at boot, and whether it rests the sensor.
///
/// A real cell boots unloaded; a mock boots mid-waveform, so taring adopts the
/// generator's own output as zero and shifts every reported load. Resting is a
/// property of the converter, so [`sensor::REST_AFTER_MS`] decides it.
const MEASUREMENT_POLICY: app::measurement::Policy = if cfg!(feature = "test-mode") {
    app::measurement::Policy::BENCH
} else {
    app::measurement::Policy {
        rest_sensor_after_ms: sensor::REST_AFTER_MS,
        ..app::measurement::Policy::PRODUCTION
    }
};

// ---------------------------------------------------------------------------
// Task shims. One line of policy each; the loops are `crimpdeq_core::app`.
// ---------------------------------------------------------------------------

#[embassy_executor::task]
async fn measurement_task(channels: &'static DataPointChannels, load_cell: sensor::Sensor) -> ! {
    app::Measurement::<_, _, _, _, { rates::SAMPLES_PER_PACKET }>::new(
        load_cell,
        STATE,
        channels,
        Delay,
        rates::ADC_RATE_HZ,
        rates::REPORT_RATE_HZ,
        MEASUREMENT_POLICY,
    )
    .run_with(|step| {
        // Only the run boundary, which carries the previous run's drop count.
        // Anything per-sample would be logging at the report rate.
        //
        // Worded as a queue overflow rather than as "BLE could not keep up",
        // which is what this line used to say. It was wrong once already — the
        // 2928 drops that message blamed on the radio were the mock's pacer
        // replaying an idle gap as a burst, and the radio was innocent. A
        // diagnostic that names a cause it cannot observe sends people to the
        // wrong place; this one names what actually happened.
        if let app::measurement::Step::StartedRun(dropped) = step
            && dropped > 0
        {
            board::diag!(
                "measurement: the previous run discarded {} packet(s) — the queue \
                 filled faster than it drained at {} Hz",
                dropped,
                rates::REPORT_RATE_HZ
            );
        }
    })
    .await
}

#[embassy_executor::task]
async fn battery_task(battery: BoardBattery, channels: &'static DataPointChannels) -> ! {
    app::Battery::new(battery, STATE, channels, Delay, BATTERY_POLICY)
        .run()
        .await
}

#[embassy_executor::task]
async fn sleep_task() -> ! {
    app::Sleep::new(CLOCK, STATE, BoardPower, Delay, SLEEP_POLICY)
        .run()
        .await
}

#[embassy_executor::task]
async fn indicator_task(indicator: BoardIndicator) -> ! {
    app::Indicator::new(indicator, STATE, Delay).run().await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    // Bring the controller up. Does not return if the previous boot failed: it
    // parks in the diagnostics console so a board that cannot boot is still
    // flashable without touching it.
    let parts = Board::init(
        spawner,
        BuildInfo {
            app_version: env!("DEVICE_VERSION_NUMBER"),
            sensor_name: sensor::SENSOR_NAME,
        },
    )
    .await;

    // The board brought up a bus; which converter answers on it is decided
    // here. Fallible for the register-based drivers, which talk to the part
    // before they will hand one back.
    let load_cell = sensor::build(parts.sensor_bus).await;

    // Say so when the device is running on its driver's default factor rather
    // than a fit against the cell actually attached. This is not a failure and
    // nothing downstream can detect it: an uncalibrated board reports numbers
    // that look entirely reasonable and are simply scaled wrong. `error` level
    // for the same reason the test-mode banner uses it — it is the highest
    // visibility defmt has, and a silently uncalibrated board is exactly the
    // kind of thing that gets trusted.
    if crimpdeq_core::sensor::LoadCell::is_uncalibrated(&load_cell) {
        defmt::error!(
            "UNCALIBRATED: no calibration in flash, using the {} driver's default factor {}. \
             Reported kilograms are scaled from an assumed load cell. Run a calibration.",
            sensor::SENSOR_NAME,
            crimpdeq_core::sensor::LoadCell::current_calibration_factor(&load_cell)
        );
    }

    // The version is a build variable of *this* crate, so neither the board nor
    // the application can read it with `env!`. Publish it once, alongside the
    // identity it is reported with.
    STATE.with_mut(|state| {
        state.device_id = parts.device_id;
        state.app_version = env!("DEVICE_VERSION_NUMBER").as_bytes();
    });

    spawner.spawn(measurement_task(parts.channels, load_cell).unwrap());
    spawner.spawn(battery_task(parts.battery, parts.channels).unwrap());
    spawner.spawn(sleep_task().unwrap());
    spawner.spawn(indicator_task(parts.indicator).unwrap());
    // Checkpointed because a spawned task that loops without a yielding `await`
    // starves the cooperative executor with no panic and no disconnect — the
    // failure mode that once killed the BLE link. Recording after the spawns
    // separates "a task never started" from "a task started and ate the
    // executor", which look identical from outside.
    usb_diag::set_stage(usb_diag::Stage::TasksSpawned);

    // Initialization is complete: disarm hang detection so the next reset boots
    // the application rather than safe mode.
    usb_diag::set_stage(usb_diag::Stage::Advertising);
    usb_diag::boot_completed();

    // Serve clients until the power goes.
    board::ble::serve(
        parts.peripheral,
        parts.server,
        parts.channels,
        parts.device_name,
        STATE,
        CLOCK,
        ON_SHUTDOWN,
    )
    .await
}
