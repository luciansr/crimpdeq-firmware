//! Minimal BLE bring-up probe, with a console, for the *current* stack.
//!
//! Structure follows upstream's own nRF52 advertising example ([nrf52][ex] +
//! [apps][app]) so a failure is upstream's code rather than an adaptation of
//! ours. Everything else the firmware does — sensors, LEDs, flash, GATT — is
//! absent.
//!
//! [ex]: https://github.com/embassy-rs/trouble/blob/main/examples/nrf52/src/bin/ble_advertise.rs
//! [app]: https://github.com/embassy-rs/trouble/blob/main/examples/apps/src/ble_advertise.rs
//!
//! **Why it has a console.** The previous revision had none, panicked at
//! startup, and could only say so by bouncing back to DFU within three seconds
//! — which is the same failure `CLAUDE.md` warns about for LEDs: an instrument
//! that cannot separate a hang from a panic. Reusing `usb_diag` costs one
//! `#[path]` include and turns each step into a line of text.
//!
//! **The console starts before MPSL, which is the opposite of the firmware.**
//! The firmware brings USB up afterwards because MPSL stops HFXO whenever the
//! radio is idle. That ordering is wrong for a probe: a panic inside MPSL
//! init would reset, panic identically on the next boot, and never reach the
//! console at all. So `start_hfxo` runs the crystal by hand first, the console
//! comes up, and `hold_hfclk_for_usb` takes the request over from MPSL once it
//! exists.
//!
//! ```text
//! cargo run -p crimpdeq-hil --bin flash -- --bin trouble-probe \
//!     --features board-xiao-nrf52840,trouble-probe,usb-diag
//! cargo run -p crimpdeq-hil --bin monitor
//! ```
//!
//! Recovery is a plain timer, not the watchdog: an earlier probe armed a 90 s
//! watchdog, never fed it, and was still advertising minutes later, because
//! MPSL owns LFCLK and CLOCK once it is up.

#![no_std]
#![no_main]

// Included textually rather than imported: this crate's library-less layout
// means a `src/bin` target cannot reach `main.rs`'s modules. `usb_diag` has
// only four `crate::` references and they all resolve here, because the
// `diag!` macro it exports lands at *this* binary's crate root.
// The probe uses the console and the retained-panic path, not the flash
// journal or the stage checkpoints, so much of the module is unreachable here.
#[allow(dead_code)]
#[path = "../usb_diag.rs"]
mod usb_diag;

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_nrf::{
    bind_interrupts,
    mode::Async,
    peripherals,
    rng,
    usb::vbus_detect::SoftwareVbusDetect,
};
use embassy_time::{Duration, Timer};
use nrf_mpsl::{MultiprotocolServiceLayer, Peripherals as MpslPeripherals, raw as mpsl_raw};
use nrf_sdc::{Mem, Peripherals as SdcPeripherals, SoftdeviceController};
use static_cell::StaticCell;
use trouble_host::prelude::*;

/// How long to advertise before handing the board back to the bootloader.
const PROBE_SECONDS: u64 = 300;

/// Upstream's advertising-only figure is 1112; connectable advertising needs
/// room for a peripheral link on top. The builder reports a shortfall rather
/// than corrupting, so a wrong value fails loudly at startup.
const SDC_MEM_SIZE: usize = 4096;

/// Distinct from the firmware's `Progressor_*`, so a stale application image
/// can never be mistaken for a passing probe.
const PROBE_NAME: &str = "ProbeTrouble";

bind_interrupts!(struct Irqs {
    RNG => rng::InterruptHandler<peripherals::RNG>;
    USBD => embassy_nrf::usb::InterruptHandler<peripherals::USBD>;
    EGU0_SWI0 => nrf_mpsl::LowPrioInterruptHandler;
    CLOCK_POWER => nrf_mpsl::ClockInterruptHandler;
    RADIO => nrf_mpsl::HighPrioInterruptHandler;
    TIMER0 => nrf_mpsl::HighPrioInterruptHandler;
    RTC0 => nrf_mpsl::HighPrioInterruptHandler;
});

#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    usb_diag::retain_panic_and_reset(info)
}

#[cortex_m_rt::exception]
unsafe fn HardFault(frame: &cortex_m_rt::ExceptionFrame) -> ! {
    usb_diag::retain_fault_and_reset(format_args!(
        "HardFault pc={:#010x} lr={:#010x} r0={:#010x}",
        frame.pc(),
        frame.lr(),
        frame.r0()
    ))
}

#[cortex_m_rt::exception]
unsafe fn DefaultHandler(irqn: i16) -> ! {
    usb_diag::retain_fault_and_reset(format_args!("unhandled interrupt {irqn}"))
}

#[embassy_executor::task]
async fn mpsl_task(mpsl: &'static MultiprotocolServiceLayer<'static>) -> ! {
    mpsl.run().await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    usb_diag::arm_boot_watchdog();
    let p = embassy_nrf::init(Default::default());
    let boot = usb_diag::begin_boot();

    // USB first. `start_hfxo` runs the crystal by hand, because USBD cannot
    // enumerate without it and MPSL — which would normally own it — does not
    // exist yet.
    let hfxo = usb_diag::start_hfxo();
    let initial_vbus = usb_diag::read_vbus();
    static VBUS: StaticCell<SoftwareVbusDetect> = StaticCell::new();
    let vbus: &'static SoftwareVbusDetect =
        VBUS.init(SoftwareVbusDetect::new(initial_vbus.0, initial_vbus.1));
    spawner.spawn(usb_diag::vbus_poll_task(vbus, initial_vbus).unwrap());
    let driver = embassy_nrf::usb::Driver::new(p.USBD, Irqs, vbus);
    usb_diag::start(spawner, driver, PROBE_NAME).expect("USB console task");
    spawner.spawn(usb_diag::watchdog_task().unwrap());

    // Give a monitor opened right after flashing a moment to attach, so the
    // steps below are not printed into a queue nobody is draining.
    usb_diag::wait_for_host(Duration::from_secs(3)).await;

    diag!("probe: trouble-host 0.7 / embassy-nrf 0.11 / nrf-sdc 0.4");
    diag!("probe: hfxo={} vbus={:?}", hfxo, initial_vbus);
    // No stage checkpoints here: the probe narrates live, so a stage number
    // would always read zero and imply the boot got nowhere.
    diag!(
        "probe: reset reason {}",
        usb_diag::reset_reason().describe()
    );

    // A boot that panicked comes back here. Report and stop: the point of the
    // console is that the message outlives the reset that carried it.
    if let usb_diag::BootDecision::SafeMode(_) = boot {
        if let Some(report) = usb_diag::crash_report() {
            diag!("probe: PREVIOUS BOOT PANICKED: {}", report);
        } else {
            diag!("probe: previous boot did not finish (hang or watchdog)");
        }
        diag!("probe: stopping here — send 'dfu' to flash, 'clear' to retry");
        usb_diag::safe_mode_bootloader_fallback(Duration::from_secs(600)).await;
        core::future::pending::<()>().await
    }

    // Upstream's LFCLK values verbatim: the recommended calibration interval
    // and the default accuracy. The board's crystal is fitted but deliberately
    // unused — `embassy_nrf::init` has already started LFCLK from the internal
    // RC, and `LFCLKSRC` cannot change while it runs.
    diag!("probe: step 1/5 — MPSL init");
    let lfclk = mpsl_raw::mpsl_clock_lfclk_cfg_t {
        source: mpsl_raw::MPSL_CLOCK_LF_SRC_RC as u8,
        rc_ctiv: mpsl_raw::MPSL_RECOMMENDED_RC_CTIV as u8,
        rc_temp_ctiv: mpsl_raw::MPSL_RECOMMENDED_RC_TEMP_CTIV as u8,
        accuracy_ppm: mpsl_raw::MPSL_DEFAULT_CLOCK_ACCURACY_PPM as u16,
        skip_wait_lfclk_started: mpsl_raw::MPSL_DEFAULT_SKIP_WAIT_LFCLK_STARTED != 0,
    };
    // MPSL owns RTC0, TIMER0, TEMP and PPI 19/30/31 on nRF52; embassy's time
    // driver is on RTC1, which is why the two coexist.
    static MPSL: StaticCell<MultiprotocolServiceLayer> = StaticCell::new();
    let mpsl = MPSL.init(
        MultiprotocolServiceLayer::new(
            MpslPeripherals::new(p.RTC0, p.TIMER0, p.TEMP, p.PPI_CH19, p.PPI_CH30, p.PPI_CH31),
            Irqs,
            lfclk,
        )
        .expect("MPSL init"),
    );
    spawner.spawn(mpsl_task(mpsl).unwrap());

    // Hand the HFXO request to MPSL now that it owns the clock.
    diag!("probe: step 2/5 — MPSL running, taking over HFCLK");
    usb_diag::hold_hfclk_for_usb(mpsl).await;

    diag!("probe: step 3/5 — SoftDevice Controller build");
    static RNG: StaticCell<rng::Rng<'static, Async>> = StaticCell::new();
    let rng = RNG.init(rng::Rng::new(p.RNG, Irqs));
    static SDC_MEM: StaticCell<Mem<SDC_MEM_SIZE>> = StaticCell::new();
    let controller: SoftdeviceController<'static> = nrf_sdc::Builder::new()
        .expect("SDC init")
        .support_adv()
        .support_peripheral()
        .peripheral_count(1)
        .expect("SDC peripheral count")
        .build(
            SdcPeripherals::new(
                p.PPI_CH17, p.PPI_CH18, p.PPI_CH20, p.PPI_CH21, p.PPI_CH22, p.PPI_CH23, p.PPI_CH24,
                p.PPI_CH25, p.PPI_CH26, p.PPI_CH27, p.PPI_CH28, p.PPI_CH29,
            ),
            rng,
            mpsl,
            SDC_MEM.init(Mem::new()),
        )
        .expect("SDC build");

    diag!("probe: step 4/5 — TrouBLE host build");
    static RESOURCES: StaticCell<
        HostResources<SoftdeviceController<'static>, DefaultPacketPool, 1, 1>,
    > = StaticCell::new();
    let stack = trouble_host::new(controller, RESOURCES.init(HostResources::new()))
        .set_random_address(Address::random([0xC0, 0xDE, 0x0B, 0xE1, 0x1E, 0xC0]))
        .build();
    let mut runner = stack.runner();
    let mut peripheral = stack.peripheral();

    // Flags **first**, then the name. `Advertisement::is_valid` rejects a
    // connectable advertisement whose first AD structure is not Flags with
    // BR_EDR_NOT_SUPPORTED set, and returns `InvalidValue` from `advertise`.
    // Upstream's example puts the name first, which is legal only because that
    // example is non-connectable — `is_valid` waves those through. Copying its
    // order into a connectable advertisement is what made an earlier revision
    // of this probe die on its last step.
    let mut adv_data = [0u8; 31];
    let len = AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::CompleteLocalName(PROBE_NAME.as_bytes()),
        ],
        &mut adv_data[..],
    )
    .unwrap();

    diag!("probe: step 5/5 — advertising as {}", PROBE_NAME);
    // The runner has to be polled for the host to make progress; advertising on
    // its own would simply never start.
    let _ = join(runner.run(), async {
        // **Connectable** and undirected, so this goes out as a legacy
        // advertising PDU. Upstream's example is non-connectable, but that path
        // uses extended advertising, which a Windows host does not reliably
        // report — a silent scan would then say nothing about whether the stack
        // works. Connectable also matches the firmware.
        let _advertiser = peripheral
            .advertise(
                &Default::default(),
                Advertisement::ConnectableScannableUndirected {
                    adv_data: &adv_data[..len],
                    scan_data: &[],
                },
            )
            .await
            .expect("advertise");

        diag!("probe: ADVERTISING — scan for {} now", PROBE_NAME);
        usb_diag::boot_completed();
        let mut remaining = PROBE_SECONDS;
        while remaining > 0 {
            let step = remaining.min(30);
            Timer::after(Duration::from_secs(step)).await;
            remaining -= step;
            diag!("probe: still advertising ({}s left)", remaining);
        }
        diag!("probe: window elapsed, returning to the bootloader");
        usb_diag::enter_bootloader()
    })
    .await;
}
