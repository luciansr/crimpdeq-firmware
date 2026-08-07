//! Minimal BLE advertising probe: does the *current* stack work on this board?
//!
//! Deliberately close to upstream's own
//! [`examples/nrf52/src/bin/ble_advertise.rs`][ex] plus
//! [`examples/apps/src/ble_advertise.rs`][app], so that a failure here is
//! upstream's code rather than an adaptation of ours. It brings up MPSL and the
//! SoftDevice Controller, advertises, and does nothing else — no USB, no
//! sensors, no LEDs, no flash, no GATT server.
//!
//! [ex]: https://github.com/embassy-rs/trouble/blob/main/examples/nrf52/src/bin/ble_advertise.rs
//! [app]: https://github.com/embassy-rs/trouble/blob/main/examples/apps/src/ble_advertise.rs
//!
//! **Why it exists a second time.** An earlier revision of this probe advertised
//! on the first attempt and settled the choice of stack. That result was against
//! `trouble-host` 0.2.4 / `embassy-nrf` 0.6, and it has not been rebuilt since —
//! so it says nothing about `trouble-host` 0.7 / `embassy-nrf` 0.11 /
//! `nrf-sdc` 0.4, which is what the firmware now runs. This version restores it
//! as a control experiment for the dependency set actually shipping.
//!
//! One structural difference from upstream is forced: `examples/apps` tracks
//! `trouble-host` **main**, where `HostResources` takes three generic
//! parameters. The released 0.7.0 pinned here takes four, the controller first.
//! Everything else follows the example.
//!
//! ```text
//! cargo run -p crimpdeq-hil --bin flash -- --bin trouble-probe
//! cargo run -p crimpdeq-hil --bin crimpdeq-hil -- --scan-timeout 30 scan
//! ```
//!
//! It hands the board back on its own after [`PROBE_SECONDS`], by a plain timer
//! rather than a watchdog. The watchdog is not trustworthy here: the previous
//! probe armed a 90 s one, never fed it, and was still advertising many minutes
//! later — MPSL owns LFCLK and the CLOCK peripheral once it is up. A timer is
//! driven by the same executor the stack runs on, so if it never fires the board
//! is wedged badly enough that a double-tap reset was always going to be needed.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_nrf::{bind_interrupts, mode::Async, pac, peripherals, rng};
use embassy_time::{Duration, Timer};
use nrf_mpsl::{MultiprotocolServiceLayer, Peripherals as MpslPeripherals, raw as mpsl_raw};
use nrf_sdc::{Mem, Peripherals as SdcPeripherals, SoftdeviceController};
use static_cell::StaticCell;
use trouble_host::prelude::*;

/// How long to advertise before handing the board back to the bootloader.
/// Long enough to scan for it twice, short enough not to wait around.
const PROBE_SECONDS: u64 = 300;

/// Upstream's advertising-only figure is 1112; connectable advertising needs
/// room for a peripheral link on top. The builder reports a shortfall rather
/// than corrupting, so a wrong value fails loudly at startup.
const SDC_MEM_SIZE: usize = 4096;

/// The name to scan for. Distinct from the firmware's `Progressor_*` so a stale
/// application image can never be mistaken for a passing probe.
const PROBE_NAME: &[u8] = b"ProbeTrouble";

bind_interrupts!(struct Irqs {
    RNG => rng::InterruptHandler<peripherals::RNG>;
    EGU0_SWI0 => nrf_mpsl::LowPrioInterruptHandler;
    CLOCK_POWER => nrf_mpsl::ClockInterruptHandler;
    RADIO => nrf_mpsl::HighPrioInterruptHandler;
    TIMER0 => nrf_mpsl::HighPrioInterruptHandler;
    RTC0 => nrf_mpsl::HighPrioInterruptHandler;
});

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo<'_>) -> ! {
    // Nothing here can report, so do not sit in a loop pretending otherwise:
    // go straight back to the bootloader, where the host can reach the board.
    reset_into_bootloader()
}

/// Reset into the factory bootloader. `GPREGRET` is the UF2 DFU magic, so the
/// reset lands in DFU rather than back in this image.
fn reset_into_bootloader() -> ! {
    pac::POWER
        .gpregret()
        .write(|register| register.set_gpregret(0x57));
    cortex_m::peripheral::SCB::sys_reset()
}

#[embassy_executor::task]
async fn mpsl_task(mpsl: &'static MultiprotocolServiceLayer<'static>) -> ! {
    mpsl.run().await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_nrf::init(Default::default());

    // Upstream's LFCLK values verbatim — the recommended calibration interval
    // and the *default* accuracy, not the worst case. The board's 32.768 kHz
    // crystal is fitted but deliberately unused: `embassy_nrf::init` has
    // already started LFCLK from the internal RC, and `LFCLKSRC` cannot be
    // changed while it runs.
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

    static RESOURCES: StaticCell<
        HostResources<SoftdeviceController<'static>, DefaultPacketPool, 1, 1>,
    > = StaticCell::new();
    let stack = trouble_host::new(controller, RESOURCES.init(HostResources::new()))
        .set_random_address(Address::random([0xC0, 0xDE, 0x0B, 0xE1, 0x1E, 0xC0]))
        .build();
    let mut runner = stack.runner();
    let mut peripheral = stack.peripheral();

    let mut adv_data = [0u8; 31];
    let len = AdStructure::encode_slice(
        &[
            AdStructure::CompleteLocalName(PROBE_NAME),
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
        ],
        &mut adv_data[..],
    )
    .unwrap();

    // The runner has to be polled for the host to make progress; advertising on
    // its own would simply never start.
    let _ = join(runner.run(), async {
        // **Connectable** and undirected, which goes out as a legacy
        // advertising PDU. Upstream's example is non-connectable, but that
        // path uses extended advertising, and a Windows host does not reliably
        // report extended advertisements — a silent scan would then say
        // nothing about whether the stack works. This also matches both the
        // earlier probe that passed and what the firmware itself does, so the
        // comparison is like for like.
        let _advertiser = peripheral
            .advertise(
                &Default::default(),
                Advertisement::ConnectableScannableUndirected {
                    adv_data: &adv_data[..len],
                    scan_data: &[],
                },
            )
            .await
            .unwrap();

        Timer::after(Duration::from_secs(PROBE_SECONDS)).await;
        reset_into_bootloader()
    })
    .await;
}
