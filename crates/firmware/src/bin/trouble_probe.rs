//! BLE without the factory SoftDevice: TrouBLE over Nordic's MPSL + SDC.
//!
//! The counterpart to `sd_probe`. That one asks "does the flashed S140 image
//! work here"; this one asks "do we need it at all". Everything this port has
//! fought lives in the S140/MBR seam — interrupts not reaching the application
//! until `sd_softdevice_enable` forwards them, `POWER` and `NVMC` becoming
//! restricted, LFCLK ownership, vector-table forwarding. `nrf-sdc` links
//! Nordic's controller as an ordinary static library instead, so the
//! application owns the chip outright and that seam does not exist.
//!
//! The S140 image is left untouched on flash; it is simply never enabled, and
//! the factory bootloader still launches this application from `0x27000`, so
//! USB DFU flashing keeps working exactly as before.
//!
//! ```text
//! cargo run -p crimpdeq-hil --bin flash -- --bin trouble-probe
//! cargo run -p crimpdeq-hil --bin crimpdeq-hil -- --scan-timeout 30 scan
//! ```
//!
//! Like the other probes it hands the board back on its own — but note the
//! ordering: the watchdog is armed *after* `embassy_nrf::init`, never before.
//! `sd_probe` armed it first and started LFCLK by hand to do so, which is
//! itself a plausible way to hang inside `embassy_nrf::init`; that confound
//! made its result unusable. Here the HAL starts the clock, and only then is
//! the watchdog told to count.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_nrf::{bind_interrupts, mode::Async, pac, peripherals, rng::Rng};
use nrf_mpsl::{MultiprotocolServiceLayer, Peripherals as MpslPeripherals, raw as mpsl_raw};
use nrf_sdc::{Mem, Peripherals as SdcPeripherals, SoftdeviceController};
use static_cell::StaticCell;
use trouble_host::prelude::*;

/// Seconds before the unfed watchdog returns the board to the bootloader.
const PROBE_SECONDS: u32 = 90;

bind_interrupts!(struct Irqs {
    EGU0_SWI0 => nrf_mpsl::LowPrioInterruptHandler;
    CLOCK_POWER => nrf_mpsl::ClockInterruptHandler;
    RADIO => nrf_mpsl::HighPrioInterruptHandler;
    TIMER0 => nrf_mpsl::HighPrioInterruptHandler;
    RTC0 => nrf_mpsl::HighPrioInterruptHandler;
    RNG => embassy_nrf::rng::InterruptHandler<peripherals::RNG>;
});

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo<'_>) -> ! {
    // The watchdog is already counting and will hand the board back.
    loop {
        cortex_m::asm::nop();
    }
}

/// Guarantee the board returns to the bootloader, whatever happens next.
///
/// `GPREGRET` makes the reset land in DFU; the watchdog is started and never
/// fed. Called only after the HAL has started LFCLK, so nothing here touches
/// the clock — the watchdog counts from a clock somebody else already owns.
fn arm_self_recovery() {
    pac::POWER
        .gpregret()
        .write(|register| register.set_gpregret(0x57));

    let wdt = pac::WDT;
    if wdt.runstatus().read().runstatus() {
        return;
    }
    wdt.crv().write_value(PROBE_SECONDS * 32_768);
    wdt.config().write(|config| {
        config.set_sleep(pac::wdt::vals::Sleep::Run);
        config.set_halt(pac::wdt::vals::Halt::Pause);
    });
    wdt.rren().write(|rren| rren.set_rr(0, true));
    wdt.tasks_start().write_value(1);
}

#[embassy_executor::task]
async fn mpsl_task(mpsl: &'static MultiprotocolServiceLayer<'static>) -> ! {
    mpsl.run().await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_nrf::init(Default::default());
    arm_self_recovery();

    // The calibrated internal RC, matching the upstream example. The board's
    // crystal is fitted, but the HAL has already started LFCLK from the RC and
    // the source cannot be changed while it runs — the same trap the S140 path
    // fell into.
    let lfclk = mpsl_raw::mpsl_clock_lfclk_cfg_t {
        source: mpsl_raw::MPSL_CLOCK_LF_SRC_RC as u8,
        rc_ctiv: 16,
        rc_temp_ctiv: 2,
        accuracy_ppm: mpsl_raw::MPSL_WORST_CLOCK_ACCURACY_PPM as u16,
        // The HAL has already started LFCLK and left EVENTS_LFCLKSTARTED set,
        // which is exactly the state MPSL's own wait checks for — so waiting
        // here returns immediately rather than blocking.
        skip_wait_lfclk_started: false,
    };

    // On nRF52 the MPSL owns RTC0, TIMER0, TEMP and PPI channels 19, 30 and 31.
    // Embassy's time driver is on RTC1, which is why they coexist.
    let mpsl_peripherals =
        MpslPeripherals::new(p.RTC0, p.TIMER0, p.TEMP, p.PPI_CH19, p.PPI_CH30, p.PPI_CH31);
    static MPSL: StaticCell<MultiprotocolServiceLayer> = StaticCell::new();
    let mpsl = MPSL.init(MultiprotocolServiceLayer::new(mpsl_peripherals, Irqs, lfclk).unwrap());
    spawner.spawn(mpsl_task(mpsl).unwrap());

    let sdc_peripherals = SdcPeripherals::new(
        p.PPI_CH17, p.PPI_CH18, p.PPI_CH20, p.PPI_CH21, p.PPI_CH22, p.PPI_CH23, p.PPI_CH24,
        p.PPI_CH25, p.PPI_CH26, p.PPI_CH27, p.PPI_CH28, p.PPI_CH29,
    );

    static RNG: StaticCell<Rng<'static, peripherals::RNG, Async>> = StaticCell::new();
    let rng = RNG.init(Rng::new(p.RNG, Irqs));

    const SDC_MEM_SIZE: usize = 3312;
    static SDC_MEM: StaticCell<Mem<SDC_MEM_SIZE>> = StaticCell::new();
    let controller: SoftdeviceController<'_> = nrf_sdc::Builder::new()
        .unwrap()
        .support_adv()
        .unwrap()
        .support_peripheral()
        .unwrap()
        .peripheral_count(1)
        .unwrap()
        .build(sdc_peripherals, rng, mpsl, SDC_MEM.init(Mem::new()))
        .unwrap();

    static RESOURCES: StaticCell<HostResources<DefaultPacketPool, 1, 1>> = StaticCell::new();
    let resources = RESOURCES.init(HostResources::new());
    let stack = trouble_host::new(controller, resources)
        .set_random_address(Address::random([0xC0, 0xDE, 0x0B, 0xE1, 0x1E, 0xC0]));
    let Host {
        mut peripheral,
        mut runner,
        ..
    } = stack.build();

    let mut advertising_data = [0u8; 31];
    let length = AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::CompleteLocalName(b"ProbeTrouble"),
        ],
        &mut advertising_data,
    )
    .unwrap();

    // The runner must be polled for the host to make progress; advertising on
    // its own would simply never start.
    let _ = join(runner.run(), async {
        let _advertiser = peripheral
            .advertise(
                &Default::default(),
                Advertisement::ConnectableScannableUndirected {
                    adv_data: &advertising_data[..length],
                    scan_data: &[],
                },
            )
            .await;
        // Hold the advertiser alive until the watchdog resets the board.
        core::future::pending::<()>().await
    })
    .await;
}
