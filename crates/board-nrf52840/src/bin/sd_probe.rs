//! Minimal S140 probe: does `nrf-softdevice` work on this board at all?
//!
//! This is the control experiment for the whole nRF52840 port. It is the
//! upstream `nrf-softdevice` advertising example, reduced to the essentials and
//! built with *our* linker layout, toolchain and flashing path — so the only
//! thing it does not share with the real firmware is the firmware's own code.
//!
//! - It advertises → `nrf-softdevice`, the factory S140, the memory map and the
//!   bootloader hand-off are all fine, and the bug is in our initialization.
//! - It does not → the crate against this bootloader/SoftDevice combination is
//!   the problem, and no amount of work on our side fixes it.
//!
//! Nothing here needs USB, a probe, or a working console, and it **returns
//! itself to the bootloader**: `GPREGRET` is set to the DFU magic before
//! anything else and a watchdog is started and never fed, so roughly a minute
//! later the board resets into DFU whether it succeeded, hung, or crashed. That
//! is deliberate — a probe you cannot recover from without pressing a button is
//! a probe you only get to run once.
//!
//! ```text
//! cargo run -p crimpdeq-hil --bin flash -- --bin sd-probe
//! cargo run -p crimpdeq-hil --bin crimpdeq-hil -- --scan-timeout 40 scan
//! ```

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::{config::Config as NrfConfig, interrupt::Priority, pac};
use nrf_softdevice::{
    Softdevice,
    ble::{
        advertisement_builder::{
            Flag,
            LegacyAdvertisementBuilder,
            LegacyAdvertisementPayload,
            ServiceList,
            ServiceUuid16,
        },
        peripheral,
    },
    raw,
};

/// Seconds before the unfed watchdog resets the board back into the bootloader.
/// Long enough to scan for the advertisement, short enough not to wait around.
const PROBE_SECONDS: u32 = 60;

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo<'_>) -> ! {
    // Nothing to report to and nothing to retain into: the watchdog is already
    // running and will put the board back in DFU shortly.
    loop {
        cortex_m::asm::nop();
    }
}

/// Reset into the factory bootloader, and guarantee it happens.
///
/// `GPREGRET` is set first so the reset lands in DFU; the watchdog is then
/// started and deliberately never fed. Together they mean this binary always
/// hands the board back, including from a hang inside `Softdevice::enable` —
/// which is the failure being investigated.
fn arm_self_recovery() {
    pac::POWER
        .gpregret()
        .write(|register| register.set_gpregret(0x57));

    // The watchdog counts from LFCLK, which is not running at reset.
    let clock = pac::CLOCK;
    clock
        .lfclksrc()
        .write(|source| source.set_src(pac::clock::vals::Lfclksrc::Rc));
    clock.tasks_lfclkstart().write_value(1);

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
async fn softdevice_task(sd: &'static Softdevice) -> ! {
    sd.run().await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    arm_self_recovery();

    let mut config = NrfConfig::default();
    // S140 reserves interrupt priorities 0, 1 and 4.
    config.gpiote_interrupt_priority = Priority::P2;
    config.time_interrupt_priority = Priority::P2;
    let _peripherals = embassy_nrf::init(config);

    // Upstream's values verbatim, including the calibrated internal RC. The
    // crystal is not requested: `embassy_nrf::init` has already started LFCLK
    // from the RC, and LFCLKSRC cannot be changed while it is running.
    let config = nrf_softdevice::Config {
        clock: Some(raw::nrf_clock_lf_cfg_t {
            source: raw::NRF_CLOCK_LF_SRC_RC as u8,
            rc_ctiv: 16,
            rc_temp_ctiv: 2,
            accuracy: raw::NRF_CLOCK_LF_ACCURACY_500_PPM as u8,
        }),
        conn_gap: Some(raw::ble_gap_conn_cfg_t {
            conn_count: 1,
            event_length: 24,
        }),
        conn_gatt: Some(raw::ble_gatt_conn_cfg_t { att_mtu: 256 }),
        gatts_attr_tab_size: Some(raw::ble_gatts_cfg_attr_tab_size_t {
            attr_tab_size: raw::BLE_GATTS_ATTR_TAB_SIZE_DEFAULT,
        }),
        gap_role_count: Some(raw::ble_gap_cfg_role_count_t {
            adv_set_count: 1,
            periph_role_count: 1,
            central_role_count: 0,
            central_sec_count: 0,
            _bitfield_1: raw::ble_gap_cfg_role_count_t::new_bitfield_1(0),
        }),
        gap_device_name: Some(raw::ble_gap_cfg_device_name_t {
            p_value: b"ProbeRust" as *const u8 as _,
            current_len: 9,
            max_len: 9,
            write_perm: unsafe { core::mem::zeroed() },
            _bitfield_1: raw::ble_gap_cfg_device_name_t::new_bitfield_1(
                raw::BLE_GATTS_VLOC_STACK as u8,
            ),
        }),
        ..Default::default()
    };

    let sd = Softdevice::enable(&config);
    spawner.spawn(softdevice_task(sd).unwrap());

    static ADV_DATA: LegacyAdvertisementPayload = LegacyAdvertisementBuilder::new()
        .flags(&[Flag::GeneralDiscovery, Flag::LE_Only])
        .services_16(ServiceList::Complete, &[ServiceUuid16::HEALTH_THERMOMETER])
        .full_name("ProbeRust")
        .build();
    static SCAN_DATA: LegacyAdvertisementPayload = LegacyAdvertisementBuilder::new().build();

    let mut advertising = peripheral::Config::default();
    advertising.interval = 50;
    let advertisement = peripheral::NonconnectableAdvertisement::ScannableUndirected {
        adv_data: &ADV_DATA,
        scan_data: &SCAN_DATA,
    };

    // Runs until the watchdog puts the board back in the bootloader.
    let _ = peripheral::advertise(sd, advertisement, &advertising).await;
    loop {
        cortex_m::asm::nop();
    }
}
