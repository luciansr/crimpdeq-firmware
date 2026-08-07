//! Progressor BLE service over TrouBLE, and the controller it runs on.
//!
//! BLE here is **TrouBLE over `nrf-sdc`**, not the factory S140 image sitting
//! below this application on flash. Nordic's controller is linked as an
//! ordinary static library, so the application owns the chip: no MBR
//! interrupt-forwarding seam, no peripherals turning restricted mid-boot, no
//! LFCLK arbitration. That image is left in place and never enabled — the
//! factory bootloader still launches this application from `0x27000`, so USB
//! DFU flashing is unaffected. `HANDOFF_NRF52840.md` records the two probes
//! that settled the choice.

use embassy_nrf::{Peri, bind_interrupts, peripherals, rng::Rng};
use nrf_mpsl::{MultiprotocolServiceLayer, Peripherals as MpslPeripherals, raw as mpsl_raw};
use nrf_sdc::{Mem, Peripherals as SdcPeripherals, SoftdeviceController};
use static_cell::StaticCell;
use trouble_host::prelude::*;

use crate::progressor::{CONTROL_POINT_MAX_PAYLOAD_SIZE, DataPoint};

/// One connection at a time. Measurement state, tare and RFD are all global to
/// the device, so a second client would be sharing them whether it meant to or
/// not.
const CONNECTIONS_MAX: usize = 1;
/// One L2CAP channel per connection.
const L2CAP_CHANNELS_MAX: usize = 1;

/// Memory pool for the controller. The builder reports a shortfall rather than
/// corrupting, so this is checked at startup rather than guessed at.
const SDC_MEM_SIZE: usize = 4096;

/// Progressor service UUID, in BLE little-endian byte order.
const PROGRESSOR_SERVICE_UUID_LE: [u8; 16] = [
    0x57, 0xad, 0xfe, 0x4f, 0xd3, 0x13, 0xcc, 0x9d, 0xc9, 0x40, 0xa6, 0x1e, 0x01, 0x17, 0x4e, 0x7e,
];

/// The Progressor GATT server: one vendor service, nothing else.
#[gatt_server]
pub struct Server {
    pub progressor: ProgressorService,
}

/// Tindeq Progressor-compatible service.
///
/// `data_point` carries every notification the device sends — measurements and
/// command responses alike — and `control_point` receives commands. The write
/// characteristic accepts both write-with-response and write-without-response,
/// because real clients use both.
#[gatt_service(uuid = "7e4e1701-1ea6-40c9-9dcc-13d34ffead57")]
pub struct ProgressorService {
    #[characteristic(uuid = "7e4e1702-1ea6-40c9-9dcc-13d34ffead57", notify)]
    pub data_point: DataPoint,

    /// A fixed array rather than a `heapless::Vec`. Nothing forces it now that
    /// the whole graph is on heapless 0.9, but it costs nothing: the handler
    /// reads the raw bytes off the write event and never goes through the
    /// stored value, so a length-tracking type would only be dead weight.
    #[characteristic(
        uuid = "7e4e1703-1ea6-40c9-9dcc-13d34ffead57",
        write,
        write_without_response
    )]
    pub control_point: [u8; CONTROL_POINT_MAX_PAYLOAD_SIZE],
}

/// Peripherals the BLE stack takes exclusive ownership of.
///
/// Named rather than passed loose so the split is visible at the call site:
/// MPSL owns RTC0, TIMER0, TEMP and PPI channels 19/30/31, which is exactly why
/// the firmware's own time driver is on RTC1.
pub struct BleP<'d> {
    pub rtc0: Peri<'d, peripherals::RTC0>,
    pub timer0: Peri<'d, peripherals::TIMER0>,
    pub temp: Peri<'d, peripherals::TEMP>,
    pub rng: Peri<'d, peripherals::RNG>,
    pub ppi_ch17: Peri<'d, peripherals::PPI_CH17>,
    pub ppi_ch18: Peri<'d, peripherals::PPI_CH18>,
    pub ppi_ch19: Peri<'d, peripherals::PPI_CH19>,
    pub ppi_ch20: Peri<'d, peripherals::PPI_CH20>,
    pub ppi_ch21: Peri<'d, peripherals::PPI_CH21>,
    pub ppi_ch22: Peri<'d, peripherals::PPI_CH22>,
    pub ppi_ch23: Peri<'d, peripherals::PPI_CH23>,
    pub ppi_ch24: Peri<'d, peripherals::PPI_CH24>,
    pub ppi_ch25: Peri<'d, peripherals::PPI_CH25>,
    pub ppi_ch26: Peri<'d, peripherals::PPI_CH26>,
    pub ppi_ch27: Peri<'d, peripherals::PPI_CH27>,
    pub ppi_ch28: Peri<'d, peripherals::PPI_CH28>,
    pub ppi_ch29: Peri<'d, peripherals::PPI_CH29>,
    pub ppi_ch30: Peri<'d, peripherals::PPI_CH30>,
    pub ppi_ch31: Peri<'d, peripherals::PPI_CH31>,
}

/// Resource pool for the TrouBLE host.
///
/// The controller type is part of the pool's own type — the host is stored
/// inside it — so this names our concrete `SoftdeviceController`. It is only
/// ever `'static`: the pool lives in a `StaticCell` and the tasks that take
/// pieces of the stack outlive `main`.
pub type Resources = HostResources<
    SoftdeviceController<'static>,
    DefaultPacketPool,
    CONNECTIONS_MAX,
    L2CAP_CHANNELS_MAX,
>;

bind_interrupts!(struct Irqs {
    // MPSL's high-priority handlers must sit above everything the application
    // binds, which is why every peripheral IRQ in `main` is set to P3.
    EGU0_SWI0 => nrf_mpsl::LowPrioInterruptHandler;
    CLOCK_POWER => nrf_mpsl::ClockInterruptHandler;
    RADIO => nrf_mpsl::HighPrioInterruptHandler;
    TIMER0 => nrf_mpsl::HighPrioInterruptHandler;
    RTC0 => nrf_mpsl::HighPrioInterruptHandler;
    RNG => embassy_nrf::rng::InterruptHandler<peripherals::RNG>;
});

/// Bring up MPSL and the SoftDevice Controller.
///
/// Returns the controller, for [`trouble_host::new`], and the MPSL handle,
/// whose `run()` the caller must spawn.
///
/// The radio interrupts are bound here rather than in `main` so the split is
/// enforced by the module boundary: these five belong to the BLE stack and
/// nothing else may claim them.
pub fn init_controller<'d>(
    p: BleP<'d>,
) -> (
    SoftdeviceController<'d>,
    &'static MultiprotocolServiceLayer<'d>,
) {
    // The calibrated internal RC, **not** the board's 32.768 kHz crystal.
    //
    // The crystal is fitted, but `embassy_nrf::init` has already started LFCLK
    // from the RC by the time this runs, and `LFCLKSRC` cannot be changed while
    // the clock is running. Asking for the crystal means asking the stack to
    // select a source it cannot — the exact trap the S140 attempt fell into,
    // where `sd_softdevice_enable` simply never returned. 500 ppm with periodic
    // calibration is well inside the BLE specification.
    let lfclk = mpsl_raw::mpsl_clock_lfclk_cfg_t {
        source: mpsl_raw::MPSL_CLOCK_LF_SRC_RC as u8,
        rc_ctiv: 16,
        rc_temp_ctiv: 2,
        accuracy_ppm: mpsl_raw::MPSL_WORST_CLOCK_ACCURACY_PPM as u16,
        // The HAL left `EVENTS_LFCLKSTARTED` set, which is the state MPSL's own
        // wait checks for, so this returns immediately rather than blocking.
        skip_wait_lfclk_started: false,
    };

    static MPSL: StaticCell<MultiprotocolServiceLayer> = StaticCell::new();
    let mpsl = MPSL.init(
        MultiprotocolServiceLayer::new(
            MpslPeripherals::new(p.rtc0, p.timer0, p.temp, p.ppi_ch19, p.ppi_ch30, p.ppi_ch31),
            Irqs,
            lfclk,
        )
        .expect("MPSL init"),
    );

    static RNG: StaticCell<Rng<'static, embassy_nrf::mode::Async>> = StaticCell::new();
    let rng = RNG.init(Rng::new(p.rng, Irqs));

    static SDC_MEM: StaticCell<Mem<SDC_MEM_SIZE>> = StaticCell::new();
    // `support_*` are infallible; only `sdc_init` and the config setters report.
    let controller = nrf_sdc::Builder::new()
        .expect("SDC builder")
        .support_adv()
        .support_peripheral()
        .peripheral_count(CONNECTIONS_MAX as u8)
        .expect("SDC peripheral count")
        .build(
            SdcPeripherals::new(
                p.ppi_ch17, p.ppi_ch18, p.ppi_ch20, p.ppi_ch21, p.ppi_ch22, p.ppi_ch23, p.ppi_ch24,
                p.ppi_ch25, p.ppi_ch26, p.ppi_ch27, p.ppi_ch28, p.ppi_ch29,
            ),
            rng,
            mpsl,
            SDC_MEM.init(Mem::new()),
        )
        .expect("SDC build");

    (controller, mpsl)
}

/// Advertising payload: flags plus the local name.
///
/// The 128-bit service UUID does not fit alongside the name in a 31-byte legacy
/// advertisement, so it goes in the scan response — which is where a scanner
/// filtering by service looks anyway. This is the same split the S140 version
/// used, and what the HIL client and the phone apps already expect.
pub fn advertising_data(name: &str, out: &mut [u8]) -> usize {
    AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::CompleteLocalName(name.as_bytes()),
        ],
        out,
    )
    .expect("advertising data fits")
}

/// Scan response carrying the Progressor service UUID.
pub fn scan_response_data(out: &mut [u8]) -> usize {
    AdStructure::encode_slice(
        &[AdStructure::CompleteServiceUuids128(&[
            PROGRESSOR_SERVICE_UUID_LE,
        ])],
        out,
    )
    .expect("scan response fits")
}
