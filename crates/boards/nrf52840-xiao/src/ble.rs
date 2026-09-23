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

use crimpdeq_core::{
    app::control::Step as ControlStep,
    platform::{Clock, Link, StateCell},
};
use defmt::{debug, error, info, warn};
use embassy_futures::select::{Either, select};
use embassy_nrf::{Peri, bind_interrupts, peripherals, rng::Rng};
use embassy_time::{Duration, Timer};
use nrf_mpsl::{
    Flash,
    MultiprotocolServiceLayer,
    Peripherals as MpslPeripherals,
    SessionMem,
    raw as mpsl_raw,
};
use nrf_sdc::{Mem, Peripherals as SdcPeripherals, SoftdeviceController};
use static_cell::StaticCell;
use trouble_host::prelude::*;

use crate::progressor::{CONTROL_POINT_MAX_PAYLOAD_SIZE, DataPoint, DataPointChannels};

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
    /// Owned by MPSL's timeslot flash, so calibration writes never stall the
    /// radio. See `storage.rs`.
    pub nvmc: Peri<'d, peripherals::NVMC>,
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
    Flash<'d>,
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

    // One timeslot session, for calibration flash writes (`nrf_mpsl::Flash`).
    static SESSION_MEM: StaticCell<SessionMem<1>> = StaticCell::new();
    static MPSL: StaticCell<MultiprotocolServiceLayer> = StaticCell::new();
    let mpsl = MPSL.init(
        MultiprotocolServiceLayer::with_timeslots(
            MpslPeripherals::new(p.rtc0, p.timer0, p.temp, p.ppi_ch19, p.ppi_ch30, p.ppi_ch31),
            Irqs,
            lfclk,
            SESSION_MEM.init(SessionMem::new()),
        )
        .expect("MPSL init"),
    );
    let flash = Flash::take(mpsl, p.nvmc);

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

    (controller, mpsl, flash)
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

// ---------------------------------------------------------------------------
// Serving clients.
// ---------------------------------------------------------------------------

/// One live GATT connection, as the application's [`Link`].
///
/// Borrows the connection rather than owning it, deliberately.
/// `GattConnection` disconnects when it is dropped, so moving it in here would
/// tie the link's lifetime to a type the application holds — and the
/// application has no reason to know that dropping a value hangs up on a
/// client. `serve` below owns it for exactly as long as the connection lasts.
struct NrfLink<'stack, 'server> {
    conn: &'stack GattConnection<'stack, 'server, DefaultPacketPool>,
}

impl Link for NrfLink<'_, '_> {
    async fn next_command(&self, buffer: &mut [u8]) -> Option<usize> {
        loop {
            match self.conn.next().await {
                GattConnectionEvent::Disconnected { reason } => {
                    info!("Device disconnected: {:?}", defmt::Debug2Format(&reason));
                    return None;
                }
                GattConnectionEvent::Gatt { event } => {
                    // `with_data` lends the payload for the duration of the
                    // closure rather than handing out a reference: the bytes live
                    // in the connection's packet, which is recycled as soon as
                    // the event is accepted below. Copying out is what lets the
                    // application see a plain `&[u8]`.
                    let length = match &event {
                        GattEvent::Write(write) => write.with_data(|_offset, data| {
                            let length = data.len().min(buffer.len());
                            buffer[..length].copy_from_slice(&data[..length]);
                            Some(length)
                        }),
                        _ => None,
                    };
                    // Accept before the answer is queued: the ATT response and
                    // the notification are separate transactions, and holding the
                    // former until the latter is ready would stall the link.
                    match event.accept() {
                        Ok(reply) => reply.send().await,
                        Err(error) => warn!("GATT reply failed: {:?}", defmt::Debug2Format(&error)),
                    }
                    if let Some(length) = length {
                        return Some(length);
                    }
                }
                _ => {}
            }
        }
    }
}

/// Advertise, accept one client at a time, and serve it until the link ends.
///
/// Everything concrete stays here — `GattConnection`, the attribute server, the
/// packet pool — because that is where `trouble-host`'s type parameters live.
/// What crosses the boundary is [`Link`], which is bytes.
///
/// Never returns: a device that stopped advertising is indistinguishable from a
/// dead one, so this loop is the program's steady state.
pub async fn serve<S, C>(
    mut peripheral: Peripheral<'static, SoftdeviceController<'static>, DefaultPacketPool>,
    server: &'static Server<'static>,
    channels: &'static DataPointChannels,
    device_name: &str,
    state: S,
    clock: C,
    // Forwarded, never interpreted. What a client's `Shutdown` means is an
    // application choice; this crate only knows which bytes arrived. Same
    // arrangement as `BuildInfo`.
    on_shutdown: crimpdeq_core::progressor::state::OnShutdown,
) -> !
where
    S: StateCell + Copy,
    C: Clock,
{
    let mut adv_data = [0u8; 31];
    let adv_len = advertising_data(device_name, &mut adv_data);
    let mut scan_data = [0u8; 31];
    let scan_len = scan_response_data(&mut scan_data);

    crate::diag!("boot: complete, advertising as {}", device_name);

    loop {
        let advertiser = match peripheral
            .advertise(
                &AdvertisementParameters::default(),
                Advertisement::ConnectableScannableUndirected {
                    adv_data: &adv_data[..adv_len],
                    scan_data: &scan_data[..scan_len],
                },
            )
            .await
        {
            Ok(advertiser) => advertiser,
            Err(error) => {
                error!("BLE advertising error: {:?}", defmt::Debug2Format(&error));
                crate::diag!("ble: advertising error, retrying");
                Timer::after(Duration::from_secs(1)).await;
                continue;
            }
        };

        let conn = match advertiser.accept().await {
            Ok(conn) => conn,
            Err(error) => {
                error!("BLE accept error: {:?}", defmt::Debug2Format(&error));
                continue;
            }
        };
        let conn = match conn.with_attribute_server(server) {
            Ok(conn) => conn,
            Err(error) => {
                error!("Attribute server error: {:?}", defmt::Debug2Format(&error));
                continue;
            }
        };

        info!("BLE connection established");
        crate::diag!("ble: connected");
        channels.clear();
        let now = clock.now_ms();
        state.with_mut(|state| state.on_ble_connected(now));

        // Run until either half ends, then return to advertising.
        //
        // Which one ended matters and used to be discarded. `select` completes
        // on *either* future and the loop then drops the connection — so an
        // early return in the notification path tears down a link the central
        // still considers healthy, and from outside that is indistinguishable
        // from the client disconnecting. Naming the arm is what separates "the
        // app went away" from "we hung up on it".
        //
        // The `select` is here rather than in the application because which arm
        // won is a property of this transport, and because a port for the
        // notification half would have to hand every packet across the boundary
        // at up to 45 a second to buy no policy at all.
        let link = NrfLink { conn: &conn };
        match select(
            crimpdeq_core::app::control::serve(
                link,
                state,
                clock,
                channels,
                on_shutdown,
                log_command,
            ),
            notifications(server, &conn, channels),
        )
        .await
        {
            Either::First(_) => {
                info!("Link ended: GATT event task returned");
                crate::diag!("ble: disconnected (GATT event task returned)");
            }
            Either::Second(_) => {
                warn!("Link ended: notification task returned, we dropped the link");
                crate::diag!("ble: disconnected (we dropped the link)");
            }
        }

        channels.clear();
        let now = clock.now_ms();
        state.with_mut(|state| {
            state.stop_measurement(now);
            state.on_ble_disconnected(now);
            // Info, not debug: this pairs with "BLE connection established"
            // above, and the two together are how a flapping link is diagnosed.
            // Hiding the closing half behind debug meant a capture showed six
            // connections and no disconnections, which reads as six clients.
            info!("BLE connection closed, inactivity timer restarted");
        });
    }
}

/// Report what a command did.
///
/// `crimpdeq-core` has no logger, so it hands each outcome back here. These are
/// the same lines the handler emitted before it moved: "which opcode arrived" is
/// how ISSUES.md section 2 was diagnosed, and a rejection that says nothing is
/// indistinguishable from a command that did nothing.
fn log_command(step: ControlStep) {
    match step {
        ControlStep::Handled(op_code) | ControlStep::Answered(op_code) => {
            info!(
                "Control Point Received: {:?}",
                defmt::Debug2Format(&op_code)
            );
        }
        ControlStep::AnswerDropped(op_code) => error!(
            "Control response queue full, answer to {:?} lost",
            defmt::Debug2Format(&op_code)
        ),
        ControlStep::Rejected(reason) => {
            error!(
                "Control Point: invalid payload for {:?}",
                defmt::Debug2Format(&reason)
            )
        }
        ControlStep::Unknown(byte) => warn!("Ignoring unsupported OpCode: {:#x}", byte),
        ControlStep::Empty => warn!("Control Point write with empty payload"),
    }
}

/// Drain both queues into notifications for as long as the link lives.
///
/// Stays here rather than moving into the application: it is four lines with no
/// policy in them, and a port for it would have to copy every packet across the
/// boundary at up to 45 notifications a second.
async fn notifications(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, DefaultPacketPool>,
    channels: &'static DataPointChannels,
) {
    loop {
        let data_point = channels.receive().await;
        debug!("Sending Data Point: {:?}", data_point);

        // `store: false` — the data point is notify-only, never read, so writing
        // each packet back into the attribute table would be pure overhead at up
        // to 45 notifications a second.
        if let Err(error) = server
            .progressor
            .data_point
            .notify(conn, &data_point, false)
            .await
        {
            // There is no separate "out of resources" status to back off on —
            // TrouBLE applies backpressure by awaiting — so any error here means
            // the link is gone.
            warn!(
                "Data notification failed: {:?}",
                defmt::Debug2Format(&error)
            );
            return;
        }
    }
}
