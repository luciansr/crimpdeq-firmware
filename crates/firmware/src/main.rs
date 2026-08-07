#![no_std]
#![no_main]

use core::cell::RefCell;

use crimpdeq_core::{
    platform::{Clock, Indicator, PacketSink, StateCell},
    progressor::Response,
    resample::Decimator,
    sensor::LoadCell,
    status::{DeviceStatus, StatusSnapshot},
};
use critical_section::Mutex;
use defmt::{debug, error, info, warn};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
#[cfg(feature = "usb-diag")]
use embassy_nrf::usb::vbus_detect::SoftwareVbusDetect;
use embassy_nrf::{
    bind_interrupts,
    config::Config as NrfConfig,
    interrupt::{InterruptExt, Priority},
    peripherals,
    saadc::{self, ChannelConfig, Config as SaadcConfig, Saadc},
};
use embassy_time::{Duration, Timer};
use nrf_mpsl::MultiprotocolServiceLayer;
use nrf_sdc::SoftdeviceController;
use trouble_host::prelude::*;

/// Panics are retained across a reset and reported over USB on the next boot.
///
/// A spinning panic handler is indistinguishable from a hang once the LED is
/// the only instrument, and it takes the console down with it. Resetting into
/// safe mode means the message reaches a host that was not even attached when
/// the panic happened. See `usb_diag`.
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
/// indistinguishable from a dozen other failures, which is what makes it worth
/// a handler of its own.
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
/// Resetting is the aggressive choice, and deliberate: on this branch an
/// unexpected IRQ is a bug in the interrupt-priority split between the
/// application and S140, and it should be read out rather than hung on. If a
/// benign one ever shows up, the report names its number.
#[cortex_m_rt::exception]
unsafe fn DefaultHandler(irqn: i16) -> ! {
    usb_diag::retain_fault_and_reset(format_args!("unhandled interrupt {irqn}"))
}

// Both sleeps this binary can request — the low-battery shutdown and the idle
// timeout — are compiled out of a test-mode build, which is on a bench and must
// not strand itself. A client's explicit Shutdown still sleeps; it goes through
// `progressor.rs`.
#[cfg(not(feature = "test-mode"))]
use crate::progressor::SleepReason;
use crate::{
    ble::{BleP, Resources, Server, advertising_data, init_controller, scan_response_data},
    progressor::{
        CalibrationPoint,
        ControlOpCode,
        DataPointChannels,
        DeviceState,
        MAX_CALIBRATION_POINTS,
        MeasurementTaskStatus,
        RfdMode,
        SleepState,
        WeightMeasurementBatch,
    },
    rates::{
        ADC_RATE_HZ,
        DATA_POINT_QUEUE_DEPTH,
        DECIMATION_RATIO,
        PACKETS_PER_SECOND,
        REPORT_RATE_HZ,
        SAMPLES_PER_PACKET,
    },
};

pub mod ble;
pub mod board;
#[cfg(feature = "sensor-hx711")]
pub mod hx711;
pub mod platform;
pub mod progressor;
pub mod rates;
pub mod sensor;
#[cfg(feature = "status-led")]
pub mod status_led;
pub mod storage;
pub mod usb_diag;

bind_interrupts!(struct Irqs {
    SAADC => saadc::InterruptHandler;
    TWISPI0 => embassy_nrf::twim::InterruptHandler<peripherals::TWISPI0>;
    SPIM3 => embassy_nrf::spim::InterruptHandler<peripherals::SPI3>;
    USBD => embassy_nrf::usb::InterruptHandler<peripherals::USBD>;
});

// Helper macro for static allocation
macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write($val);
        x
    }};
}

/// Static tracking the state of the device.
///
/// The identity fields start as placeholders and are replaced at boot; see
/// `device_id` in `main`.
static DEVICE_STATE: Mutex<RefCell<DeviceState>> = Mutex::new(RefCell::new(DeviceState::new()));

/// The shared device state, as a [`StateCell`] port.
///
/// Zero-sized — the state is the static above — so this is a name for the port,
/// not a handle with anything in it. Everything below goes through it rather
/// than touching `DEVICE_STATE` directly, which is what makes these loops
/// movable into `crimpdeq-core` in the next step.
const STATE: platform::SharedState = platform::SharedState;

/// The board clock, as a [`Clock`] port.
const CLOCK: platform::BoardClock = platform::BoardClock;

/// Factory-programmed 64-bit nRF device ID, shortened to the six bytes used by
/// the Progressor protocol and by our static-random BLE address.
fn nrf_device_id() -> [u8; crimpdeq_core::progressor::DEVICE_ID_SIZE] {
    // DEVICEID[0..=1] are read-only FICR words at these addresses on nRF52840.
    // Volatile access is required because this is memory-mapped hardware.
    let low = unsafe { core::ptr::read_volatile(0x1000_0060 as *const u32) };
    let high = unsafe { core::ptr::read_volatile(0x1000_0064 as *const u32) };
    let mut id = [0u8; crimpdeq_core::progressor::DEVICE_ID_SIZE];
    id[..4].copy_from_slice(&low.to_le_bytes());
    id[4..].copy_from_slice(&high.to_le_bytes()[..2]);
    id
}

fn nrf_config() -> NrfConfig {
    // Only the interrupt priorities are changed, matching every `nrf-softdevice`
    // example. Two reasons the clocks are left alone:
    //
    // S140 owns `CLOCK` once enabled, and it is told to run LFCLK from the
    // board's 32.768 kHz crystal in `ble.rs` — configuring the same clock from
    // the application first is the arrangement Nordic does not support.
    //
    // And `embassy_nrf::init` starts each configured source with an unbounded
    // `while events_*started == 0 {}`. A crystal that does not start is then an
    // unbreakable hang before any diagnostic exists, which is the failure mode
    // this port has been chasing. The defaults use the internal oscillators,
    // which cannot fail to start; `usb_diag::start_hfxo` brings the crystal up
    // for USBD separately, with a bounded wait.
    //
    // S140 owns priorities 0, 1 and 4. Keep every Embassy interrupt below them.
    let mut config = NrfConfig::default();
    config.gpiote_interrupt_priority = Priority::P2;
    config.time_interrupt_priority = Priority::P2;
    config
}

/// Run the multiprotocol service layer.
///
/// MPSL arbitrates the radio and must keep running for the controller to make
/// any progress at all; nothing else in the firmware may block it.
#[embassy_executor::task]
async fn mpsl_task(mpsl: &'static MultiprotocolServiceLayer<'static>) -> ! {
    mpsl.run().await
}

/// Drive the TrouBLE host.
///
/// Separate from the connection loop on purpose: the host has to be polled
/// continuously, including while the peripheral is between connections, or
/// advertising never starts.
#[embassy_executor::task]
async fn ble_task(mut runner: Runner<'static, SoftdeviceController<'static>, DefaultPacketPool>) {
    if let Err(error) = runner.run().await {
        error!("BLE host runner stopped: {:?}", defmt::Debug2Format(&error));
    }
}

/// Blink the onboard RGB forever while the console waits for a `dfu` or
/// `clear`.
///
/// Deliberately drives the GPIOs directly rather than going through the PWM
/// status LED: safe mode exists because something in normal startup broke, so
/// it must not depend on anything normal startup sets up. The two reasons get
/// different colours so a glance separates "it panicked" from "it hung" —
/// though the console says so in words, which is the point of having one.
#[cfg(feature = "status-led")]
async fn safe_mode_forever(
    red: &mut embassy_nrf::gpio::Output<'_>,
    green: &mut embassy_nrf::gpio::Output<'_>,
    blue: &mut embassy_nrf::gpio::Output<'_>,
    reason: usb_diag::SafeModeReason,
) -> ! {
    // If USB is itself what broke, no console will ever attach and the board
    // parks in the factory bootloader instead — reachable by the flashing tool
    // with no button press. This call does not return in that case.
    #[cfg(feature = "usb-diag")]
    usb_diag::safe_mode_bootloader_fallback(Duration::from_secs(20)).await;

    // Active low: `set_low` lights the channel.
    green.set_high();
    loop {
        usb_diag::feed_watchdog();
        red.set_low();
        if reason != usb_diag::SafeModeReason::Panic {
            blue.set_low();
        }
        Timer::after(Duration::from_millis(120)).await;
        red.set_high();
        blue.set_high();
        Timer::after(Duration::from_millis(120)).await;
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    // Before the HAL, because a spin inside `embassy_nrf::init` — waiting on a
    // crystal that never starts, say — leaves no executor to recover with. The
    // watchdog is the only thing that survives that, and it is what makes a
    // board that stops executing recoverable without touching it.
    #[cfg(feature = "usb-diag")]
    usb_diag::arm_boot_watchdog();

    // `mut` is needed only by the configurations whose pin macros borrow it
    // mutably (test mode with the status LED); a real-sensor build does not, and
    // would otherwise warn. Which one is right depends on the feature set, so
    // neither spelling is unconditionally correct.
    #[allow(unused_mut)]
    let mut peripherals = embassy_nrf::init(nrf_config());

    // Classify this reset before anything that can panic or hang, and arm the
    // marker that turns a hang into a diagnosis after the next reset.
    let boot = usb_diag::begin_boot();
    usb_diag::set_stage(usb_diag::Stage::HalInit);
    // Arm the reset trap here, not where safe mode actually runs. Safe mode is
    // reached *after* `Softdevice::enable`, so a hang inside that call never
    // gets there — the watchdog resets, the next boot hangs identically, and
    // the board loops forever instead of parking somewhere reachable. Arming
    // on the decision rather than at the destination is what makes a second
    // failed boot land in the bootloader whatever the failure was.
    #[cfg(feature = "usb-diag")]
    if matches!(boot, usb_diag::BootDecision::SafeMode(_)) {
        usb_diag::arm_bootloader_on_reset();
    }

    // Peripheral drivers do not select their own NVIC priority. Configure all
    // optional driver IRQs before any of them is enabled.
    embassy_nrf::interrupt::SAADC.set_priority(Priority::P3);
    embassy_nrf::interrupt::TWISPI0.set_priority(Priority::P3);
    embassy_nrf::interrupt::SPIM3.set_priority(Priority::P3);
    embassy_nrf::interrupt::USBD.set_priority(Priority::P3);

    // Drive the onboard active-low RGB directly during startup. This keeps the
    // diagnostic independent of both PWM drivers and of MPSL's not-yet-ready
    // critical-section implementation.
    #[cfg(feature = "status-led")]
    let (mut startup_red, mut startup_green, mut startup_blue) = {
        use embassy_nrf::gpio::{Level, Output, OutputDrive};

        (
            Output::new(
                peripherals.P0_26.reborrow(),
                Level::Low,
                OutputDrive::Standard,
            ),
            Output::new(
                peripherals.P0_30.reborrow(),
                Level::High,
                OutputDrive::Standard,
            ),
            Output::new(
                peripherals.P0_06.reborrow(),
                Level::High,
                OutputDrive::Standard,
            ),
        )
    };

    // Resolve this device's identity once and derive the advertised name and
    // static-random BLE address from the same six bytes.
    let device_id = crimpdeq_core::progressor::parse_device_id(env!("DEVICE_ID"))
        .filter(|id| !crimpdeq_core::progressor::is_placeholder_device_id(id))
        .unwrap_or_else(nrf_device_id);
    STATE.with_mut(|state| {
        state.device_id = device_id;
        // The version is a build variable of *this* crate, so `crimpdeq-core`
        // cannot read it with `env!`. Resolve it once, here, next to the
        // identity it is reported alongside.
        state.app_version = env!("DEVICE_VERSION_NUMBER").as_bytes();
    });

    let name_buffer = mk_static!(
        [u8; crimpdeq_core::progressor::DEVICE_NAME_SIZE],
        [0u8; crimpdeq_core::progressor::DEVICE_NAME_SIZE]
    );
    let device_name: &'static str =
        crimpdeq_core::progressor::format_device_name(&device_id, name_buffer);
    info!("Device: {} (id {:02x})", device_name, device_id);

    usb_diag::set_stage(usb_diag::Stage::Identity);

    // Persist what the *previous* boot managed to record, while NVMC is still
    // ours. Once S140 is enabled this page cannot be written directly, so this
    // is the only window — and it is what makes a failure readable when USB,
    // BLE and every other channel are down. Read it with:
    //   cargo run -p crimpdeq-hil --bin journal
    #[cfg(feature = "usb-diag")]
    usb_diag::journal::write_previous_boot();

    // VBUS must be sampled *before* S140 is enabled and takes `POWER` over.
    // Reading a SoftDevice-restricted register afterwards returns zero, which
    // would look exactly like an unplugged board.
    #[cfg(feature = "usb-diag")]
    let initial_vbus = usb_diag::read_vbus();

    // Bring the BLE stack up before anything that awaits.
    //
    // Less critical than it was under S140 — with no SoftDevice, interrupts
    // reach the application from reset — but the ordering is kept because the
    // controller wants the radio peripherals before anything else claims them,
    // and because a failure here is the one worth seeing first.
    usb_diag::set_stage(usb_diag::Stage::ControllerInit);
    let (controller, mpsl) = init_controller(BleP {
        rtc0: peripherals.RTC0,
        timer0: peripherals.TIMER0,
        temp: peripherals.TEMP,
        rng: peripherals.RNG,
        ppi_ch17: peripherals.PPI_CH17,
        ppi_ch18: peripherals.PPI_CH18,
        ppi_ch19: peripherals.PPI_CH19,
        ppi_ch20: peripherals.PPI_CH20,
        ppi_ch21: peripherals.PPI_CH21,
        ppi_ch22: peripherals.PPI_CH22,
        ppi_ch23: peripherals.PPI_CH23,
        ppi_ch24: peripherals.PPI_CH24,
        ppi_ch25: peripherals.PPI_CH25,
        ppi_ch26: peripherals.PPI_CH26,
        ppi_ch27: peripherals.PPI_CH27,
        ppi_ch28: peripherals.PPI_CH28,
        ppi_ch29: peripherals.PPI_CH29,
        ppi_ch30: peripherals.PPI_CH30,
        ppi_ch31: peripherals.PPI_CH31,
    });
    spawner.spawn(mpsl_task(mpsl).unwrap());
    usb_diag::set_stage(usb_diag::Stage::ControllerReady);
    #[cfg(feature = "status-led")]
    {
        startup_red.set_high();
        startup_green.set_low();
    }

    // A static-random address derived from the same six bytes as the advertised
    // name, so the address and the ID a client reads back describe one device.
    let mut address_seed = device_id;
    address_seed[5] |= 0xC0;
    static RESOURCES: static_cell::StaticCell<Resources> = static_cell::StaticCell::new();
    // The stack has to outlive the runner and peripheral handles borrowed from
    // it, and the runner is handed to a task — so it is `'static` too, not a
    // local. `runner()` may be called exactly once, which is why it goes
    // straight into the spawn.
    static STACK: static_cell::StaticCell<
        Stack<'static, SoftdeviceController<'static>, DefaultPacketPool>,
    > = static_cell::StaticCell::new();
    let stack = STACK.init(
        trouble_host::new(controller, RESOURCES.init(Resources::new()))
            .set_random_address(Address::random(address_seed))
            .build(),
    );
    spawner.spawn(ble_task(stack.runner()).unwrap());
    let mut peripheral = stack.peripheral();

    let server = Server::new_default(device_name).expect("Progressor GATT registration failed");
    // Here, not two hundred lines below. The checkpoint used to sit after the
    // console had started and claim the GATT server as its milestone, which
    // made a hang in the USB block look like a hang in GATT registration.
    usb_diag::set_stage(usb_diag::Stage::GattRegistered);

    #[cfg(feature = "usb-diag")]
    {
        static VBUS: static_cell::StaticCell<SoftwareVbusDetect> = static_cell::StaticCell::new();
        let vbus: &'static SoftwareVbusDetect =
            VBUS.init(SoftwareVbusDetect::new(initial_vbus.0, initial_vbus.1));
        spawner.spawn(usb_diag::vbus_poll_task(vbus, initial_vbus).unwrap());
        // MPSL stops HFXO whenever the radio is idle; USBD cannot run without
        // it, so the console holds a request open for the life of the program.
        usb_diag::hold_hfclk_for_usb(mpsl).await;
        let driver = embassy_nrf::usb::Driver::new(peripherals.USBD, Irqs, vbus);
        usb_diag::start(spawner, driver, device_name).expect("USB console task");
        spawner.spawn(usb_diag::watchdog_task().unwrap());
    }
    usb_diag::set_stage(usb_diag::Stage::UsbStarted);
    #[cfg(feature = "usb-diag")]
    diag!(
        "boot: vbus detected={} ready={}",
        initial_vbus.0,
        initial_vbus.1
    );

    diag!(
        "boot: crimpdeq {} ({})",
        device_name,
        env!("DEVICE_VERSION_NUMBER")
    );
    diag!(
        "boot: reset reason {}, previous boot reached stage {} ({})",
        usb_diag::reset_reason().describe(),
        usb_diag::previous_stage() as u8,
        usb_diag::previous_stage().describe()
    );
    diag!(
        "boot: sensor={} adc={}Hz report={}Hz ratio={} samples/packet={}",
        sensor::SENSOR_NAME,
        ADC_RATE_HZ,
        REPORT_RATE_HZ,
        DECIMATION_RATIO,
        SAMPLES_PER_PACKET
    );

    // A boot that panicked or hung comes back here. Running the console and
    // nothing else keeps the path that accepts `dfu` independent of whatever
    // broke, which is the whole point: a board that cannot boot must still be
    // flashable without touching it.
    if let usb_diag::BootDecision::SafeMode(reason) = boot {
        match reason {
            usb_diag::SafeModeReason::Panic => {
                diag!("SAFE MODE: the previous boot panicked");
                if let Some(report) = usb_diag::crash_report() {
                    diag!("panic: {}", report);
                }
            }
            usb_diag::SafeModeReason::Hang => diag!(
                "SAFE MODE: the previous boot never finished initializing (hang or reset \
                 mid-boot)"
            ),
            usb_diag::SafeModeReason::Watchdog => diag!(
                "SAFE MODE: the watchdog fired — the previous boot stopped executing \
                 {}",
                usb_diag::previous_stage().describe()
            ),
        }
        diag!("SAFE MODE: send 'dfu' to flash, or 'clear' to try booting again");
        #[cfg(feature = "status-led")]
        {
            safe_mode_forever(
                &mut startup_red,
                &mut startup_green,
                &mut startup_blue,
                reason,
            )
            .await
        }
        #[cfg(not(feature = "status-led"))]
        {
            core::future::pending::<()>().await;
            unreachable!()
        }
    }

    // Now that interrupts and timers work, give a monitor opened right after
    // flashing a moment to attach before the rest of startup scrolls past.
    //
    // Checkpointed separately because this is the *only* call a normal boot
    // makes that a safe-mode boot does not — safe mode parks above it — so it
    // is the one place a working console cannot vouch for.
    usb_diag::set_stage(usb_diag::Stage::HostWindow);
    #[cfg(feature = "usb-diag")]
    {
        let attached = usb_diag::wait_for_host(Duration::from_secs(3)).await;
        diag!(
            "boot: host {} attached",
            if attached { "is" } else { "is not" }
        );
    }

    embassy_futures::yield_now().await;
    usb_diag::set_stage(usb_diag::Stage::SensorsInit);
    diag!("boot: GATT server registered, BLE host running");

    #[cfg(feature = "status-led")]
    {
        startup_green.set_high();
        startup_blue.set_low();
    }

    // Only the page immediately below the factory bootloader is exposed to
    // calibration code; memory.x reserves it from the application image.
    let flash = storage::FlashStorage::new();

    // Construct the selected load-cell driver. The board module names the GPIOs;
    // the sensor module resolves `Sensor` to the concrete driver.
    #[cfg(feature = "sensor-hx711")]
    let load_cell = {
        use embassy_nrf::gpio::{Input, Level, Output, OutputDrive, Pull};
        let clock_pin = Output::new(
            board::hx711_clock_pin!(peripherals),
            Level::Low,
            OutputDrive::Standard,
        );
        let data_pin = Input::new(board::hx711_data_pin!(peripherals), Pull::None);
        sensor::Sensor::new(data_pin, clock_pin, embassy_time::Delay, flash)
    };
    #[cfg(feature = "sensor-nau7802")]
    let load_cell = {
        let i2c_buffer = mk_static!([u8; 16], [0u8; 16]);
        let i2c = embassy_nrf::twim::Twim::new(
            peripherals.TWISPI0,
            Irqs,
            board::i2c_sda!(peripherals),
            board::i2c_scl!(peripherals),
            embassy_nrf::twim::Config::default(),
            i2c_buffer,
        );
        sensor::Sensor::new(
            i2c,
            embassy_time::Delay,
            crimpdeq_core::sensor::nau7802::DEFAULT_ADDRESS,
            sensor::NAU_CONFIG,
            flash,
            storage::FlashStorage::SECTOR_SIZE,
        )
        .await
        .expect("NAU7802 initialization failed")
    };
    #[cfg(feature = "sensor-ads1220")]
    let load_cell = {
        use embassy_nrf::{
            gpio::{Input, Level, Output, OutputDrive, Pull},
            spim::{Config as SpiConfig, Frequency, MODE_1, Spim},
        };
        use embedded_hal_bus::spi::ExclusiveDevice;
        let mut spi_config = SpiConfig::default();
        spi_config.frequency = Frequency::M1;
        spi_config.mode = MODE_1;
        let spi_bus = Spim::new(
            peripherals.SPI3,
            Irqs,
            board::spi_sck!(peripherals),
            board::spi_miso!(peripherals),
            board::spi_mosi!(peripherals),
            spi_config,
        );
        let cs = Output::new(
            board::spi_cs!(peripherals),
            Level::High,
            OutputDrive::Standard,
        );
        let spi_device = ExclusiveDevice::new(spi_bus, cs, embassy_time::Delay).unwrap();
        let drdy = Input::new(board::ads_drdy!(peripherals), Pull::Up);
        sensor::Sensor::new(
            spi_device,
            drdy,
            embassy_time::Delay,
            sensor::ADS_CONFIG,
            flash,
            storage::FlashStorage::SECTOR_SIZE,
        )
        .await
        .expect("ADS1220 initialization failed")
    };
    #[cfg(feature = "test-mode")]
    let load_cell = sensor::Sensor::new(crimpdeq_core::sensor::mock::MockLoadCell::new(
        sensor::STARTUP_WAVEFORM,
        ADC_RATE_HZ,
        flash,
        storage::FlashStorage::SECTOR_SIZE,
    ));

    // Announce the pipeline once, loudly. The test-mode banner is logged at
    // error level on purpose: it is the highest-visibility level defmt has, so
    // it survives a `DEFMT_LOG` set to anything at all, and a mocked build can
    // never be mistaken for a real one in a log capture.
    #[cfg(feature = "test-mode")]
    {
        error!("================================================");
        error!("  TEST MODE - the load cell is SIMULATED.");
        error!("  Readings are synthetic. Do NOT trust them.");
        error!("================================================");
    }
    info!(
        "Pipeline: ADC {} Hz -> report {} Hz (ratio {}), {} samples/packet, {} packets/s, \
         queue {} packets",
        ADC_RATE_HZ,
        REPORT_RATE_HZ,
        DECIMATION_RATIO,
        SAMPLES_PER_PACKET,
        PACKETS_PER_SECOND,
        DATA_POINT_QUEUE_DEPTH
    );
    if !crate::rates::REPORT_PERIOD_IS_WHOLE_US {
        warn!(
            "Report rate {} Hz is not a whole number of microseconds per sample; \
             timestamps stay drift-free but are not evenly spaced to the microsecond",
            REPORT_RATE_HZ
        );
    }

    // The XIAO's battery divider is enabled by holding P0.14 low. P0.31 is
    // AIN7_BAT; 12-bit SAADC with the internal reference and 1/6 gain has a
    // 3.6 V input range.
    let battery_enable = embassy_nrf::gpio::Output::new(
        board::battery_enable_pin!(peripherals),
        embassy_nrf::gpio::Level::Low,
        embassy_nrf::gpio::OutputDrive::Standard,
    );
    let mut battery_channel = ChannelConfig::single_ended(board::battery_gpio!(peripherals));
    battery_channel.reference = saadc::Reference::Internal;
    battery_channel.gain = saadc::Gain::Gain1_6;
    let mut battery_config = SaadcConfig::default();
    battery_config.resolution = saadc::Resolution::_12bit;
    battery_config.oversample = saadc::Oversample::Over8x;
    let battery_adc = Saadc::new(peripherals.SAADC, Irqs, battery_config, [battery_channel]);
    usb_diag::set_stage(usb_diag::Stage::SensorsReady);
    diag!("boot: sensor and battery ADC initialized");

    // Resolve this device's identity once, and derive everything from it.
    //
    // `DEVICE_ID` is a build variable that ships as a placeholder — twelve
    // identical nibbles, the same on every unconfigured board. When it is left
    // at that (or is malformed) the chip's own FICR device ID is used instead, which
    // is unique per board and is what a real product would use as its serial.
    //
    // The advertised name is then formatted from the same value, so the name and
    // the ID a client reads back describe the same device. They disagreed before:
    // the name said 7125 while the ID said AAAAAAAAAAAA, which is exactly the
    // kind of inconsistency an app can reject a device over.
    // Identity and the S140 GATT server were initialized before the sensors so
    // the SoftDevice event task could start as early as possible.
    #[cfg(feature = "status-led")]
    {
        startup_red.set_high();
        startup_green.set_high();
        startup_blue.set_high();
    }

    info!("Starting advertising and GATT service");
    // Data point channels for communication between tasks
    let channels = mk_static!(DataPointChannels, DataPointChannels::new());

    // Start inactivity tracking from boot so the device can auto-sleep if left unused.
    let now = CLOCK.now_ms();
    STATE.with_mut(|state| {
        state.on_ble_disconnected(now);
    });

    // Spawn tasks
    spawner.spawn(measurement_task(channels, load_cell).unwrap());
    spawner.spawn(battery_voltage_task(battery_adc, battery_enable, channels).unwrap());
    spawner.spawn(deep_sleep_task().unwrap());
    // Checkpointed because a spawned task that loops without a yielding `await`
    // starves the cooperative executor with no panic and no disconnect — the
    // failure mode that once killed the BLE link on ESP32. Recording after the
    // spawns separates "a task never started" from "a task started and ate the
    // executor", which look identical from outside.
    usb_diag::set_stage(usb_diag::Stage::TasksSpawned);
    diag!("boot: measurement, battery and sleep tasks spawned");

    // Build whatever this board indicates status with. The two arms are the
    // only `#[cfg]` the indicator still needs, and they are here rather than in
    // the loop because *which* device exists is the board's business — the
    // startup RGB also has to be released before `StatusLed` can claim the same
    // three pins, which is not something a policy loop should know about.
    #[cfg(feature = "status-led")]
    let indicator = {
        drop(startup_red);
        drop(startup_green);
        drop(startup_blue);
        status_led::StatusLed::new(
            peripherals.PWM0,
            board::status_led_data_pin!(peripherals),
            peripherals.PWM1,
            board::status_led_red_pin!(peripherals),
            board::status_led_green_pin!(peripherals),
            board::status_led_blue_pin!(peripherals),
            cfg!(feature = "test-mode"),
        )
    };
    #[cfg(not(feature = "status-led"))]
    let indicator = crimpdeq_core::platform::NoIndicator;

    spawner.spawn(indicator_task(indicator).unwrap());
    diag!("boot: indicator task started");
    usb_diag::set_stage(usb_diag::Stage::LedStarted);

    // Initialization is complete: disarm hang detection so the next reset boots
    // the application rather than safe mode.
    usb_diag::set_stage(usb_diag::Stage::Advertising);
    usb_diag::boot_completed();
    diag!("boot: complete, advertising as {}", device_name);

    let mut adv_data = [0u8; 31];
    let adv_len = advertising_data(device_name, &mut adv_data);
    let mut scan_data = [0u8; 31];
    let scan_len = scan_response_data(&mut scan_data);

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
                diag!("ble: advertising error, retrying");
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
        let conn = match conn.with_attribute_server(&server) {
            Ok(conn) => conn,
            Err(error) => {
                error!("Attribute server error: {:?}", defmt::Debug2Format(&error));
                continue;
            }
        };

        info!("BLE connection established");
        diag!("ble: connected");
        channels.clear();
        let now = CLOCK.now_ms();
        STATE.with_mut(|state| {
            state.on_ble_connected(now);
        });

        // Run until either task ends, then return to advertising.
        //
        // Which one ended matters and used to be discarded. `select`
        // completes on *either* future, and the loop then drops the
        // connection — so an early return in the notification path
        // tears down a link the central still considers healthy, and
        // from the outside that is indistinguishable from the client
        // disconnecting. Naming the arm is what separates "the app
        // went away" from "we hung up on it".
        match select(
            gatt_events_task(&conn, channels),
            data_processing_task(&server, &conn, channels),
        )
        .await
        {
            Either::First(_) => {
                info!("Link ended: GATT event task returned");
                diag!("ble: disconnected (GATT event task returned)");
            }
            Either::Second(_) => {
                warn!("Link ended: notification task returned — we dropped the link");
                diag!("ble: disconnected (we dropped the link)");
            }
        }

        channels.clear();
        let now = CLOCK.now_ms();
        STATE.with_mut(|state| {
            state.stop_measurement(now);
            state.on_ble_disconnected(now);
            // Info, not debug: this pairs with "BLE connection
            // established" above, and the two together are how a
            // flapping link is diagnosed. Hiding the closing half
            // behind debug meant a capture showed six connections
            // and no disconnections, which reads as six clients.
            info!("BLE connection closed, inactivity timer restarted");
        });
    }
}

/// Drive the status display from the shared device state.
///
/// Reads state rather than being pushed to, so no other task has to know an
/// indicator exists. Written against the [`Indicator`] port and the
/// [`StateCell`] port, so the only thing this loop knows about the board is that
/// it has one of each — a build with no LED runs the same code against
/// `NoIndicator`.
#[embassy_executor::task]
async fn indicator_task(indicator: BoardIndicator) -> ! {
    indicator_loop(indicator, STATE).await
}

/// Whatever this board shows status on.
///
/// `#[embassy_executor::task]` needs a concrete type, so the choice is made
/// once here instead of at every call site. A build with no LED gets
/// [`NoIndicator`], which is zero-sized and whose methods are empty — the task
/// still runs, at one wakeup a second against a chip whose radio wakes far more
/// often than that, and the linker drops everything it would have called.
///
/// [`NoIndicator`]: crimpdeq_core::platform::NoIndicator
#[cfg(feature = "status-led")]
type BoardIndicator = status_led::StatusLed<'static>;
#[cfg(not(feature = "status-led"))]
type BoardIndicator = crimpdeq_core::platform::NoIndicator;

/// The indicator policy, one step per refresh.
///
/// Generic over both ports and free of every `#[cfg]` the LED used to need.
/// This is the shape [`crimpdeq_core::app`] will take in the next step; it is
/// written that way now so moving it is a relocation rather than a rewrite.
async fn indicator_loop<I: Indicator, S: StateCell>(mut indicator: I, state: S) -> ! {
    let period = Duration::from_hz(indicator.refresh_hz() as u64);
    let mut was_blanked = false;

    loop {
        let snapshot = state.with(|state| StatusSnapshot {
            sleeping: state.sleep_state != SleepState::Awake,
            measuring: state.measurement_status == MeasurementTaskStatus::Enabled,
            connected: state.is_ble_connected(),
            battery_mv: state.battery_voltage,
            load_kg: state.latest_load_kg,
        });

        match DeviceStatus::from_snapshot(snapshot) {
            Some(status) => {
                was_blanked = false;
                indicator.show(status).await;
            }
            // Blank before deep sleep and leave it blanked. Power discipline:
            // the LED's own controller still draws its quiescent current while
            // VCC is connected, but nothing is emitted.
            None => {
                if !was_blanked {
                    indicator.off().await;
                    was_blanked = true;
                }
            }
        }

        Timer::after(period).await;
    }
}

#[embassy_executor::task]
async fn deep_sleep_task() {
    const IDLE_TIMEOUT_MS: u32 = 4 * 60 * 1000; // 4 minutes

    loop {
        let now = CLOCK.now_ms();
        let (sleep_state, measurement_status, inactivity_ms, ble_connected) = STATE.with(|state| {
            (
                state.sleep_state,
                state.measurement_status,
                state.get_inactivity_elapsed_ms(now),
                state.is_ble_connected(),
            )
        });

        match sleep_state {
            SleepState::Awake => {
                if measurement_status == MeasurementTaskStatus::Disabled {
                    debug!(
                        "Device idle for {:?} ms (connected: {}, timeout: {:?} ms)",
                        inactivity_ms, ble_connected, IDLE_TIMEOUT_MS
                    );

                    if inactivity_ms >= IDLE_TIMEOUT_MS {
                        // Test mode does not strand itself. System OFF arms no
                        // GPIO wake source here, so an idle bench board vanishes
                        // from the air until reset, SWD, or a power cycle.
                        // Same reasoning as the battery concession: on a board
                        // that exists to be tested, a sleep nobody asked for
                        // costs a physical unplug. A client's explicit Shutdown
                        // is untouched and still sleeps.
                        #[cfg(feature = "test-mode")]
                        {
                            warn!(
                                "TEST MODE: idle for {:?} ms; staying awake instead of deep sleeping",
                                inactivity_ms
                            );
                            let now = CLOCK.now_ms();
                            STATE.with_mut(|state| {
                                state.record_activity(now);
                            });
                        }
                        #[cfg(not(feature = "test-mode"))]
                        STATE.with_mut(|state| {
                            state.request_sleep(SleepReason::IdleTimeout);
                        });
                    }
                }
            }
            SleepState::Requested(reason) => {
                debug!(
                    "Waiting for peripherals to power down before sleep: {:?}",
                    defmt::Debug2Format(&reason)
                );
            }
            SleepState::Ready(reason) => {
                info!(
                    "Entering nRF System OFF: {:?}",
                    defmt::Debug2Format(&reason)
                );
                storage::flush_pending().await;
                Timer::after(Duration::from_millis(20)).await;
                // `POWER` is the application's again, so System OFF is a plain
                // register write. Under S140 this had to be a supervisor call.
                embassy_nrf::pac::POWER
                    .systemoff()
                    .write(|register| register.set_systemoff(true));
                // With a debugger attached Nordic may emulate system-off and
                // return. Never resume normal firmware from the half-shut-down
                // state.
                loop {
                    cortex_m::asm::wfe();
                }
            }
        }

        Timer::after(Duration::from_secs(1)).await;
    }
}

#[embassy_executor::task]
async fn battery_voltage_task(
    mut adc: Saadc<'static, 1>,
    _enable: embassy_nrf::gpio::Output<'static>,
    channels: &'static DataPointChannels,
) {
    let mut low_battery = crimpdeq_core::battery::LowBatteryMonitor::new();

    loop {
        // Read the battery voltage 20 times and average the results
        let mut adc_total: i32 = 0;
        let mut sample = [0i16; 1];
        for _ in 0..20 {
            adc.sample(&mut sample).await;
            adc_total += sample[0] as i32;
            Timer::after(Duration::from_millis(10)).await;
        }
        let adc_raw = (adc_total / 20) as i16;
        debug!("SAADC battery raw: {:?}", adc_raw);

        let battery_voltage_mv = crimpdeq_core::battery::xiao_nrf52840_battery_mv(adc_raw);

        // A test-mode board is a bench board, and a bench board usually has no
        // pack: the divider input floats and reports a couple of hundred
        // millivolts of nothing. Apps read that as a flat battery and some refuse
        // to start a measurement, so the device looks broken for a reason that has
        // nothing to do with what is being tested. Substitute a nominal healthy
        // pack, loudly. A real pack on a test-mode board still reports itself.
        #[cfg(feature = "test-mode")]
        let battery_voltage_mv = {
            let reported = crimpdeq_core::battery::reported_battery_mv(battery_voltage_mv);
            if reported != battery_voltage_mv {
                warn!(
                    "TEST MODE: no battery detected ({} mV); reporting {} mV",
                    battery_voltage_mv, reported
                );
            }
            reported
        };

        info!("Battery voltage: {:?}", battery_voltage_mv);

        // Update device state
        STATE.with_mut(|state| {
            state.battery_voltage = battery_voltage_mv;
        });

        // The API says an empty battery produces response 0x04 and then the
        // device powers off. Warning first is the point: an app that only ever
        // sees the device vanish cannot tell a flat pack from a fault. The
        // notification goes out on the lossless control queue, and the shutdown
        // is requested afterwards so it has a chance to leave.
        if low_battery.update(battery_voltage_mv) {
            error!("Battery empty at {} mV; warning", battery_voltage_mv);
            channels.send_response(Response::LowPowerWarning).await;

            // A test-mode build has a simulated load cell, which means it is on a
            // bench, which means the divider input is very likely floating rather
            // than reading a pack. Powering down on that reading costs a physical
            // reset or power cycle, so the warning is emitted and the shutdown is not.
            #[cfg(not(feature = "test-mode"))]
            {
                // Let the notification task drain before the device sleeps.
                Timer::after(Duration::from_millis(500)).await;
                STATE.with_mut(|state| {
                    state.request_sleep(SleepReason::ShutdownCommand);
                });
            }
        }

        Timer::after(Duration::from_secs(45)).await;
    }
}

#[embassy_executor::task]
async fn measurement_task(
    channels: &'static DataPointChannels,
    mut load_cell: sensor::Sensor<'static>,
) {
    // A real cell boots unloaded, so taring against whatever it reads is right.
    // The mock boots mid-waveform: its `tare()` averages the live signal, so the
    // generator's own output becomes the zero point and every reported load is
    // shifted by whatever the waveform happened to be doing at boot. A sine
    // zeroed at its 25 kg mean plots half its cycle negative — which is what an
    // app showed — and a hangboard zeroed on its plateau would be worse still.
    //
    // Skipping it makes reported kilograms equal generated kilograms, which is
    // the whole point of a mock. An explicit tare from the app is untouched and
    // still behaves like a real cell.
    #[cfg(not(feature = "test-mode"))]
    if let Err(e) = load_cell.tare().await {
        error!("Initial tare failed: {:?}", defmt::Debug2Format(&e));
    }
    let mut measurement_buffer = WeightMeasurementBatch::new();
    let mut sensor_powered_down = false;

    // The one place acquisition is turned into reporting. Every sensor — real or
    // mocked — feeds this same decimator; nothing else in the firmware knows the
    // two rates can differ.
    let mut decimator = Decimator::new(ADC_RATE_HZ, REPORT_RATE_HZ);
    let mut last_epoch = 0u32;
    // Peak rate of force development, fed from the same reported samples rather
    // than from a second acquisition path.
    let mut rfd = crimpdeq_core::rfd::PeakTracker::new();
    let mut last_rfd_epoch = 0u32;
    // Packets discarded because BLE could not keep up. Reported rather than
    // hidden: a gap in the timestamps is the client's only other clue.
    let mut dropped_packets = 0u32;

    loop {
        // Get current device state
        let (sleep_state, status, epoch, rfd_mode, rfd_epoch) = STATE.with(|state| {
            (
                state.sleep_state,
                state.measurement_status,
                state.measurement_epoch,
                state.rfd_mode,
                state.rfd_epoch,
            )
        });

        // A fresh peak-RFD request discards whatever the previous one saw.
        if rfd_epoch != last_rfd_epoch {
            rfd.reset();
            last_rfd_epoch = rfd_epoch;
        }

        // A new measurement run restarts the resampler, so reported timestamps
        // always begin at the centre of the first output window.
        if epoch != last_epoch {
            decimator.reset();
            measurement_buffer.clear();

            // Tell the sensor too, rather than only the resampler. A driver that
            // keeps a schedule of its own has not been polled since the last run
            // ended, and the gap must not be repaid as a burst of samples over
            // the first moments of this one; the mock also restarts its waveform
            // here, so a run opens at rest instead of halfway up a plateau.
            // A no-op for the real drivers, which wait on the converter.
            load_cell.start_run();
            if dropped_packets > 0 {
                warn!(
                    "Previous run dropped {} packet(s): BLE could not keep up with {} Hz reporting",
                    dropped_packets, REPORT_RATE_HZ
                );
                dropped_packets = 0;
            }
            last_epoch = epoch;
        }

        #[cfg(feature = "test-mode")]
        {
            let pending = STATE.with_mut(|state| state.pending_test_command.take());
            if let Some(command) = pending {
                apply_test_command(command, &mut load_cell, channels).await;
            }
        }

        if sensor_powered_down && sleep_state == SleepState::Awake {
            info!("Waking sensor after sleep request was cancelled");
            if let Err(e) = load_cell.power_up().await {
                error!("Failed to power up sensor: {:?}", defmt::Debug2Format(&e));
            }
            sensor_powered_down = false;
        }

        match sleep_state {
            SleepState::Requested(reason) => {
                if !sensor_powered_down {
                    info!(
                        "Powering down sensor before deep sleep: {:?}",
                        defmt::Debug2Format(&reason)
                    );
                    measurement_buffer.clear();
                    if let Err(e) = load_cell.power_down().await {
                        error!("Failed to power down sensor: {:?}", defmt::Debug2Format(&e));
                    }
                    sensor_powered_down = true;
                    STATE.with_mut(|state| {
                        state.mark_sleep_ready();
                    });
                }
                Timer::after(Duration::from_millis(20)).await;
                continue;
            }
            SleepState::Ready(_) => {
                Timer::after(Duration::from_millis(50)).await;
                continue;
            }
            SleepState::Awake => {}
        }

        match status {
            MeasurementTaskStatus::Disabled => {
                // Flush whatever partial batch the last run left behind.
                if !measurement_buffer.is_empty() {
                    channels.try_send_measurement(&measurement_buffer);
                    measurement_buffer.clear();
                }
            }
            MeasurementTaskStatus::Tare => {
                // Perform taring operation
                if let Err(e) = load_cell.tare().await {
                    error!("Tare failed: {:?}", defmt::Debug2Format(&e));
                }

                STATE.with_mut(|state| {
                    state.measurement_status = MeasurementTaskStatus::Disabled;
                });
            }
            MeasurementTaskStatus::Enabled => {
                // Acquire one raw conversion. This call also paces the loop:
                // every driver waits for the ADC's data-ready signal, so the
                // loop runs at the acquisition rate without a timer.
                let raw = match load_cell.read_raw().await {
                    Ok(raw) => raw,
                    Err(e) => {
                        error!(
                            "Failed to read weight measurement: {:?}",
                            defmt::Debug2Format(&e)
                        );
                        continue;
                    }
                };

                // Average in integers; convert to kilograms only when a bin
                // completes, so the float work happens at the report rate.
                let Some(output) = decimator.push(raw) else {
                    continue;
                };
                let weight = load_cell.to_kg(output.raw);

                STATE.with_mut(|state| {
                    state.latest_load_kg = weight;
                });

                // Peak RFD rides along: the samples are already here, so it
                // costs one pass rather than a second acquisition mode.
                if let Some(mode) = rfd_mode {
                    rfd.push(weight, output.timestamp_us);
                    if rfd.is_complete(output.timestamp_us) {
                        let peak = rfd.peak().unwrap_or(crimpdeq_core::rfd::RfdPeak {
                            kg_per_second: 0.0,
                            timestamp_us: output.timestamp_us,
                        });
                        info!(
                            "Peak RFD: {} kg/s at {} us",
                            peak.kg_per_second, peak.timestamp_us
                        );
                        let response = match mode {
                            RfdMode::Single => {
                                Response::RfdPeak(peak.kg_per_second, peak.timestamp_us)
                            }
                            RfdMode::Series => {
                                Response::RfdPeakSeries(peak.kg_per_second, peak.timestamp_us)
                            }
                        };
                        channels.send_response(response).await;

                        rfd.reset();
                        if mode == RfdMode::Single {
                            // One peak, then done — a series keeps going until
                            // the client stops measuring.
                            STATE.with_mut(|state| {
                                state.stop_rfd();
                            });
                        }
                    }
                }

                measurement_buffer.push((weight, output.timestamp_us));
                if measurement_buffer.is_full() {
                    // Never await here: blocking would stall acquisition and
                    // silently time-compress the reported waveform.
                    if channels.try_send_measurement(&measurement_buffer) {
                        dropped_packets = dropped_packets.saturating_add(1);
                    }
                    measurement_buffer.clear();
                }
            }
            MeasurementTaskStatus::Calibration(weight) => {
                if !weight.is_finite() || weight < 0.0 {
                    error!("Ignoring invalid calibration weight: {}", weight);
                    STATE.with_mut(|state| {
                        state.measurement_status = MeasurementTaskStatus::Disabled;
                    });
                    continue;
                }

                // Use the load cell's own calibration method to collect a calibration point
                let calibration_point = match load_cell.perform_calibration().await {
                    Ok(calibration_point) => calibration_point,
                    Err(e) => {
                        error!("Calibration sampling failed: {:?}", defmt::Debug2Format(&e));
                        STATE.with_mut(|state| {
                            state.measurement_status = MeasurementTaskStatus::Disabled;
                        });
                        continue;
                    }
                };
                if !calibration_point.is_finite() {
                    error!(
                        "Ignoring invalid calibration raw point: {}",
                        calibration_point
                    );
                    STATE.with_mut(|state| {
                        state.measurement_status = MeasurementTaskStatus::Disabled;
                    });
                    continue;
                }

                let (calibration_points, calibration_point_count) = STATE.with_mut(|state| {
                    let new_point: CalibrationPoint = (calibration_point, weight);
                    if state.calibration_point_count < MAX_CALIBRATION_POINTS {
                        let index = state.calibration_point_count;
                        state.calibration_points[index] = new_point;
                        state.calibration_point_count += 1;
                    } else {
                        warn!(
                            "Calibration point buffer full (max {}), ignoring new point",
                            MAX_CALIBRATION_POINTS
                        );
                    }

                    // Disable measurement mode after capturing point
                    state.measurement_status = MeasurementTaskStatus::Disabled;
                    (state.calibration_points, state.calibration_point_count)
                });

                if calibration_point_count >= 2 {
                    let points = &calibration_points[..calibration_point_count];
                    if !load_cell.apply_multi_point_calibration(points) {
                        error!("Failed to apply calibration points: {:?}", points);
                    } else {
                        notify_calibration_factor(channels, load_cell.current_calibration_factor())
                            .await;
                        notify_calibration_points(channels, points).await;
                    }
                } else {
                    info!("Calibration needs at least two points before applying.");
                }
            }
            MeasurementTaskStatus::DefaultCalibration => {
                // Reset calibration to default values
                if let Err(e) = load_cell.default_calibration_factor() {
                    error!(
                        "Error applying default calibration: {:?}",
                        defmt::Debug2Format(&e)
                    );
                } else {
                    notify_calibration_factor(channels, load_cell.current_calibration_factor())
                        .await;
                }
                STATE.with_mut(|state| {
                    state.calibration_point_count = 0;
                    state.measurement_status = MeasurementTaskStatus::Disabled;
                });
            }
            MeasurementTaskStatus::GetCalibration => {
                match load_cell.get_calibration_factor() {
                    Ok(factor) => {
                        channels
                            .send_response(Response::CalibrationFactor(factor))
                            .await;
                    }
                    Err(e) => {
                        error!(
                            "Failed to read calibration factor: {:?}",
                            defmt::Debug2Format(&e)
                        );
                    }
                }

                let (calibration_points, calibration_point_count) = STATE.with_mut(|state| {
                    state.measurement_status = MeasurementTaskStatus::Disabled;
                    (state.calibration_points, state.calibration_point_count)
                });

                notify_calibration_points(channels, &calibration_points[..calibration_point_count])
                    .await;
                if calibration_point_count > 0 {
                    info!(
                        "Calibration points: {:?}",
                        &calibration_points[..calibration_point_count]
                    );
                } else {
                    info!("Calibration points empty (possibly lost after device reset)");
                }
            }
        }

        // Add a short delay to prevent tight loops
        if status == MeasurementTaskStatus::Disabled {
            Timer::after(Duration::from_millis(10)).await;
        }
    }
}

/// Apply a queued test-mode command to the synthetic load cell.
///
/// Lives here rather than in the control-point handler because the sensor is
/// owned by the measurement task; the handler only queues the command.
#[cfg(feature = "test-mode")]
async fn apply_test_command(
    command: crimpdeq_core::progressor::TestCommand,
    load_cell: &mut sensor::Sensor<'static>,
    channels: &'static DataPointChannels,
) {
    use crimpdeq_core::progressor::{TestCommand, TestModeReport};

    if command == TestCommand::QueryConfig {
        let report = TestModeReport::new(
            load_cell.config(),
            ADC_RATE_HZ,
            REPORT_RATE_HZ,
            SAMPLES_PER_PACKET as u8,
        );
        channels
            .send_response(Response::TestModeConfig(report))
            .await;
        return;
    }

    let mut config = *load_cell.config();
    if command.apply(&mut config) {
        load_cell.set_config(config);
        info!("Test-mode waveform updated");
    }
}

async fn notify_calibration_points(
    channels: &'static DataPointChannels,
    calibration_points: &[CalibrationPoint],
) {
    for (raw_value, weight) in calibration_points {
        debug!("Notifying calibration point: {:?}", (raw_value, weight));
        channels
            .send_response(Response::CalibrationPoint(*raw_value, *weight))
            .await;
    }
}

async fn notify_calibration_factor(channels: &'static DataPointChannels, calibration_factor: f32) {
    debug!("Notifying calibration factor: {:?}", calibration_factor);
    channels
        .send_response(Response::CalibrationFactor(calibration_factor))
        .await;
}

/// Serve GATT traffic for one connection, until it ends.
///
/// TrouBLE delivers writes as awaited events rather than the SoftDevice's
/// synchronous callback, so this is an ordinary async loop — but the protocol
/// handling below is unchanged, including the rule that a command's answer goes
/// on the *control* queue, never the lossy measurement one.
async fn gatt_events_task(
    conn: &GattConnection<'_, '_, DefaultPacketPool>,
    channels: &'static DataPointChannels,
) {
    let reason = loop {
        match conn.next().await {
            GattConnectionEvent::Disconnected { reason } => break reason,
            GattConnectionEvent::Gatt { event } => {
                if let GattEvent::Write(write) = &event {
                    // `with_data` lends the payload for the duration of the
                    // closure rather than handing out a reference: the bytes
                    // live in the connection's packet, which is recycled as
                    // soon as the event is accepted below.
                    write.with_data(|_offset, data| handle_control_write(data, channels));
                }
                // Accept before the reply is queued: the ATT response and the
                // notification are separate transactions, and holding the
                // former until the latter is ready would stall the link.
                match event.accept() {
                    Ok(reply) => reply.send().await,
                    Err(error) => warn!("GATT reply failed: {:?}", defmt::Debug2Format(&error)),
                }
            }
            _ => {}
        }
    };

    info!("Device disconnected: {:?}", defmt::Debug2Format(&reason));
    let now = CLOCK.now_ms();
    STATE.with_mut(|state| {
        state.stop_measurement(now);
    });
}

/// Decode one Control Point write and queue whatever it should answer with.
fn handle_control_write(cmd_data: &[u8], channels: &'static DataPointChannels) {
    // Read the clock once, outside the critical section: this is the instant the
    // write arrived, and every path below stamps activity with the same value.
    let now = CLOCK.now_ms();
    let immediate_response = match cmd_data.first().copied() {
        Some(op_code_byte) => match ControlOpCode::from_byte(op_code_byte) {
            Some(op_code) => {
                info!(
                    "Control Point Received: {:?}",
                    defmt::Debug2Format(&op_code)
                );
                STATE.with_mut(|device_state| {
                    if op_code.counts_as_activity() {
                        device_state.record_activity(now);
                    }
                    progressor::process(op_code, cmd_data, now, device_state)
                })
            }
            None => {
                STATE.with_mut(|state| {
                    state.record_activity(now);
                });
                warn!("Ignoring unsupported OpCode: {:#x}", op_code_byte);
                None
            }
        },
        None => {
            STATE.with_mut(|state| {
                state.record_activity(now);
            });
            warn!("Control Point write with empty payload");
            None
        }
    };

    // The dedicated control queue keeps a command's answer separate from lossy
    // measurement traffic, so a battery reply cannot be evicted by a backlog.
    if let Some(response) = immediate_response
        && channels.control.try_send(response).is_err()
    {
        error!("Control response queue full");
    }
}

/// Drain both queues into notifications for as long as the link lives.
async fn data_processing_task(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, DefaultPacketPool>,
    channels: &'static DataPointChannels,
) {
    loop {
        let data_point = channels.receive().await;
        debug!("Sending Data Point: {:?}", data_point);

        // `store: false` — the data point is notify-only, never read, so
        // writing each packet back into the attribute table would be pure
        // overhead at up to 45 notifications a second.
        if let Err(error) = server
            .progressor
            .data_point
            .notify(conn, &data_point, false)
            .await
        {
            // Unlike S140 there is no separate "out of resources" status to
            // back off on — TrouBLE applies backpressure by awaiting — so any
            // error here means the link is gone.
            warn!(
                "Data notification failed: {:?}",
                defmt::Debug2Format(&error)
            );
            return;
        }
    }
}
