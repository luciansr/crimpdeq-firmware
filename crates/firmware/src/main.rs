#![no_std]
#![no_main]

use core::cell::RefCell;

use bt_hci::controller::ExternalController;
use crimpdeq_core::{progressor::Response, resample::Decimator, sensor::LoadCell};
use critical_section::Mutex;
use defmt::{debug, error, info, warn};
use embassy_executor::Spawner;
use embassy_futures::{
    join::join,
    select::{Either, select},
};
use embassy_time::{Duration, Timer};
use esp_hal::{
    Async,
    Config,
    analog::adc::{Adc, AdcCalCurve, AdcConfig, AdcPin, Attenuation},
    clock::CpuClock,
    interrupt::software::SoftwareInterruptControl,
    peripherals,
    rtc_cntl::Rtc,
    timer::timg::TimerGroup,
};
use esp_radio::ble::controller::BleConnector;
use esp_storage::FlashStorage;
use panic_rtt_target as _;
use trouble_host::prelude::*;

// Both sleeps this binary can request — the low-battery shutdown and the idle
// timeout — are compiled out of a test-mode build, which is on a bench and must
// not strand itself. A client's explicit Shutdown still sleeps; it goes through
// `progressor.rs`.
#[cfg(not(feature = "test-mode"))]
use crate::progressor::SleepReason;
use crate::{
    ble::{CONNECTIONS_MAX, L2CAP_CHANNELS_MAX, L2CAP_MTU, Server, advertise},
    progressor::{
        CalibrationPoint,
        ControlOpCode,
        DataPoint,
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
pub mod progressor;
pub mod rates;
pub mod sensor;
#[cfg(feature = "status-led")]
pub mod status_led;

// Helper macro for static allocation
macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write($val);
        x
    }};
}

/// Static tracking the state of the device
static DEVICE_STATE: Mutex<RefCell<DeviceState>> = Mutex::new(RefCell::new(DeviceState {
    measurement_status: MeasurementTaskStatus::Disabled,
    measurement_epoch: 0,
    calibration_points: [(0.0, 0.0); MAX_CALIBRATION_POINTS],
    calibration_point_count: 0,
    battery_voltage: 4300,
    last_activity_time_ms: 0,
    ble_connected: false,
    sleep_state: SleepState::Awake,
    latest_load_kg: 0.0,
    rfd_mode: None,
    rfd_epoch: 0,
    // Replaced at boot with the real identity; see `device_id` in `main`.
    device_id: crimpdeq_core::progressor::PLACEHOLDER_DEVICE_ID,
    #[cfg(feature = "test-mode")]
    pending_test_command: None,
}));

// ESP-IDF App Descriptor
esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // Initialize RTT for defmt logging
    rtt_target::rtt_init_defmt!();

    // System initialization
    let config = Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    // Allocate 72KB of heap memory
    esp_alloc::heap_allocator!(size: 72 * 1024);

    // Initialize RTOS
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_interrupt = SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    // Initialize BLE
    let bluetooth = peripherals.BT;
    let ble_config =
        esp_radio::ble::Config::default().with_default_tx_power(esp_radio::ble::TxPower::P20);
    let connector = BleConnector::new(bluetooth, ble_config).unwrap();
    let controller: ExternalController<_, 1> = ExternalController::new(connector);

    // Initialize Flash Storage
    let flash = FlashStorage::new(peripherals.FLASH);

    // Construct the selected load-cell driver. The board module names the GPIOs;
    // the sensor module resolves `Sensor` to the concrete driver.
    #[cfg(feature = "sensor-hx711")]
    let load_cell = {
        use esp_hal::{
            delay::Delay,
            gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull},
        };
        let clock_pin = Output::new(
            board::hx711_clock_pin!(peripherals),
            Level::Low,
            OutputConfig::default(),
        );
        let data_pin = Input::new(
            board::hx711_data_pin!(peripherals),
            InputConfig::default().with_pull(Pull::None),
        );
        sensor::Sensor::new(data_pin, clock_pin, Delay::new(), flash)
    };
    #[cfg(feature = "sensor-nau7802")]
    let load_cell = {
        use esp_hal::i2c::master::{Config as I2cConfig, I2c};
        let i2c = I2c::new(peripherals.I2C0, I2cConfig::default())
            .unwrap()
            .with_sda(board::i2c_sda!(peripherals))
            .with_scl(board::i2c_scl!(peripherals))
            .into_async();
        sensor::Sensor::new(
            i2c,
            embassy_time::Delay,
            crimpdeq_core::sensor::nau7802::DEFAULT_ADDRESS,
            sensor::NAU_CONFIG,
            flash,
            FlashStorage::SECTOR_SIZE,
        )
        .await
        .expect("NAU7802 initialization failed")
    };
    #[cfg(feature = "sensor-ads1220")]
    let load_cell = {
        use embedded_hal_bus::spi::ExclusiveDevice;
        use esp_hal::{
            gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull},
            spi::{
                Mode,
                master::{Config as SpiConfig, Spi},
            },
            time::Rate,
        };
        let spi_bus = Spi::new(
            peripherals.SPI2,
            SpiConfig::default()
                .with_frequency(Rate::from_mhz(1))
                .with_mode(Mode::_1),
        )
        .unwrap()
        .with_sck(board::spi_sck!(peripherals))
        .with_mosi(board::spi_mosi!(peripherals))
        .with_miso(board::spi_miso!(peripherals))
        .into_async();
        let cs = Output::new(
            board::spi_cs!(peripherals),
            Level::High,
            OutputConfig::default(),
        );
        let spi_device = ExclusiveDevice::new(spi_bus, cs, embassy_time::Delay).unwrap();
        let drdy = Input::new(
            board::ads_drdy!(peripherals),
            InputConfig::default().with_pull(Pull::Up),
        );
        sensor::Sensor::new(
            spi_device,
            drdy,
            embassy_time::Delay,
            sensor::ADS_CONFIG,
            flash,
            FlashStorage::SECTOR_SIZE,
        )
        .await
        .expect("ADS1220 initialization failed")
    };
    #[cfg(feature = "test-mode")]
    let load_cell = sensor::Sensor::new(crimpdeq_core::sensor::mock::MockLoadCell::new(
        sensor::STARTUP_WAVEFORM,
        ADC_RATE_HZ,
        flash,
        FlashStorage::SECTOR_SIZE,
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

    // Initialize RTC
    let rtc = Rtc::new(peripherals.LPWR);

    // Initialize battery voltage reading (board module names the ADC GPIO)
    let mut adc_config = AdcConfig::new();
    let analog_pin = board::battery_gpio!(peripherals);
    let battery_pin =
        adc_config.enable_pin_with_cal::<_, AdcCalCurve<_>>(analog_pin, Attenuation::_11dB);
    let battery_adc = Adc::new(peripherals.ADC1, adc_config).into_async();

    // Resolve this device's identity once, and derive everything from it.
    //
    // `DEVICE_ID` is a build variable that ships as a placeholder — twelve
    // identical nibbles, the same on every unconfigured board. When it is left
    // at that (or is malformed) the chip's own eFuse MAC is used instead, which
    // is unique per board and is what a real product would use as its serial.
    //
    // The advertised name is then formatted from the same value, so the name and
    // the ID a client reads back describe the same device. They disagreed before:
    // the name said 7125 while the ID said AAAAAAAAAAAA, which is exactly the
    // kind of inconsistency an app can reject a device over.
    let device_id = crimpdeq_core::progressor::parse_device_id(env!("DEVICE_ID"))
        .filter(|id| !crimpdeq_core::progressor::is_placeholder_device_id(id))
        .unwrap_or_else(|| {
            let mac = esp_hal::efuse::base_mac_address();
            let mut id = [0u8; crimpdeq_core::progressor::DEVICE_ID_SIZE];
            id.copy_from_slice(mac.as_bytes());
            id
        });
    critical_section::with(|cs| {
        DEVICE_STATE.borrow_ref_mut(cs).device_id = device_id;
    });

    let name_buffer = mk_static!(
        [u8; crimpdeq_core::progressor::DEVICE_NAME_SIZE],
        [0u8; crimpdeq_core::progressor::DEVICE_NAME_SIZE]
    );
    let device_name = crimpdeq_core::progressor::format_device_name(&device_id, name_buffer);
    info!("Device: {} (id {:02x})", device_name, device_id);

    // The BLE address is the device ID, marked static-random as the spec requires
    // (the two most significant bits of the most significant byte both set).
    let mut address_seed = device_id;
    address_seed[5] |= 0xC0;
    let address: Address = Address::random(address_seed);
    let mut resources: HostResources<
        DefaultPacketPool,
        CONNECTIONS_MAX,
        L2CAP_CHANNELS_MAX,
        L2CAP_MTU,
    > = HostResources::new();
    let stack = trouble_host::new(controller, &mut resources).set_random_address(address);
    let Host {
        mut peripheral,
        runner,
        ..
    } = stack.build();

    info!("Starting advertising and GATT service");
    let server = Server::new_with_config(GapConfig::Peripheral(PeripheralConfig {
        name: device_name,
        appearance: &appearance::UNKNOWN,
    }))
    .unwrap();

    // Data point channels for communication between tasks
    let channels = mk_static!(DataPointChannels, DataPointChannels::new());

    // Start inactivity tracking from boot so the device can auto-sleep if left unused.
    critical_section::with(|cs| {
        DEVICE_STATE.borrow_ref_mut(cs).on_ble_disconnected();
    });

    // Spawn tasks
    spawner.spawn(measurement_task(channels, load_cell).unwrap());
    spawner.spawn(battery_voltage_task(battery_adc, battery_pin, channels).unwrap());
    spawner.spawn(deep_sleep_task(rtc).unwrap());

    // The status LED is optional; a failure to claim RMT must not stop the
    // firmware doing its actual job.
    #[cfg(feature = "status-led")]
    {
        let led = status_led::StatusLed::new(
            peripherals.RMT,
            board::status_led_pin!(peripherals),
            cfg!(feature = "test-mode"),
        );
        match led {
            Some(led) => spawner.spawn(status_led_task(led).unwrap()),
            None => warn!("Status LED unavailable; continuing without it"),
        }
    }

    let _ = join(ble_task(runner), async {
        loop {
            match advertise(device_name, &mut peripheral, &server).await {
                Ok(conn) => {
                    info!("BLE connection established");

                    let params = trouble_host::prelude::RequestedConnParams {
                        min_connection_interval: Duration::from_millis(15),
                        max_connection_interval: Duration::from_millis(45),
                        max_latency: 0,
                        min_event_length: Duration::from_millis(0),
                        max_event_length: Duration::from_millis(0),
                        supervision_timeout: Duration::from_millis(4000),
                    };
                    if let Err(e) = conn.raw().update_connection_params(&stack, &params).await {
                        warn!(
                            "Failed to request connection params: {:?}",
                            defmt::Debug2Format(&e)
                        );
                    }

                    channels.clear();
                    critical_section::with(|cs| {
                        DEVICE_STATE.borrow_ref_mut(cs).on_ble_connected();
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
                        gatt_events_task(&server, &conn, channels),
                        data_processing_task(&server, &conn, channels),
                    )
                    .await
                    {
                        Either::First(_) => info!("Link ended: GATT event task returned"),
                        Either::Second(_) => {
                            warn!("Link ended: notification task returned — we dropped the link")
                        }
                    }
                    channels.clear();
                    critical_section::with(|cs| {
                        let mut state = DEVICE_STATE.borrow_ref_mut(cs);
                        state.stop_measurement();
                        state.on_ble_disconnected();
                        // Info, not debug: this pairs with "BLE connection
                        // established" above, and the two together are how a
                        // flapping link is diagnosed. Hiding the closing half
                        // behind debug meant a capture showed six connections
                        // and no disconnections, which reads as six clients.
                        info!("BLE connection closed, inactivity timer restarted");
                    });
                }
                Err(e) => {
                    panic!("BLE error: {:?}", e);
                }
            }
        }
    })
    .await;

    // Idle loop
    loop {
        Timer::after(Duration::from_millis(50)).await;
    }
}

async fn ble_task<C: Controller, P: PacketPool>(mut runner: Runner<'_, C, P>) {
    loop {
        if let Err(e) = runner.run().await {
            panic!("BLE error: {:?}", e);
        }
    }
}

/// Drive the addressable status LED from the shared device state.
///
/// Reads state rather than being pushed to, so no other task has to know the
/// LED exists — and a build without `status-led` compiles it away entirely.
#[cfg(feature = "status-led")]
#[embassy_executor::task]
async fn status_led_task(mut led: status_led::StatusLed<'static>) {
    use crimpdeq_core::status::DeviceStatus;

    /// Below this the battery is reported as low, in millivolts.
    const LOW_BATTERY_MV: u32 = 3500;

    let period = Duration::from_hz(status_led::REFRESH_HZ as u64);
    let mut was_sleeping = false;

    loop {
        let (sleep_state, measurement_status, connected, battery_mv, load_kg) =
            critical_section::with(|cs| {
                let state = DEVICE_STATE.borrow_ref(cs);
                (
                    state.sleep_state,
                    state.measurement_status,
                    state.is_ble_connected(),
                    state.battery_voltage,
                    state.latest_load_kg,
                )
            });

        // Blank the LED before deep sleep and leave it blanked. Power discipline:
        // the LED's own controller still draws its quiescent current while VCC is
        // connected, but nothing is emitted.
        if sleep_state != SleepState::Awake {
            if !was_sleeping {
                led.off().await;
                was_sleeping = true;
            }
            Timer::after(period).await;
            continue;
        }
        was_sleeping = false;

        let status = if battery_mv < LOW_BATTERY_MV {
            DeviceStatus::LowBattery
        } else if measurement_status == MeasurementTaskStatus::Enabled {
            DeviceStatus::Measuring { load_kg }
        } else if connected {
            DeviceStatus::Connected
        } else {
            DeviceStatus::Advertising
        };

        led.update(status).await;
        Timer::after(period).await;
    }
}

#[embassy_executor::task]
async fn deep_sleep_task(mut rtc: Rtc<'static>) {
    const IDLE_TIMEOUT_MS: u32 = 4 * 60 * 1000; // 4 minutes

    loop {
        let (sleep_state, measurement_status, inactivity_ms, ble_connected) =
            critical_section::with(|cs| {
                let state = DEVICE_STATE.borrow_ref(cs);
                (
                    state.sleep_state,
                    state.measurement_status,
                    state.get_inactivity_elapsed_ms(),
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
                        // Test mode does not strand itself. `sleep_deep(&[])`
                        // arms no wake source and takes USB Serial/JTAG down
                        // with it, so an idle bench board vanishes from the air
                        // *and* from the debugger until a human presses reset.
                        // Same reasoning as the battery concession: on a board
                        // that exists to be tested, a sleep nobody asked for
                        // costs a physical unplug. A client's explicit Shutdown
                        // is untouched and still sleeps.
                        #[cfg(feature = "test-mode")]
                        critical_section::with(|cs| {
                            warn!(
                                "TEST MODE: idle for {:?} ms; staying awake instead of deep sleeping",
                                inactivity_ms
                            );
                            DEVICE_STATE.borrow_ref_mut(cs).record_activity();
                        });
                        #[cfg(not(feature = "test-mode"))]
                        critical_section::with(|cs| {
                            DEVICE_STATE
                                .borrow_ref_mut(cs)
                                .request_sleep(SleepReason::IdleTimeout);
                        });
                    }
                }
            }
            SleepState::Requested(reason) => {
                debug!(
                    "Waiting for peripherals to power down before sleep: {:?}",
                    reason
                );
            }
            SleepState::Ready(reason) => {
                info!("Entering deep sleep: {:?}", reason);
                Timer::after(Duration::from_millis(20)).await;
                rtc.sleep_deep(&[]);
            }
        }

        Timer::after(Duration::from_secs(1)).await;
    }
}

#[embassy_executor::task]
async fn battery_voltage_task(
    mut adc: Adc<'static, peripherals::ADC1<'static>, Async>,
    mut pin: AdcPin<
        board::BatteryGpio<'static>,
        peripherals::ADC1<'static>,
        AdcCalCurve<peripherals::ADC1<'static>>,
    >,
    channels: &'static DataPointChannels,
) {
    let mut low_battery = crimpdeq_core::battery::LowBatteryMonitor::new();

    loop {
        // Read the battery voltage 20 times and average the results
        let mut adc_voltage_mv: u32 = 0;
        for _ in 0..20 {
            adc_voltage_mv += adc.read_oneshot(&mut pin).await as u32;
            Timer::after(Duration::from_millis(10)).await;
        }
        let adc_voltage_mv = (adc_voltage_mv / 20) as u16;
        debug!("ADC voltage: {:?}", adc_voltage_mv);

        // Calculate battery voltage through the on-board resistor divider.
        let battery_voltage_mv = crimpdeq_core::battery::battery_mv_from_adc(adc_voltage_mv as u32);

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
        critical_section::with(|cs| {
            let mut state = DEVICE_STATE.borrow_ref_mut(cs);
            state.battery_voltage = battery_voltage_mv;
        });

        // The API says an empty battery produces response 0x04 and then the
        // device powers off. Warning first is the point: an app that only ever
        // sees the device vanish cannot tell a flat pack from a fault. The
        // notification goes out on the lossless control queue, and the shutdown
        // is requested afterwards so it has a chance to leave.
        if low_battery.update(battery_voltage_mv) {
            error!("Battery empty at {} mV; warning", battery_voltage_mv);
            DataPoint::from_response(Response::LowPowerWarning)
                .send(channels)
                .await;

            // A test-mode build has a simulated load cell, which means it is on a
            // bench, which means the divider input is very likely floating rather
            // than reading a pack. Powering down on that reading costs a physical
            // unplug — deep sleep arms no wake source and takes USB Serial/JTAG
            // down with it — so the warning is emitted and the shutdown is not.
            #[cfg(not(feature = "test-mode"))]
            {
                // Let the notification task drain before the device sleeps.
                Timer::after(Duration::from_millis(500)).await;
                critical_section::with(|cs| {
                    DEVICE_STATE
                        .borrow_ref_mut(cs)
                        .request_sleep(SleepReason::ShutdownCommand);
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
        let (sleep_state, status, epoch, rfd_mode, rfd_epoch) = critical_section::with(|cs| {
            let state = DEVICE_STATE.borrow_ref(cs);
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
            let pending = critical_section::with(|cs| {
                DEVICE_STATE.borrow_ref_mut(cs).pending_test_command.take()
            });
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
                    info!("Powering down sensor before deep sleep: {:?}", reason);
                    measurement_buffer.clear();
                    if let Err(e) = load_cell.power_down().await {
                        error!("Failed to power down sensor: {:?}", defmt::Debug2Format(&e));
                    }
                    sensor_powered_down = true;
                    critical_section::with(|cs| {
                        DEVICE_STATE.borrow_ref_mut(cs).mark_sleep_ready();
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
                    let packet = DataPoint::weight_measurement(&measurement_buffer);
                    measurement_buffer.clear();
                    packet.try_send_measurement(channels);
                }
            }
            MeasurementTaskStatus::Tare => {
                // Perform taring operation
                if let Err(e) = load_cell.tare().await {
                    error!("Tare failed: {:?}", defmt::Debug2Format(&e));
                }

                critical_section::with(|cs| {
                    let mut state = DEVICE_STATE.borrow_ref_mut(cs);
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

                critical_section::with(|cs| {
                    DEVICE_STATE.borrow_ref_mut(cs).latest_load_kg = weight;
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
                        DataPoint::from_response(response).send(channels).await;

                        rfd.reset();
                        if mode == RfdMode::Single {
                            // One peak, then done — a series keeps going until
                            // the client stops measuring.
                            critical_section::with(|cs| {
                                DEVICE_STATE.borrow_ref_mut(cs).stop_rfd();
                            });
                        }
                    }
                }

                measurement_buffer.push((weight, output.timestamp_us));
                if measurement_buffer.is_full() {
                    let packet = DataPoint::weight_measurement(&measurement_buffer);
                    measurement_buffer.clear();
                    // Never await here: blocking would stall acquisition and
                    // silently time-compress the reported waveform.
                    if packet.try_send_measurement(channels) {
                        dropped_packets = dropped_packets.saturating_add(1);
                    }
                }
            }
            MeasurementTaskStatus::Calibration(weight) => {
                if !weight.is_finite() || weight < 0.0 {
                    error!("Ignoring invalid calibration weight: {}", weight);
                    critical_section::with(|cs| {
                        DEVICE_STATE.borrow_ref_mut(cs).measurement_status =
                            MeasurementTaskStatus::Disabled;
                    });
                    continue;
                }

                // Use the load cell's own calibration method to collect a calibration point
                let calibration_point = match load_cell.perform_calibration().await {
                    Ok(calibration_point) => calibration_point,
                    Err(e) => {
                        error!("Calibration sampling failed: {:?}", defmt::Debug2Format(&e));
                        critical_section::with(|cs| {
                            DEVICE_STATE.borrow_ref_mut(cs).measurement_status =
                                MeasurementTaskStatus::Disabled;
                        });
                        continue;
                    }
                };
                if !calibration_point.is_finite() {
                    error!(
                        "Ignoring invalid calibration raw point: {}",
                        calibration_point
                    );
                    critical_section::with(|cs| {
                        DEVICE_STATE.borrow_ref_mut(cs).measurement_status =
                            MeasurementTaskStatus::Disabled;
                    });
                    continue;
                }

                let (calibration_points, calibration_point_count) = critical_section::with(|cs| {
                    let mut state = DEVICE_STATE.borrow_ref_mut(cs);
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
                critical_section::with(|cs| {
                    let mut state = DEVICE_STATE.borrow_ref_mut(cs);
                    state.calibration_point_count = 0;
                    state.measurement_status = MeasurementTaskStatus::Disabled;
                });
            }
            MeasurementTaskStatus::GetCalibration => {
                match load_cell.get_calibration_factor() {
                    Ok(factor) => {
                        DataPoint::from_response(Response::CalibrationFactor(factor))
                            .send(channels)
                            .await;
                    }
                    Err(e) => {
                        error!(
                            "Failed to read calibration factor: {:?}",
                            defmt::Debug2Format(&e)
                        );
                    }
                }

                let (calibration_points, calibration_point_count) = critical_section::with(|cs| {
                    let mut state = DEVICE_STATE.borrow_ref_mut(cs);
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
        DataPoint::from_response(Response::TestModeConfig(report))
            .send(channels)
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
        DataPoint::from_response(Response::CalibrationPoint(*raw_value, *weight))
            .send(channels)
            .await;
    }
}

async fn notify_calibration_factor(channels: &'static DataPointChannels, calibration_factor: f32) {
    debug!("Notifying calibration factor: {:?}", calibration_factor);
    DataPoint::from_response(Response::CalibrationFactor(calibration_factor))
        .send(channels)
        .await;
}

/// Stream Events until the connection closes.
///
/// This function will handle the GATT events and process them.
/// This is how we interact with read and write requests.
async fn gatt_events_task<P: PacketPool>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
    channels: &'static DataPointChannels,
) -> Result<(), Error> {
    let control_point = server.progressor.control_point;
    loop {
        match conn.next().await {
            GattConnectionEvent::Disconnected { reason } => {
                info!("Device disconnected: {:?}", reason);
                break;
            }
            GattConnectionEvent::Gatt { event } => {
                let immediate_response = if let GattEvent::Write(write_event) = &event
                    && write_event.handle() == control_point.handle
                {
                    let cmd_data = write_event.data();
                    match cmd_data.first().copied() {
                        Some(op_code_byte) => match ControlOpCode::from_byte(op_code_byte) {
                            Some(op_code) => {
                                info!(
                                    "Control Point Received: {:?}",
                                    defmt::Debug2Format(&op_code)
                                );
                                critical_section::with(|cs| {
                                    let mut device_state = DEVICE_STATE.borrow_ref_mut(cs);
                                    if op_code.counts_as_activity() {
                                        device_state.record_activity();
                                    }
                                    progressor::process(op_code, cmd_data, &mut device_state)
                                })
                            }
                            None => {
                                critical_section::with(|cs| {
                                    DEVICE_STATE.borrow_ref_mut(cs).record_activity();
                                });
                                warn!("Ignoring unsupported OpCode: {:#x}", op_code_byte);
                                None
                            }
                        },
                        None => {
                            critical_section::with(|cs| {
                                DEVICE_STATE.borrow_ref_mut(cs).record_activity();
                            });
                            warn!("Control Point write with empty payload");
                            None
                        }
                    }
                } else {
                    None
                };

                // Ensure reply is sent
                if let Ok(reply) = event.accept() {
                    reply.send().await;
                } else {
                    warn!("Error sending response");
                }

                if let Some(response) = immediate_response {
                    response.send(channels).await;
                }
            }
            _ => {}
        }
    }

    info!("BLE task finished");
    critical_section::with(|cs| {
        let mut device_state = DEVICE_STATE.borrow_ref_mut(cs);
        device_state.stop_measurement();
    });

    Ok(())
}

/// Process data and send notifications to the client
async fn data_processing_task<P: PacketPool>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
    channels: &'static DataPointChannels,
) {
    let data_point_handle = &server.progressor.data_point;

    loop {
        let data_point = channels.receive().await;
        debug!("Sending Data Point: {:?}", data_point);

        // Send notification with the data packet
        if let Err(e) = data_point_handle.notify(conn, &data_point).await {
            info!("Error sending Data Point: {:?}", defmt::Debug2Format(&e));
            break;
        }
    }
}
