//! Bringing this controller up, in the one order that works.
//!
//! The sequence below is not arbitrary and most of it cannot be reordered:
//!
//! - The watchdog is armed **before** `embassy_nrf::init`, because a spin inside
//!   the HAL leaves no executor to recover with.
//! - The reset is classified before anything that can panic.
//! - VBUS is read **before** the radio starts; afterwards the register reads
//!   zero and an attached board looks unplugged.
//! - The startup RGB is dropped **before** the PWM driver claims the same pins.
//! - Safe mode parks here rather than returning, so a board that cannot boot is
//!   still reachable by the flashing tool with no button press.
//!
//! That irregularity is exactly why this is an inherent `init` rather than a
//! trait method: the ports exist so the *application* is generic, not to claim
//! every board comes up the same way.

use crimpdeq_core::progressor::{
    DEVICE_ID_SIZE,
    DEVICE_NAME_SIZE,
    format_device_name,
    is_placeholder_device_id,
    parse_device_id,
};
use defmt::{error, info, warn};
use embassy_executor::Spawner;
#[cfg(feature = "usb-diag")]
use embassy_nrf::usb::vbus_detect::SoftwareVbusDetect;
use embassy_nrf::{
    bind_interrupts,
    config::Config as NrfConfig,
    interrupt::{InterruptExt, Priority},
    peripherals,
    saadc::{self, ChannelConfig, Config as SaadcConfig, Saadc},
};
// Only the safe-mode blink and the host-attach window wait, and both are
// behind features.
#[cfg(any(feature = "status-led-onboard", feature = "usb-diag"))]
use embassy_time::Duration;
#[cfg(feature = "status-led-onboard")]
use embassy_time::Timer;
use nrf_mpsl::MultiprotocolServiceLayer;
use nrf_sdc::SoftdeviceController;
use trouble_host::prelude::*;

use crate::{
    ble::{BleP, Resources, Server, init_controller},
    bus,
    diag,
    pins,
    ports::{self, BoardIndicator},
    progressor::DataPointChannels,
    rates,
    storage,
    usb_diag,
};

bind_interrupts!(pub struct Irqs {
    SAADC => saadc::InterruptHandler;
    TWISPI0 => embassy_nrf::twim::InterruptHandler<peripherals::TWISPI0>;
    SPIM3 => embassy_nrf::spim::InterruptHandler<peripherals::SPI3>;
    USBD => embassy_nrf::usb::InterruptHandler<peripherals::USBD>;
});

/// Allocate a value with `'static` lifetime.
macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write($val);
        x
    }};
}

/// This controller.
pub struct Board;

/// What only the binary knows, handed down to be logged and reported.
///
/// Both strings are build variables of the binary crate — `env!` reads the
/// manifest of whoever expands it, and the sensor is chosen by features the
/// binary declares and forwards — so neither this crate nor `crimpdeq-core` can
/// resolve them. Passing them in is what lets startup announce the pipeline
/// without the board knowing which converter is on the other end of its bus.
#[derive(Clone, Copy, Debug)]
pub struct BuildInfo {
    /// The binary's version string, reported by `GetAppVersion`.
    pub app_version: &'static str,
    /// Which converter this build talks to, for startup logs.
    ///
    /// A mocked build and a real one are otherwise indistinguishable in a
    /// capture, and mistaking one for the other is how synthetic numbers get
    /// believed.
    pub sensor_name: &'static str,
}

/// What the controller hands the application once it is up.
///
/// The board has been taken apart by this point and each piece goes to the task
/// that owns it — which is why [`crate::Board`] has no methods beyond `init`.
pub struct Parts {
    /// The advertised name, formatted from [`Parts::device_id`].
    pub device_name: &'static str,
    /// This device's six-byte Progressor ID.
    pub device_id: [u8; DEVICE_ID_SIZE],
    /// The bus a load cell is attached to, ready for a driver to be composed on
    /// it. Which driver that is, is the binary's business — see [`crate::bus`].
    pub sensor_bus: bus::SensorBus,
    /// The battery, as a [`crimpdeq_core::platform::BatterySensor`].
    pub battery: ports::BoardBattery,
    /// The status display, or [`crimpdeq_core::platform::NoIndicator`].
    pub indicator: BoardIndicator,
    /// The two notification queues, as a
    /// [`crimpdeq_core::platform::PacketSink`].
    pub channels: &'static DataPointChannels,
    /// The GATT server, for the connection loop.
    pub server: &'static Server<'static>,
    /// The radio, ready to advertise.
    pub peripheral: Peripheral<'static, SoftdeviceController<'static>, DefaultPacketPool>,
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

/// Factory-programmed 64-bit device ID, shortened to the six bytes used by the
/// Progressor protocol and by our static-random BLE address.
fn ficr_device_id() -> [u8; DEVICE_ID_SIZE] {
    // DEVICEID[0..=1] are read-only FICR words at these addresses on nRF52840.
    // Volatile access is required because this is memory-mapped hardware.
    let low = unsafe { core::ptr::read_volatile(0x1000_0060 as *const u32) };
    let high = unsafe { core::ptr::read_volatile(0x1000_0064 as *const u32) };
    let mut id = [0u8; DEVICE_ID_SIZE];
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
    // The DC/DC converter instead of the LDO embassy defaults to, for the
    // VDD -> core stage. It cuts radio and CPU current substantially at 3.3 V.
    // It needs an external inductor; Zephyr's board definition for this module
    // enables the same stage. REG0 is left alone: it is the high-voltage stage.
    config.dcdc.reg1 = true;
    config
}

/// Blink the onboard RGB forever while the console waits for a `dfu` or `clear`.
///
/// Deliberately drives the GPIOs directly rather than going through the PWM
/// status LED: safe mode exists because something in normal startup broke, so it
/// must not depend on anything normal startup sets up. The two reasons get
/// different colours so a glance separates "it panicked" from "it hung" — though
/// the console says so in words, which is the point of having one.
#[cfg(feature = "status-led-onboard")]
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

impl Board {
    /// Bring the controller up.
    ///
    /// [`BuildInfo`] carries the two things only the binary can resolve.
    ///
    /// **Does not return if the previous boot failed.** A panicked or hung boot
    /// parks in the diagnostics console instead, which is what keeps the path
    /// that accepts `dfu` independent of whatever broke.
    pub async fn init(spawner: Spawner, build: BuildInfo) -> Parts {
        // Before the HAL, because a spin inside `embassy_nrf::init` — waiting on
        // a crystal that never starts, say — leaves no executor to recover with.
        // The watchdog is the only thing that survives that, and it is what
        // makes a board that stops executing recoverable without touching it.
        #[cfg(feature = "usb-diag")]
        usb_diag::arm_boot_watchdog();

        // `mut` is needed only by the configurations whose pin macros borrow it
        // mutably (test mode with the status LED); a real-sensor build does not,
        // and would otherwise warn. Which one is right depends on the feature
        // set, so neither spelling is unconditionally correct.
        #[allow(unused_mut)]
        let mut peripherals = embassy_nrf::init(nrf_config());

        // Classify this reset before anything that can panic or hang, and arm
        // the marker that turns a hang into a diagnosis after the next reset.
        let boot = usb_diag::begin_boot();
        usb_diag::set_stage(usb_diag::Stage::HalInit);
        // Arm the reset trap here, not where safe mode actually runs. Safe mode
        // is reached *after* the controller starts, so a hang inside that call
        // never gets there — the watchdog resets, the next boot hangs
        // identically, and the board loops forever instead of parking somewhere
        // reachable. Arming on the decision rather than at the destination is
        // what makes a second failed boot land in the bootloader whatever the
        // failure was.
        #[cfg(feature = "usb-diag")]
        if matches!(boot, usb_diag::BootDecision::SafeMode(_)) {
            usb_diag::arm_bootloader_on_reset();
        }

        // Peripheral drivers do not select their own NVIC priority. Configure
        // all optional driver IRQs before any of them is enabled.
        embassy_nrf::interrupt::SAADC.set_priority(Priority::P3);
        embassy_nrf::interrupt::TWISPI0.set_priority(Priority::P3);
        embassy_nrf::interrupt::SPIM3.set_priority(Priority::P3);
        embassy_nrf::interrupt::USBD.set_priority(Priority::P3);

        // Drive the onboard active-low RGB directly during startup. This keeps
        // the diagnostic independent of both PWM drivers and of MPSL's
        // not-yet-ready critical-section implementation.
        #[cfg(feature = "status-led-onboard")]
        let (mut startup_red, mut startup_green, mut startup_blue) = {
            use embassy_nrf::gpio::{Level, Output, OutputDrive};

            (
                Output::new(
                    pins::status_led_red_pin!(peripherals).reborrow(),
                    Level::Low,
                    OutputDrive::Standard,
                ),
                Output::new(
                    pins::status_led_green_pin!(peripherals).reborrow(),
                    Level::High,
                    OutputDrive::Standard,
                ),
                Output::new(
                    pins::status_led_blue_pin!(peripherals).reborrow(),
                    Level::High,
                    OutputDrive::Standard,
                ),
            )
        };

        // Resolve this device's identity once and derive the advertised name and
        // the static-random BLE address from the same six bytes. They disagreed
        // before — the name said 7125 while the ID said AAAAAAAAAAAA — which is
        // the kind of inconsistency an app can reject a device over.
        //
        // `DEVICE_ID` ships as a placeholder: twelve identical nibbles, the same
        // on every unconfigured board. When it is left at that, or is malformed,
        // the chip's own FICR device ID is used instead — unique per board, and
        // what a real product would use as its serial.
        let device_id = parse_device_id(env!("DEVICE_ID"))
            .filter(|id| !is_placeholder_device_id(id))
            .unwrap_or_else(ficr_device_id);

        let name_buffer = mk_static!([u8; DEVICE_NAME_SIZE], [0u8; DEVICE_NAME_SIZE]);
        let device_name: &'static str = format_device_name(&device_id, name_buffer);
        info!("Device: {} (id {:02x})", device_name, device_id);

        usb_diag::set_stage(usb_diag::Stage::Identity);

        // Persist what the *previous* boot managed to record, while NVMC is
        // still ours. This is the only window, and it is what makes a failure
        // readable when USB, BLE and every other channel are down. Read it with:
        //   cargo run -p crimpdeq-hil --bin journal
        #[cfg(feature = "usb-diag")]
        usb_diag::journal::write_previous_boot();

        // VBUS must be sampled *before* the radio is enabled and takes `POWER`
        // over. Reading a restricted register afterwards returns zero, which
        // would look exactly like an unplugged board.
        #[cfg(feature = "usb-diag")]
        let initial_vbus = usb_diag::read_vbus();

        // Bring the BLE stack up before anything that awaits. The controller
        // wants the radio peripherals before anything else claims them, and a
        // failure here is the one worth seeing first.
        usb_diag::set_stage(usb_diag::Stage::ControllerInit);
        let (controller, mpsl, flash_peripheral) = init_controller(BleP {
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
            nvmc: peripherals.NVMC,
        });
        spawner.spawn(mpsl_task(mpsl).unwrap());
        spawner.spawn(storage::storage_task(flash_peripheral).unwrap());
        usb_diag::set_stage(usb_diag::Stage::ControllerReady);
        #[cfg(feature = "status-led-onboard")]
        {
            startup_red.set_high();
            startup_green.set_low();
        }

        // A static-random address derived from the same six bytes as the name,
        // so the address and the ID a client reads back describe one device.
        let mut address_seed = device_id;
        address_seed[5] |= 0xC0;
        static RESOURCES: static_cell::StaticCell<Resources> = static_cell::StaticCell::new();
        // The stack has to outlive the runner and the peripheral handle borrowed
        // from it, and the runner is handed to a task — so it is `'static` too,
        // not a local. `runner()` may be called exactly once, which is why it
        // goes straight into the spawn.
        static STACK: static_cell::StaticCell<
            Stack<'static, SoftdeviceController<'static>, DefaultPacketPool>,
        > = static_cell::StaticCell::new();
        let stack = STACK.init(
            trouble_host::new(controller, RESOURCES.init(Resources::new()))
                .set_random_address(Address::random(address_seed))
                .build(),
        );
        spawner.spawn(ble_task(stack.runner()).unwrap());
        let peripheral = stack.peripheral();

        let server = mk_static!(
            Server<'static>,
            Server::new_default(device_name).expect("Progressor GATT registration failed")
        );
        // Here, not two hundred lines below. The checkpoint used to sit after
        // the console had started and claim the GATT server as its milestone,
        // which made a hang in the USB block look like a hang in registration.
        usb_diag::set_stage(usb_diag::Stage::GattRegistered);

        #[cfg(feature = "usb-diag")]
        {
            static VBUS: static_cell::StaticCell<SoftwareVbusDetect> =
                static_cell::StaticCell::new();
            let vbus: &'static SoftwareVbusDetect =
                VBUS.init(SoftwareVbusDetect::new(false, false));
            // The task also holds HFXO for USBD, but only while USB power is
            // present, so the console costs next to nothing on battery.
            spawner.spawn(usb_diag::usb_power_task(vbus, mpsl, initial_vbus).unwrap());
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

        diag!("boot: crimpdeq {} ({})", device_name, build.app_version);
        diag!(
            "boot: reset reason {}, previous boot reached stage {} ({})",
            usb_diag::reset_reason().describe(),
            usb_diag::previous_stage() as u8,
            usb_diag::previous_stage().describe()
        );
        diag!(
            "boot: sensor={} adc={}Hz report={}Hz ratio={} samples/packet={}",
            build.sensor_name,
            rates::ADC_RATE_HZ,
            rates::REPORT_RATE_HZ,
            rates::DECIMATION_RATIO,
            rates::SAMPLES_PER_PACKET
        );

        // A boot that panicked or hung comes back here. Running the console and
        // nothing else keeps the path that accepts `dfu` independent of whatever
        // broke, which is the whole point: a board that cannot boot must still
        // be flashable without touching it.
        if let usb_diag::BootDecision::Recovered(reason) = boot {
            // Nobody is attached to diagnose it, so retry instead of parking.
            // See `BootDecision::Recovered`.
            warn!(
                "previous boot failed ({}); no host attached, booting normally",
                defmt::Debug2Format(&reason)
            );
            diag!("boot: previous boot failed; no host attached, booting normally");
        }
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
                    "SAFE MODE: the watchdog fired — the previous boot stopped executing {}",
                    usb_diag::previous_stage().describe()
                ),
            }
            diag!("SAFE MODE: send 'dfu' to flash, or 'clear' to try booting again");
            #[cfg(feature = "status-led-onboard")]
            {
                safe_mode_forever(
                    &mut startup_red,
                    &mut startup_green,
                    &mut startup_blue,
                    reason,
                )
                .await
            }
            #[cfg(not(feature = "status-led-onboard"))]
            {
                core::future::pending::<()>().await;
                unreachable!()
            }
        }

        // Now that interrupts and timers work, give a monitor opened right after
        // flashing a moment to attach before the rest of startup scrolls past.
        //
        // Checkpointed separately because this is the *only* call a normal boot
        // makes that a safe-mode boot does not — safe mode parks above it — so
        // it is the one place a working console cannot vouch for.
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

        #[cfg(feature = "status-led-onboard")]
        {
            startup_green.set_high();
            startup_blue.set_low();
        }

        // Only the page immediately below the factory bootloader is exposed to
        // calibration code; memory.x reserves it from the application image.
        // Writes are staged and made durable by `storage_task` inside an MPSL
        // timeslot, so they never stall the radio.
        let flash = storage::FlashStorage::new();

        // Bring up the bus a load cell is attached to. `pins` names the GPIOs;
        // `bus` says what protocol they speak. No driver is named here — which
        // converter answers on this bus is resolved in the binary.
        #[cfg(feature = "sensor-hx711")]
        let sensor_bus = {
            use embassy_nrf::gpio::{Input, Level, Output, OutputDrive, Pull};
            bus::SensorBus {
                data: Input::new(pins::hx711_data_pin!(peripherals), Pull::None),
                clock: Output::new(
                    pins::hx711_clock_pin!(peripherals),
                    Level::Low,
                    OutputDrive::Standard,
                ),
                delay: embassy_time::Delay,
                storage: flash,
            }
        };
        #[cfg(feature = "sensor-nau7802")]
        let sensor_bus = {
            let i2c_buffer = mk_static!([u8; 16], [0u8; 16]);
            bus::SensorBus {
                i2c: embassy_nrf::twim::Twim::new(
                    peripherals.TWISPI0,
                    Irqs,
                    pins::i2c_sda!(peripherals),
                    pins::i2c_scl!(peripherals),
                    embassy_nrf::twim::Config::default(),
                    i2c_buffer,
                ),
                delay: embassy_time::Delay,
                storage: flash,
            }
        };
        #[cfg(feature = "sensor-ads1220")]
        let sensor_bus = {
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
                pins::spi_sck!(peripherals),
                pins::spi_miso!(peripherals),
                pins::spi_mosi!(peripherals),
                spi_config,
            );
            let cs = Output::new(
                pins::spi_cs!(peripherals),
                Level::High,
                OutputDrive::Standard,
            );
            bus::SensorBus {
                spi: ExclusiveDevice::new(spi_bus, cs, embassy_time::Delay)
                    .expect("SPI chip-select"),
                // Pull-up so an absent or unpowered converter reads high and
                // times out as `NotReady`, rather than looking permanently ready
                // on a floating input.
                drdy: bus::Drdy::new(Input::new(pins::ads_drdy!(peripherals), Pull::Up)),
                delay: embassy_time::Delay,
                storage: flash,
            }
        };
        // No bus: a synthetic cell needs a clock where a real one has a ready
        // signal, and that clock is this controller's.
        #[cfg(feature = "test-mode")]
        let sensor_bus = bus::SensorBus {
            pacer: bus::TimerPacer::at_rate(rates::ADC_RATE_HZ),
            storage: flash,
        };

        // Announce the pipeline once, loudly. The test-mode banner is logged at
        // error level on purpose: it is the highest-visibility level defmt has,
        // so it survives a `DEFMT_LOG` set to anything at all, and a mocked
        // build can never be mistaken for a real one in a log capture.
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
            rates::ADC_RATE_HZ,
            rates::REPORT_RATE_HZ,
            rates::DECIMATION_RATIO,
            rates::SAMPLES_PER_PACKET,
            rates::PACKETS_PER_SECOND,
            rates::DATA_POINT_QUEUE_DEPTH
        );
        if !rates::REPORT_PERIOD_IS_WHOLE_US {
            defmt::warn!(
                "Report rate {} Hz is not a whole number of microseconds per sample; timestamps \
                 stay drift-free but are not evenly spaced to the microsecond",
                rates::REPORT_RATE_HZ
            );
        }

        // The XIAO's battery divider is enabled by holding P0.14 low. P0.31 is
        // AIN7_BAT; the 12-bit SAADC with the internal reference and 1/6 gain
        // has a 3.6 V input range.
        let battery_enable = embassy_nrf::gpio::Output::new(
            pins::battery_enable_pin!(peripherals),
            embassy_nrf::gpio::Level::Low,
            embassy_nrf::gpio::OutputDrive::Standard,
        );
        let mut battery_channel = ChannelConfig::single_ended(pins::battery_gpio!(peripherals));
        battery_channel.reference = saadc::Reference::Internal;
        battery_channel.gain = saadc::Gain::Gain1_6;
        // Acquisition time, and it is not a default worth accepting. The
        // divider's Thevenin source impedance is 1M || 510k ~= 338 kOhm, and
        // Nordic's acquisition-time table allows only ~100 kOhm at the 10 us
        // embassy defaults to. Under-acquisition does not error — the sampling
        // capacitor simply never finishes charging, so every reading comes out
        // *low* by an amount nothing reports. 40 us covers 800 kOhm, and costs
        // ~240 us per burst against a read that sleeps between them anyway.
        battery_channel.time = saadc::Time::_40US;
        let mut battery_config = SaadcConfig::default();
        battery_config.resolution = saadc::Resolution::_12bit;
        // Enables hardware BURST, so one `sample()` is eight conversions.
        battery_config.oversample = saadc::Oversample::Over8x;
        let battery_adc = Saadc::new(peripherals.SAADC, Irqs, battery_config, [battery_channel]);
        // Offset calibration. Nordic specifies the SAADC's offset error *after*
        // this has run, so skipping it leaves an unspecified DC error on every
        // reading — invisible, because an offset looks exactly like a battery
        // that is slightly more or less charged than it is.
        battery_adc.calibrate().await;
        // Charge at 100 mA rather than the 50 mA the board defaults to. Low puts
        // a second resistor across the charger's current-setting one, so those
        // are the only two rates. Needs a pack of at least 100 mAh.
        let charge_current = embassy_nrf::gpio::Output::new(
            pins::charge_current_pin!(peripherals),
            embassy_nrf::gpio::Level::Low,
            embassy_nrf::gpio::OutputDrive::Standard,
        );
        let battery = ports::BoardBattery::new(battery_adc, battery_enable, charge_current);
        usb_diag::set_stage(usb_diag::Stage::SensorsReady);
        diag!("boot: sensor and battery ADC initialized");

        #[cfg(feature = "status-led-onboard")]
        {
            startup_red.set_high();
            startup_green.set_high();
            startup_blue.set_high();
        }

        // Build the status display last, after the startup RGB has been dropped:
        // the onboard light wants the same three pins, and the PWM driver cannot
        // claim them while the plain GPIO handles are alive.
        #[cfg(feature = "status-led-onboard")]
        let onboard = {
            drop(startup_red);
            drop(startup_green);
            drop(startup_blue);
            crate::onboard_light::OnboardRgbLight::new(
                peripherals.PWM1,
                pins::status_led_red_pin!(peripherals),
                pins::status_led_green_pin!(peripherals),
                pins::status_led_blue_pin!(peripherals),
            )
        };
        #[cfg(feature = "status-led-external")]
        let external = crate::ws2812_light::Ws2812Light::new(
            peripherals.PWM0,
            pins::status_led_data_pin!(peripherals),
        );

        // Test mode is an overlay applied by `Lights`, not a state — see
        // `crimpdeq_core::platform::light`.
        #[cfg(all(feature = "status-led-onboard", feature = "status-led-external"))]
        let indicator = crimpdeq_core::platform::Lights::new(
            crimpdeq_core::platform::Fanout::new(onboard, external),
            cfg!(feature = "test-mode"),
        );
        #[cfg(all(feature = "status-led-onboard", not(feature = "status-led-external")))]
        let indicator = crimpdeq_core::platform::Lights::new(onboard, cfg!(feature = "test-mode"));
        #[cfg(all(feature = "status-led-external", not(feature = "status-led-onboard")))]
        let indicator = crimpdeq_core::platform::Lights::new(external, cfg!(feature = "test-mode"));
        #[cfg(not(any(feature = "status-led-onboard", feature = "status-led-external")))]
        let indicator = crimpdeq_core::platform::NoIndicator;

        let channels = mk_static!(DataPointChannels, DataPointChannels::new());

        Parts {
            device_name,
            device_id,
            sensor_bus,
            battery,
            indicator,
            channels,
            server,
            peripheral,
        }
    }
}
