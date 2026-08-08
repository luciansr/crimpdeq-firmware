//! This board's implementations of the [`crimpdeq_core::platform`] ports.
//!
//! Each one is a few lines, and that is the point: everything genuinely specific
//! to the nRF52840 — the RTC behind `Instant`, the critical section, the two
//! `embassy_sync` channels, the PWM driving both LEDs — stays here, and the
//! application above sees only the trait.

use core::cell::RefCell;

#[cfg(feature = "status-led")]
use crimpdeq_core::{platform::Indicator, status::DeviceStatus};
use crimpdeq_core::{
    platform::{BatterySensor, Clock, PacketSink, PowerControl, StateCell},
    progressor::{Response, state::DeviceState},
};
use critical_section::Mutex;
use embassy_nrf::{gpio::Output, saadc::Saadc};
use embassy_time::{Duration, Timer};

use crate::progressor::{DataPoint, DataPointChannels, now_ms};

/// The board's monotonic clock, backed by `embassy_time`.
///
/// Zero-sized: `Instant::now()` reads the RTC, so there is no state to carry and
/// handing a copy to every task costs nothing.
#[derive(Clone, Copy, Debug, Default)]
pub struct BoardClock;

impl Clock for BoardClock {
    fn now_ms(&self) -> u32 {
        now_ms()
    }
}

/// The one shared [`DeviceState`].
///
/// A `critical_section::Mutex<RefCell<_>>` because this controller is
/// single-core with a cooperative executor: the only concurrent access is from
/// an interrupt, and masking them is both the cheapest and the only correct
/// answer here. A different controller is free to answer the port differently.
static DEVICE_STATE: Mutex<RefCell<DeviceState>> = Mutex::new(RefCell::new(DeviceState::new()));

/// The shared device state, as a [`StateCell`].
///
/// Zero-sized, because the state itself is the static above. This type exists to
/// give the application a handle it can hold without knowing that.
#[derive(Clone, Copy, Debug, Default)]
pub struct SharedState;

impl StateCell for SharedState {
    fn with<R>(&self, f: impl FnOnce(&DeviceState) -> R) -> R {
        critical_section::with(|cs| f(&DEVICE_STATE.borrow_ref(cs)))
    }

    fn with_mut<R>(&self, f: impl FnOnce(&mut DeviceState) -> R) -> R {
        critical_section::with(|cs| f(&mut DEVICE_STATE.borrow_ref_mut(cs)))
    }
}

/// The two notification queues, as the application's outbound port.
///
/// The lossy/lossless split the port describes is structural here: they are
/// separate channels, so the eviction that makes room for a measurement packet
/// can never reach a pending command response.
impl PacketSink for DataPointChannels {
    async fn send_response(&self, response: Response<'_>) {
        self.control.send(DataPoint::from_response(response)).await;
    }

    fn try_send_response(&self, response: Response<'_>) -> bool {
        // `try_send`, not `send`: this is called from inside the connection
        // loop, which is what the queue is drained *through*. Waiting here for
        // room would deadlock rather than back-pressure. A full control queue
        // means four commands went unanswered, which is pathological.
        self.control
            .try_send(DataPoint::from_response(response))
            .is_err()
    }

    fn try_send_measurement(&self, samples: &[(f32, u32)]) -> bool {
        DataPoint::from_response(Response::WeightMeasurement(samples)).try_send_measurement(self)
    }

    fn clear(&self) {
        DataPointChannels::clear(self);
    }
}

/// This board's battery, converted to millivolts here and nowhere else.
///
/// The whole of the board-specific arithmetic lives in this one impl: a 12-bit
/// SAADC reading against the 0.6 V internal reference at 1/6 gain, through the
/// XIAO's built-in ~3:1 divider on P0.31, whose active-low enable on P0.14 is
/// held low for the life of this struct by the `_enable` handle. A controller
/// with a fuel gauge would implement the same port with no arithmetic at all.
///
/// The twenty-sample average is here rather than in the application for the same
/// reason: how many conversions a usable reading takes is a property of *this*
/// converter, and a part that averages in hardware would need none.
pub struct BoardBattery {
    adc: Saadc<'static, 1>,
    /// Holds the divider enabled. Never read; dropping it would disable it.
    _enable: Output<'static>,
}

impl BoardBattery {
    /// Number of conversions averaged into one reading.
    const OVERSAMPLES: usize = 20;
    /// Settling time between conversions.
    const SETTLE_MS: u64 = 10;

    // The four numbers that turn a SAADC count into a pack voltage. They are
    // this board's — the reference and gain come from how `Board::init`
    // configures the converter, the ratio from the resistors Seeed fitted — so
    // they are named here, and `crimpdeq_core::battery` is handed them rather
    // than knowing them. The arithmetic they feed is host-tested there, which a
    // `no_std` board crate could not do.
    /// Full-scale count of the 12-bit SAADC.
    const SAADC_FULL_SCALE_COUNTS: u32 = 4095;
    /// Input range: the 0.6 V internal reference at 1/6 gain.
    const SAADC_FULL_SCALE_MV: u32 = 3600;
    /// The XIAO's built-in battery divider, ~1 MΩ over 510 kΩ.
    const DIVIDER_RATIO: u32 = 3;

    /// Take ownership of the ADC channel and the divider enable.
    pub fn new(adc: Saadc<'static, 1>, enable: Output<'static>) -> Self {
        Self {
            adc,
            _enable: enable,
        }
    }
}

impl BatterySensor for BoardBattery {
    async fn read_mv(&mut self) -> u32 {
        let mut total: i32 = 0;
        let mut sample = [0i16; 1];
        for _ in 0..Self::OVERSAMPLES {
            self.adc.sample(&mut sample).await;
            total += sample[0] as i32;
            Timer::after(Duration::from_millis(Self::SETTLE_MS)).await;
        }
        let raw = (total / Self::OVERSAMPLES as i32) as i16;
        defmt::debug!("SAADC battery raw: {:?}", raw);
        crimpdeq_core::battery::battery_mv_from_counts(
            raw,
            Self::SAADC_FULL_SCALE_COUNTS,
            Self::SAADC_FULL_SCALE_MV,
            Self::DIVIDER_RATIO,
        )
    }
}

/// This board's power switch.
///
/// Zero-sized: `POWER` is a memory-mapped peripheral and the calibration flush
/// goes through a module-level queue, so there is nothing to carry.
#[derive(Clone, Copy, Debug, Default)]
pub struct BoardPower;

impl PowerControl for BoardPower {
    async fn flush_storage(&mut self) {
        crate::storage::flush_pending().await;
    }

    async fn power_off(&mut self) {
        // `POWER` is the application's again, so System OFF is a plain register
        // write. Under S140 this had to be a supervisor call.
        embassy_nrf::pac::POWER
            .systemoff()
            .write(|register| register.set_systemoff(true));
        // With a debugger attached Nordic may emulate system-off and return.
        // Never resume normal firmware from that half-shut-down state.
        loop {
            cortex_m::asm::wfe();
        }
    }
}

/// Both RGB indicators, as the application's status display.
#[cfg(feature = "status-led")]
impl Indicator for crate::status_led::StatusLed<'static> {
    async fn show(&mut self, status: DeviceStatus) {
        self.update(status).await;
    }

    async fn off(&mut self) {
        crate::status_led::StatusLed::off(self).await;
    }

    fn refresh_hz(&self) -> u32 {
        crate::status_led::REFRESH_HZ
    }
}

/// Whatever this board shows status on.
///
/// `#[embassy_executor::task]` needs a concrete type, so the choice is made once
/// here rather than at every call site. A build without the LED gets
/// [`NoIndicator`], which is zero-sized and whose methods are empty — the
/// application runs the same loop either way and the linker drops what it would
/// have called.
#[cfg(feature = "status-led")]
pub type BoardIndicator = crate::status_led::StatusLed<'static>;
/// Whatever this board shows status on. See the `status-led` variant.
#[cfg(not(feature = "status-led"))]
pub type BoardIndicator = crimpdeq_core::platform::NoIndicator;
