//! This board's implementations of the [`crimpdeq_core::platform`] ports.
//!
//! Each one is a few lines, and that is the point: everything genuinely specific
//! to the nRF52840 — the RTC behind `Instant`, the critical section, the two
//! `embassy_sync` channels, the PWM driving both LEDs — stays here, and the
//! application above sees only the trait.

#[cfg(feature = "status-led")]
use crimpdeq_core::{platform::Indicator, status::DeviceStatus};
use crimpdeq_core::{
    platform::{Clock, PacketSink, StateCell},
    progressor::{Response, state::DeviceState},
};

use crate::{
    DEVICE_STATE,
    progressor::{DataPoint, DataPointChannels, now_ms},
};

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

/// The one shared [`DeviceState`], behind a critical section.
///
/// Zero-sized, because the state itself is the `DEVICE_STATE` static. This type
/// exists to give the application a handle it can hold without knowing that.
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

    fn try_send_measurement(&self, samples: &[(f32, u32)]) -> bool {
        DataPoint::from_response(Response::WeightMeasurement(samples)).try_send_measurement(self)
    }

    fn clear(&self) {
        DataPointChannels::clear(self);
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
