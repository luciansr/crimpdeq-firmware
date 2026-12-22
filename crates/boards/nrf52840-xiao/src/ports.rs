//! This board's implementations of the [`crimpdeq_core::platform`] ports.
//!
//! Each one is a few lines, and that is the point: everything genuinely specific
//! to the nRF52840 — the RTC behind `Instant`, the critical section, the two
//! `embassy_sync` channels, the PWM driving both LEDs — stays here, and the
//! application above sees only the trait.

use core::cell::RefCell;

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
/// XIAO's built-in 1 MΩ / 510 kΩ divider on P0.31, whose active-low enable on
/// P0.14 is held low for the life of this struct by the `_enable` handle. A
/// controller with a fuel gauge would implement the same port with no arithmetic
/// at all.
///
/// The multi-sample average is here rather than in the application for the same
/// reason: how many conversions a usable reading takes is a property of *this*
/// converter, and a part that averages in hardware would need none.
///
/// **This does not block the executor.** `Saadc::sample()` suspends on the END
/// interrupt rather than spinning, and the SAADC's IRQ sits at `P3` — below
/// MPSL's P0/P1 — so the radio preempts the converter and never the reverse.
/// Keep it that way: the one spin in embassy's SAADC driver is on *future drop*,
/// so wrapping `read_mv` in a `select` or a timeout would introduce a busy-wait
/// that is not here today.
pub struct BoardBattery {
    adc: Saadc<'static, 1>,
    /// Holds the divider enabled. Never read; dropping it would disable it.
    ///
    /// **Held low permanently, and deliberately.** Releasing it between reads
    /// would save the ~2.3 µA the divider draws, and it is the wrong trade:
    /// Seeed's guidance is explicit that with P0.14 high, P0.31 rises to about
    /// 3.6 V while charging — its own input limit — so pulsing this pin to save
    /// two microamps risks the pin the measurement depends on. The current is
    /// the documented price of the safe configuration.
    _enable: Output<'static>,
    /// Holds the charger at 100 mA. Never read; dropping it would float the pin
    /// and fall back to 50 mA.
    _charge_current: Output<'static>,
}

impl BoardBattery {
    /// Software reads averaged into one reported value.
    ///
    /// Four, not the twenty this used to take. The SAADC already averages 8
    /// conversions in hardware (`Oversample::Over8x` sets BURST, so one
    /// `sample()` really is eight conversions), so twenty software reads meant
    /// 160 conversions spread over 200 ms of wall time to resolve a voltage that
    /// moves over hours. Four reads is 32 conversions in ~10 ms — the same noise
    /// floor, a twentieth of the window.
    const OVERSAMPLES: usize = 4;
    /// Settling time between reads.
    ///
    /// The divider's ~338 kΩ source impedance is what needs settling, and
    /// `Time::_40US` (set in `Board::init`) is what actually pays for that.
    /// This is only spacing between bursts.
    const SETTLE_MS: u64 = 2;

    // The five numbers that turn a SAADC count into a pack voltage. They are
    // this board's — the reference and gain come from how `Board::init`
    // configures the converter, the resistors from what Seeed fitted — so they
    // are named here, and `crimpdeq_core::battery` is handed them rather than
    // knowing them. The arithmetic they feed is host-tested there, which a
    // `no_std` board crate could not do.
    /// Counts spanning the SAADC's full-scale input.
    ///
    /// 4096, not 4095. `RESULT = V * (GAIN/REFERENCE) * 2^RESOLUTION`, so a
    /// full-scale input maps to 4096 and saturates at 4095 — 4095 is the largest
    /// count, not the span.
    const SAADC_FULL_SCALE_COUNTS: u32 = 4096;
    /// Input range: the 0.6 V internal reference at 1/6 gain.
    const SAADC_FULL_SCALE_MV: u32 = 3600;
    // The XIAO's built-in battery divider: 1 MΩ from BAT to P0.31, 510 kΩ from
    // P0.31 to the P0.14 enable. Passed as the two resistors rather than a
    // ratio because 1510/510 = 2.96078 is not an integer, and rounding it to 3
    // over-reported every reading by 1.32% — see
    // `crimpdeq_core::battery::battery_mv_from_divided_counts`.
    /// High side of the divider, BAT to P0.31.
    const DIVIDER_HIGH_OHMS: u32 = 1_000_000;
    /// Low side of the divider, P0.31 to the P0.14 enable.
    const DIVIDER_LOW_OHMS: u32 = 510_000;

    /// Take ownership of the ADC channel, the divider enable and the charge
    /// current select.
    pub fn new(
        adc: Saadc<'static, 1>,
        enable: Output<'static>,
        charge_current: Output<'static>,
    ) -> Self {
        Self {
            adc,
            _enable: enable,
            _charge_current: charge_current,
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
        crimpdeq_core::battery::battery_mv_from_divided_counts(
            raw,
            Self::SAADC_FULL_SCALE_COUNTS,
            Self::SAADC_FULL_SCALE_MV,
            Self::DIVIDER_HIGH_OHMS,
            Self::DIVIDER_LOW_OHMS,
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

/// Whatever this board shows status on.
///
/// Four cases, resolved to one concrete type because
/// `#[embassy_executor::task]` needs one and async trait methods are not
/// object-safe. Each light is an independent [`RgbTarget`] with its own
/// brightness; `Lights` does the status→colour mapping and the test-mode
/// overlay, both host-tested in `crimpdeq-core`, and `Fanout` drives two lights
/// from one status. A build with no light at all gets [`NoIndicator`], which is
/// zero-sized with empty methods — the application runs the same loop either way
/// and the linker drops what it would have called.
///
/// Same pattern as `bus.rs` and the binary's `sensor.rs`: a `cfg` cascade of
/// type aliases, because the alias has to stay concrete somewhere.
#[cfg(all(feature = "status-led-onboard", feature = "status-led-external"))]
pub type BoardIndicator = crimpdeq_core::platform::Lights<
    crimpdeq_core::platform::Fanout<
        crate::onboard_light::OnboardRgbLight<'static>,
        crate::ws2812_light::Ws2812Light<'static>,
    >,
>;
/// The production configuration: the XIAO's built-in RGB and nothing else.
#[cfg(all(feature = "status-led-onboard", not(feature = "status-led-external")))]
pub type BoardIndicator =
    crimpdeq_core::platform::Lights<crate::onboard_light::OnboardRgbLight<'static>>;
/// The external WS2812 alone.
#[cfg(all(feature = "status-led-external", not(feature = "status-led-onboard")))]
pub type BoardIndicator =
    crimpdeq_core::platform::Lights<crate::ws2812_light::Ws2812Light<'static>>;
/// No indicator at all.
#[cfg(not(any(feature = "status-led-onboard", feature = "status-led-external")))]
pub type BoardIndicator = crimpdeq_core::platform::NoIndicator;
