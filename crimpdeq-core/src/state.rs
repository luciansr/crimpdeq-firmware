//! Device state machine.
//!
//! Mirrors the firmware's `DeviceState`, but with time **injected**: methods that
//! need the current time take a `now_ms`/`now_us` argument instead of reading a
//! hardware clock, so every transition is deterministically testable. The
//! firmware passes `esp_hal::time::Instant::now()`-derived values.
use crate::{CalibrationPoint, MAX_CALIBRATION_POINTS};

/// Status of the weight-measurement task.
#[derive(Copy, Debug, Clone, PartialEq)]
pub enum MeasurementTaskStatus {
    /// Measurements are enabled.
    Enabled,
    /// Measurements are disabled.
    Disabled,
    /// Device is in calibration mode with a target weight (kg).
    Calibration(f32),
    /// Taring the scale.
    Tare,
    /// Restores default calibration values.
    DefaultCalibration,
    /// Get the calibration values.
    GetCalibration,
}

/// Reason why the device is transitioning to sleep.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum SleepReason {
    /// No user or BLE activity has been observed for too long.
    IdleTimeout,
    /// The mobile app explicitly requested device shutdown.
    ShutdownCommand,
}

/// Sleep transition state.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum SleepState {
    /// Device is fully awake.
    Awake,
    /// Deep sleep has been requested and peripherals are shutting down.
    Requested(SleepReason),
    /// Peripherals are powered down and deep sleep can be entered.
    Ready(SleepReason),
}

/// Device state.
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceState {
    /// Measurement status.
    pub measurement_status: MeasurementTaskStatus,
    /// Start time of the measurement, in microseconds.
    pub start_time: u32,
    /// Calibration points `(raw_value, weight_kg)`.
    pub calibration_points: [CalibrationPoint; MAX_CALIBRATION_POINTS],
    /// Number of calibration points currently stored.
    pub calibration_point_count: usize,
    /// Battery voltage, in millivolts.
    pub battery_voltage: u32,
    /// Timestamp of the last user-visible activity, in milliseconds.
    pub last_activity_time_ms: u32,
    /// Whether BLE is currently connected.
    pub ble_connected: bool,
    /// Current sleep transition state.
    pub sleep_state: SleepState,
}

impl Default for DeviceState {
    fn default() -> Self {
        Self {
            measurement_status: MeasurementTaskStatus::Disabled,
            start_time: 0,
            calibration_points: [(0.0, 0.0); MAX_CALIBRATION_POINTS],
            calibration_point_count: 0,
            battery_voltage: 4300,
            last_activity_time_ms: 0,
            ble_connected: false,
            sleep_state: SleepState::Awake,
        }
    }
}

impl DeviceState {
    /// Cancel a *pending idle* sleep (not a shutdown request).
    fn cancel_idle_sleep_request(&mut self) {
        match self.sleep_state {
            SleepState::Requested(SleepReason::IdleTimeout)
            | SleepState::Ready(SleepReason::IdleTimeout) => {
                self.sleep_state = SleepState::Awake;
            }
            SleepState::Awake | SleepState::Requested(_) | SleepState::Ready(_) => {}
        }
    }

    /// Record user-visible activity so idle sleep can be postponed.
    pub fn record_activity(&mut self, now_ms: u32) {
        self.cancel_idle_sleep_request();
        self.last_activity_time_ms = now_ms;
    }

    /// Start a measurement.
    pub fn start_measurement(&mut self, now_us: u32, now_ms: u32) {
        self.record_activity(now_ms);
        self.start_time = now_us;
        self.measurement_status = MeasurementTaskStatus::Enabled;
    }

    /// Stop the current measurement.
    pub fn stop_measurement(&mut self, now_ms: u32) {
        self.record_activity(now_ms);
        self.measurement_status = MeasurementTaskStatus::Disabled;
    }

    /// Start taring the scale.
    pub fn tare(&mut self, now_ms: u32) {
        self.record_activity(now_ms);
        self.measurement_status = MeasurementTaskStatus::Tare;
    }

    /// Set calibration mode with the given weight (kg).
    pub fn calibrate(&mut self, weight: f32, now_ms: u32) {
        self.record_activity(now_ms);
        self.measurement_status = MeasurementTaskStatus::Calibration(weight);
    }

    /// Request the current calibration values.
    pub fn get_calibration(&mut self, now_ms: u32) {
        self.record_activity(now_ms);
        self.measurement_status = MeasurementTaskStatus::GetCalibration;
    }

    /// Reset to default calibration.
    pub fn reset_calibration(&mut self, now_ms: u32) {
        self.record_activity(now_ms);
        self.measurement_status = MeasurementTaskStatus::DefaultCalibration;
    }

    /// Mark BLE as connected.
    pub fn on_ble_connected(&mut self, now_ms: u32) {
        self.ble_connected = true;
        self.record_activity(now_ms);
    }

    /// Mark BLE as disconnected.
    pub fn on_ble_disconnected(&mut self, now_ms: u32) {
        self.ble_connected = false;
        self.record_activity(now_ms);
    }

    /// Returns true when BLE is currently connected.
    pub fn is_ble_connected(&self) -> bool {
        self.ble_connected
    }

    /// Elapsed inactivity time, in milliseconds.
    pub fn get_inactivity_elapsed_ms(&self, now_ms: u32) -> u32 {
        now_ms.wrapping_sub(self.last_activity_time_ms)
    }

    /// Request deep sleep. Peripherals are powered down first.
    pub fn request_sleep(&mut self, reason: SleepReason) {
        if self.sleep_state == SleepState::Awake {
            self.measurement_status = MeasurementTaskStatus::Disabled;
            self.sleep_state = SleepState::Requested(reason);
        }
    }

    /// Mark that peripherals are powered down and deep sleep can start.
    pub fn mark_sleep_ready(&mut self) {
        if let SleepState::Requested(reason) = self.sleep_state {
            self.sleep_state = SleepState::Ready(reason);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn start_measurement_sets_time_and_status() {
        let mut state = DeviceState::default();
        state.start_measurement(123_456, 100);
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Enabled);
        assert_eq!(state.start_time, 123_456);
        assert_eq!(state.last_activity_time_ms, 100);
    }

    #[test]
    fn stop_tare_calibrate_transitions() {
        let mut state = DeviceState::default();
        state.tare(1);
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Tare);
        state.calibrate(12.5, 2);
        assert_eq!(
            state.measurement_status,
            MeasurementTaskStatus::Calibration(12.5)
        );
        state.get_calibration(3);
        assert_eq!(
            state.measurement_status,
            MeasurementTaskStatus::GetCalibration
        );
        state.reset_calibration(4);
        assert_eq!(
            state.measurement_status,
            MeasurementTaskStatus::DefaultCalibration
        );
        state.stop_measurement(5);
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Disabled);
        assert_eq!(state.last_activity_time_ms, 5);
    }

    #[test]
    fn inactivity_elapsed_wraps() {
        let mut state = DeviceState::default();
        state.record_activity(10);
        assert_eq!(state.get_inactivity_elapsed_ms(60), 50);
        // Wrapping around u32.
        state.record_activity(u32::MAX);
        assert_eq!(state.get_inactivity_elapsed_ms(4), 5);
    }

    #[test]
    fn activity_cancels_idle_sleep_but_not_shutdown() {
        let mut state = DeviceState::default();
        state.request_sleep(SleepReason::IdleTimeout);
        assert_eq!(
            state.sleep_state,
            SleepState::Requested(SleepReason::IdleTimeout)
        );
        state.record_activity(1);
        assert_eq!(state.sleep_state, SleepState::Awake);

        // A shutdown request is not cancelled by activity.
        state.request_sleep(SleepReason::ShutdownCommand);
        state.record_activity(2);
        assert_eq!(
            state.sleep_state,
            SleepState::Requested(SleepReason::ShutdownCommand)
        );
    }

    #[test]
    fn request_sleep_only_from_awake_and_mark_ready() {
        let mut state = DeviceState::default();
        state.start_measurement(0, 0);
        state.request_sleep(SleepReason::IdleTimeout);
        // Measurement disabled and sleep requested.
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Disabled);
        assert_eq!(
            state.sleep_state,
            SleepState::Requested(SleepReason::IdleTimeout)
        );
        // A second request while not awake is ignored.
        state.request_sleep(SleepReason::ShutdownCommand);
        assert_eq!(
            state.sleep_state,
            SleepState::Requested(SleepReason::IdleTimeout)
        );
        state.mark_sleep_ready();
        assert_eq!(
            state.sleep_state,
            SleepState::Ready(SleepReason::IdleTimeout)
        );
    }

    #[test]
    fn ble_connect_disconnect_tracks_activity() {
        let mut state = DeviceState::default();
        state.on_ble_connected(7);
        assert!(state.is_ble_connected());
        assert_eq!(state.last_activity_time_ms, 7);
        state.on_ble_disconnected(9);
        assert!(!state.is_ble_connected());
        assert_eq!(state.last_activity_time_ms, 9);
    }
}
