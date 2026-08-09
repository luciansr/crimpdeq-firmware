//! The device-state machine, and what a control-point command does to it.
//!
//! This is the half of the protocol that has state but still no hardware. It
//! used to live in the firmware for one reason: [`DeviceState`] read the clock
//! directly, through `embassy_time::Instant::now()`. That single call is what
//! kept ~250 lines of decision-making out of reach of the host test suite.
//!
//! So the clock is a parameter now. Every method that records activity takes
//! `now_ms`, a monotonic millisecond count whose origin does not matter — only
//! differences are ever used, and they are computed with `wrapping_sub` so a
//! 32-bit counter rolling over after ~49 days is a non-event.
//!
//! Nothing here logs. The firmware wraps [`process`] and logs from there, which
//! is why the outcome type below names *why* a command was rejected rather than
//! quietly returning nothing.

use crate::progressor::{ControlOpCode, DEVICE_ID_SIZE, PLACEHOLDER_DEVICE_ID, Response};

/// Maximum number of calibration points to store.
pub const MAX_CALIBRATION_POINTS: usize = 20;

/// Calibration point storing raw value and known weight.
pub type CalibrationPoint = (f32, f32);

/// Status of the weight measurement task.
#[derive(Copy, Debug, Clone, PartialEq)]
pub enum MeasurementTaskStatus {
    /// Measurements are enabled.
    Enabled,
    /// Measurements are disabled.
    Disabled,
    /// Device is in calibration mode with target weight.
    Calibration(f32),
    /// Taring the scale (used in ClimbHarder App).
    Tare,
    /// Restores default calibration values.
    DefaultCalibration,
    /// Get the calibration values.
    GetCalibration,
}

/// Reason why the device is transitioning to sleep.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SleepReason {
    /// No user or BLE activity has been observed for too long.
    IdleTimeout,
    /// The mobile app explicitly requested device shutdown.
    ShutdownCommand,
}

/// Sleep transition state.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SleepState {
    /// Device is fully awake.
    Awake,
    /// Deep sleep has been requested and peripherals are shutting down.
    Requested(SleepReason),
    /// Peripherals are powered down and deep sleep can be entered.
    Ready(SleepReason),
}

/// Which peak-RFD command is running.
///
/// A single measurement reports one peak and stops; a series keeps reporting a
/// peak per attempt until measurement is stopped.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RfdMode {
    /// One peak, answered by response `0x02`.
    Single,
    /// Repeated peaks, each answered by response `0x03`.
    Series,
}

/// Device state management.
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceState {
    /// Measurement status.
    pub measurement_status: MeasurementTaskStatus,
    /// Monotonic counter bumped each time a measurement starts.
    ///
    /// The measurement task watches this so it knows to reset the resampler,
    /// which is what makes reported timestamps start from zero on every run.
    pub measurement_epoch: u32,
    /// Calibration points (raw value, weight).
    pub calibration_points: [CalibrationPoint; MAX_CALIBRATION_POINTS],
    /// Number of calibration points currently stored.
    pub calibration_point_count: usize,
    /// Battery voltage in millivolts.
    pub battery_voltage: u32,
    /// Timestamp of the last user-visible activity.
    pub last_activity_time_ms: u32,
    /// Whether BLE is currently connected.
    pub ble_connected: bool,
    /// Current sleep transition state.
    pub sleep_state: SleepState,
    /// Most recently reported load, in kilograms — drives the status LED.
    pub latest_load_kg: f32,
    /// The peak-RFD mode currently requested, if any.
    pub rfd_mode: Option<RfdMode>,
    /// Bumped when a peak-RFD measurement is requested, so the measurement task
    /// can tell a new request from the one it is already running.
    pub rfd_epoch: u32,
    /// This device's Progressor ID.
    ///
    /// Resolved once at boot: the `DEVICE_ID` build variable when it holds a real
    /// serial, otherwise the chip's own FICR device ID. Held here rather than read
    /// from `env!` at the point of use so the advertised name and the reported ID
    /// cannot disagree — they are formatted from this one value.
    pub device_id: [u8; DEVICE_ID_SIZE],
    /// The application version string reported by `GetAppVersion`.
    ///
    /// Here for the same reason as `device_id`, and for one more: the version is
    /// a build variable of the *firmware* crate, so this crate cannot read it
    /// with `env!`. Boot resolves it once and stores it alongside the identity it
    /// belongs with.
    pub app_version: &'static [u8],
    /// A test-mode command waiting for the measurement task to apply it.
    #[cfg(feature = "test-mode")]
    pub pending_test_command: Option<crate::progressor::TestCommand>,
}

impl Default for DeviceState {
    fn default() -> Self {
        Self::new()
    }
}

impl DeviceState {
    /// The state a device boots into, before identity is resolved.
    ///
    /// `const` so the firmware can put it straight in a `static` rather than
    /// spelling every field out at the declaration — which it did, and which
    /// meant a new field had to be added in two places or the build broke in the
    /// one file least able to explain why.
    pub const fn new() -> Self {
        Self {
            measurement_status: MeasurementTaskStatus::Disabled,
            measurement_epoch: 0,
            calibration_points: [(0.0, 0.0); MAX_CALIBRATION_POINTS],
            calibration_point_count: 0,
            // Seeded rather than left at zero, because an app can poll `0x6F`
            // before the battery task's first read lands and a zero reads as a
            // dead pack. This used to be 4300, which no single-cell LiPo reaches
            // — an app showing "4.3 V" is being told something impossible. The
            // nominal is a plausible full pack and is already the value a bench
            // board substitutes.
            battery_voltage: crate::battery::NOMINAL_BATTERY_MV,
            last_activity_time_ms: 0,
            ble_connected: false,
            sleep_state: SleepState::Awake,
            latest_load_kg: 0.0,
            rfd_mode: None,
            rfd_epoch: 0,
            device_id: PLACEHOLDER_DEVICE_ID,
            app_version: b"",
            #[cfg(feature = "test-mode")]
            pending_test_command: None,
        }
    }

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
    ///
    /// Bumping the epoch tells the measurement task to reset the resampler, so
    /// the first reported sample of every run is stamped from zero.
    pub fn start_measurement(&mut self, now_ms: u32) {
        self.record_activity(now_ms);
        self.measurement_epoch = self.measurement_epoch.wrapping_add(1);
        self.measurement_status = MeasurementTaskStatus::Enabled;
    }

    /// Stop the current measurement.
    pub fn stop_measurement(&mut self, now_ms: u32) {
        self.record_activity(now_ms);
        self.measurement_status = MeasurementTaskStatus::Disabled;
        // A peak-RFD run rides on the measurement path, so stopping measurement
        // ends it too; leaving it armed would restart it on the next unrelated
        // StartMeasurement.
        self.rfd_mode = None;
    }

    /// Start taring process.
    pub fn tare(&mut self, now_ms: u32) {
        self.record_activity(now_ms);
        self.measurement_status = MeasurementTaskStatus::Tare;
    }

    /// Set calibration mode with the given weight.
    pub fn calibrate(&mut self, weight: f32, now_ms: u32) {
        self.record_activity(now_ms);
        self.measurement_status = MeasurementTaskStatus::Calibration(weight);
    }

    /// Request the stored calibration values.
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

    /// Get elapsed inactivity time in milliseconds.
    ///
    /// `wrapping_sub` so a 32-bit millisecond counter wrapping — which it does
    /// after about 49 days — reads as a small elapsed time rather than as four
    /// billion milliseconds of idleness that would sleep the device instantly.
    pub fn get_inactivity_elapsed_ms(&self, now_ms: u32) -> u32 {
        now_ms.wrapping_sub(self.last_activity_time_ms)
    }

    /// Request deep sleep. The measurement task will power down peripherals first.
    pub fn request_sleep(&mut self, reason: SleepReason) {
        if self.sleep_state == SleepState::Awake {
            self.measurement_status = MeasurementTaskStatus::Disabled;
            self.sleep_state = SleepState::Requested(reason);
        }
    }

    /// Begin a peak-RFD measurement.
    ///
    /// RFD rides on the ordinary measurement path rather than a second
    /// acquisition mode: the samples it needs are the ones already being taken,
    /// so starting one also starts measuring.
    pub fn start_rfd(&mut self, mode: RfdMode, now_ms: u32) {
        self.rfd_mode = Some(mode);
        self.rfd_epoch = self.rfd_epoch.wrapping_add(1);
        self.start_measurement(now_ms);
    }

    /// Stop any peak-RFD measurement.
    pub fn stop_rfd(&mut self) {
        self.rfd_mode = None;
    }

    /// Mark that peripherals are powered down and deep sleep can start.
    pub fn mark_sleep_ready(&mut self) {
        if let SleepState::Requested(reason) = self.sleep_state {
            self.sleep_state = SleepState::Ready(reason);
        }
    }
}

/// Why a control-point command was ignored.
///
/// The firmware logged these before the handler moved here, and a rejection that
/// says nothing is indistinguishable from a command that did nothing — which is
/// already one of the open defects in `ISSUES.md`. Naming the reason keeps the
/// log line without giving this crate a logger.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rejection {
    /// `AddCalibrationPoint` arrived without a finite, non-negative `f32` weight.
    CalibrationWeight,
    /// A test-mode command whose payload did not decode.
    #[cfg(feature = "test-mode")]
    TestCommand,
}

/// What a control-point command produced.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Outcome {
    /// Handled; the device state carries whatever happens next.
    Handled,
    /// Handled; send this response to the client.
    Respond(Response<'static>),
    /// The payload was malformed and the command was ignored.
    Rejected(Rejection),
}

/// What a client's `Shutdown` (`0x6E`) does on this build.
///
/// **Build configuration, threaded in rather than stored.** It was briefly a
/// field on [`DeviceState`], which was wrong twice over: it is not state — it
/// never changes after boot — and putting it there meant every consumer of the
/// device state carried a decision none of them make. It is now a parameter, so
/// the one place that acts on it is the one place that names it, and a test can
/// exercise both without mutating a global.
///
/// The firmware picks it once; see `ON_SHUTDOWN` in the binary.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum OnShutdown {
    /// Stop any measurement and stay awake — the default.
    ///
    /// A deliberate deviation from the published protocol.
    /// [app.crimpdeq.com](https://app.crimpdeq.com/) sends `0x6E` as *disconnect
    /// cleanup*, so obeying it literally means closing a browser tab powers the
    /// device down — and System OFF here arms no wake source, so it stays down
    /// until a power cycle. A disconnect is not a user asking to power off.
    /// `ISSUES.md` §1.
    #[default]
    GoIdle,
    /// Request deep sleep, as the published protocol specifies.
    ///
    /// For a build with no physical power switch, where `0x6E` is the user's
    /// only way to power the device down.
    PowerOff,
}

/// Act on a decoded control-point command.
///
/// Returns an immediate response when the command requires one; commands that
/// need the sensor are handed to the measurement task through [`DeviceState`].
///
/// `now_ms` is the current monotonic millisecond count, used to stamp the
/// activity this command counts as.
pub fn process(
    op_code: ControlOpCode,
    data: &[u8],
    now_ms: u32,
    on_shutdown: OnShutdown,
    device_state: &mut DeviceState,
) -> Outcome {
    match op_code {
        ControlOpCode::TareScale => {
            device_state.tare(now_ms);
            Outcome::Handled
        }
        ControlOpCode::StartMeasurement => {
            device_state.start_measurement(now_ms);
            Outcome::Handled
        }
        ControlOpCode::StopMeasurement => {
            device_state.stop_measurement(now_ms);
            Outcome::Handled
        }
        ControlOpCode::GetAppVersion => {
            Outcome::Respond(Response::AppVersion(device_state.app_version))
        }
        ControlOpCode::GetProgressorId => {
            Outcome::Respond(Response::ProgressorId(device_state.device_id))
        }
        ControlOpCode::GetCalibration => {
            device_state.get_calibration(now_ms);
            Outcome::Handled
        }
        ControlOpCode::AddCalibrationPoint => {
            let Some(weight) = crate::progressor::parse_calibration_weight(data) else {
                return Outcome::Rejected(Rejection::CalibrationWeight);
            };
            device_state.calibrate(weight, now_ms);
            Outcome::Handled
        }
        ControlOpCode::DefaultCalibration => {
            device_state.reset_calibration(now_ms);
            Outcome::Handled
        }
        ControlOpCode::SampleBattery => {
            Outcome::Respond(Response::SampleBatteryVoltage(device_state.battery_voltage))
        }
        ControlOpCode::Shutdown => {
            match on_shutdown {
                OnShutdown::PowerOff => device_state.request_sleep(SleepReason::ShutdownCommand),
                // Stop measuring and go idle instead. The activity clock is
                // already reset by the caller — `Shutdown` counts as activity —
                // so the idle timeout starts a fresh window from here and can
                // still reach System OFF on its own.
                OnShutdown::GoIdle => device_state.stop_measurement(now_ms),
            }
            Outcome::Handled
        }
        // Test mode needs the sensor, which the measurement task owns, so the
        // command is queued rather than handled here.
        #[cfg(feature = "test-mode")]
        ControlOpCode::TestMode => match crate::progressor::TestCommand::parse(data) {
            Some(command) => {
                device_state.pending_test_command = Some(command);
                Outcome::Handled
            }
            None => Outcome::Rejected(Rejection::TestCommand),
        },
        ControlOpCode::StartPeakRfdMeasurement => {
            device_state.start_rfd(RfdMode::Single, now_ms);
            Outcome::Handled
        }
        ControlOpCode::StartPeakRfdMeasurementSeries => {
            device_state.start_rfd(RfdMode::Series, now_ms);
            Outcome::Handled
        }
        // Still accepted and ignored. `SaveCalibration` is genuinely redundant
        // here — points are persisted when they are applied — and no error store
        // exists for the other two to read or clear.
        ControlOpCode::SaveCalibration
        | ControlOpCode::ClearErrorInformation
        | ControlOpCode::GetErrorInformation => Outcome::Handled,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A control-point write: the opcode byte followed by its payload.
    fn write(op_code: ControlOpCode, payload: &[u8]) -> Vec<u8> {
        let mut bytes = vec![op_code.as_byte()];
        bytes.extend_from_slice(payload);
        bytes
    }

    fn apply(state: &mut DeviceState, op_code: ControlOpCode, now_ms: u32) -> Outcome {
        apply_with(state, op_code, now_ms, OnShutdown::default())
    }

    fn apply_with(
        state: &mut DeviceState,
        op_code: ControlOpCode,
        now_ms: u32,
        on_shutdown: OnShutdown,
    ) -> Outcome {
        process(op_code, &write(op_code, &[]), now_ms, on_shutdown, state)
    }

    // -- activity and the idle clock ---------------------------------------

    #[test]
    fn a_fresh_device_is_disabled_awake_and_disconnected() {
        let state = DeviceState::new();
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Disabled);
        assert_eq!(state.sleep_state, SleepState::Awake);
        assert!(!state.is_ble_connected());
        assert_eq!(state.rfd_mode, None);
        assert_eq!(state.calibration_point_count, 0);
    }

    #[test]
    fn recording_activity_restarts_the_idle_clock() {
        let mut state = DeviceState::new();
        state.record_activity(1_000);
        assert_eq!(state.get_inactivity_elapsed_ms(1_000), 0);
        assert_eq!(state.get_inactivity_elapsed_ms(4_500), 3_500);
        state.record_activity(4_500);
        assert_eq!(state.get_inactivity_elapsed_ms(4_500), 0);
    }

    #[test]
    fn the_idle_clock_survives_a_millisecond_counter_wrapping() {
        // The defect this guards: a `u32` millisecond counter wraps after ~49
        // days. A plain subtraction would then report ~4.29e9 ms of idleness and
        // sleep the device on the spot, mid-session.
        let mut state = DeviceState::new();
        state.record_activity(u32::MAX - 500);
        assert_eq!(state.get_inactivity_elapsed_ms(u32::MAX), 500);
        // 1000 ms past the wrap point.
        assert_eq!(state.get_inactivity_elapsed_ms(499), 1_000);
    }

    #[test]
    fn every_command_that_counts_as_activity_actually_records_it() {
        // The opcode's own `counts_as_activity` is what the firmware consults;
        // this pins that the handler agrees with it, which is the pairing that
        // decides whether a device sleeps mid-session.
        let commands = [
            ControlOpCode::TareScale,
            ControlOpCode::StartMeasurement,
            ControlOpCode::StopMeasurement,
            ControlOpCode::GetCalibration,
            ControlOpCode::DefaultCalibration,
            ControlOpCode::StartPeakRfdMeasurement,
            ControlOpCode::StartPeakRfdMeasurementSeries,
        ];
        for op_code in commands {
            assert!(op_code.counts_as_activity(), "{op_code:?}");
            let mut state = DeviceState::new();
            state.record_activity(1_000);
            apply(&mut state, op_code, 9_000);
            assert_eq!(
                state.last_activity_time_ms, 9_000,
                "{op_code:?} did not record activity"
            );
        }
    }

    // -- sleep -------------------------------------------------------------

    #[test]
    fn requesting_sleep_disables_measurement_first() {
        let mut state = DeviceState::new();
        state.start_measurement(0);
        state.request_sleep(SleepReason::IdleTimeout);
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Disabled);
        assert_eq!(
            state.sleep_state,
            SleepState::Requested(SleepReason::IdleTimeout)
        );
    }

    #[test]
    fn a_second_sleep_request_does_not_overwrite_the_first_reason() {
        // Otherwise an idle timeout landing between a client's Shutdown and the
        // actual power-down would rewrite why the device slept, which is the
        // only evidence a log has.
        let mut state = DeviceState::new();
        state.request_sleep(SleepReason::ShutdownCommand);
        state.request_sleep(SleepReason::IdleTimeout);
        assert_eq!(
            state.sleep_state,
            SleepState::Requested(SleepReason::ShutdownCommand)
        );
    }

    #[test]
    fn activity_cancels_an_idle_sleep_but_never_a_commanded_one() {
        // A client that asked to shut down means it. An idle timeout is a guess
        // that stops being true the moment something happens.
        let mut state = DeviceState::new();
        state.request_sleep(SleepReason::IdleTimeout);
        state.record_activity(1_000);
        assert_eq!(state.sleep_state, SleepState::Awake);

        let mut state = DeviceState::new();
        state.request_sleep(SleepReason::ShutdownCommand);
        state.record_activity(1_000);
        assert_eq!(
            state.sleep_state,
            SleepState::Requested(SleepReason::ShutdownCommand)
        );
    }

    #[test]
    fn activity_cancels_an_idle_sleep_even_after_peripherals_are_down() {
        let mut state = DeviceState::new();
        state.request_sleep(SleepReason::IdleTimeout);
        state.mark_sleep_ready();
        assert_eq!(
            state.sleep_state,
            SleepState::Ready(SleepReason::IdleTimeout)
        );
        state.record_activity(1_000);
        assert_eq!(state.sleep_state, SleepState::Awake);
    }

    #[test]
    fn sleep_only_becomes_ready_after_it_was_requested() {
        let mut state = DeviceState::new();
        state.mark_sleep_ready();
        assert_eq!(
            state.sleep_state,
            SleepState::Awake,
            "nothing asked to sleep"
        );

        state.request_sleep(SleepReason::IdleTimeout);
        state.mark_sleep_ready();
        state.mark_sleep_ready();
        assert_eq!(
            state.sleep_state,
            SleepState::Ready(SleepReason::IdleTimeout)
        );
    }

    // -- measurement runs --------------------------------------------------

    #[test]
    fn every_start_bumps_the_epoch_so_a_run_restarts_the_resampler() {
        // The epoch is what makes a run's timestamps start at zero; see
        // ISSUES.md section 3 for what it cost when a run joined mid-stream.
        let mut state = DeviceState::new();
        assert_eq!(state.measurement_epoch, 0);
        state.start_measurement(0);
        state.stop_measurement(1);
        state.start_measurement(2);
        assert_eq!(state.measurement_epoch, 2);
    }

    #[test]
    fn a_restart_without_a_stop_still_bumps_the_epoch() {
        // Two StartMeasurement writes in a row is what a reconnecting client
        // sends; the second must still restart the run's clock.
        let mut state = DeviceState::new();
        state.start_measurement(0);
        state.start_measurement(10);
        assert_eq!(state.measurement_epoch, 2);
    }

    #[test]
    fn the_epoch_wraps_instead_of_overflowing() {
        let mut state = DeviceState::new();
        state.measurement_epoch = u32::MAX;
        state.start_measurement(0);
        assert_eq!(state.measurement_epoch, 0);
    }

    #[test]
    fn stopping_a_measurement_also_ends_a_peak_rfd_run() {
        // Otherwise the next unrelated StartMeasurement silently restarts an
        // RFD measurement the client never asked for again.
        let mut state = DeviceState::new();
        state.start_rfd(RfdMode::Series, 0);
        assert_eq!(state.rfd_mode, Some(RfdMode::Series));
        state.stop_measurement(1);
        assert_eq!(state.rfd_mode, None);
    }

    #[test]
    fn starting_rfd_also_starts_measuring() {
        let mut state = DeviceState::new();
        state.start_rfd(RfdMode::Single, 0);
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Enabled);
        assert_eq!(state.measurement_epoch, 1);
        assert_eq!(state.rfd_epoch, 1);
    }

    #[test]
    fn each_rfd_request_bumps_its_own_epoch() {
        // How the measurement task tells a new request from the one it is
        // already running, so it discards the previous peak rather than
        // reporting it twice.
        let mut state = DeviceState::new();
        state.start_rfd(RfdMode::Single, 0);
        state.start_rfd(RfdMode::Single, 10);
        assert_eq!(state.rfd_epoch, 2);
    }

    #[test]
    fn stopping_rfd_leaves_measurement_running() {
        // A single-shot peak reports and disarms itself; the run it rode in on
        // keeps going until the client stops it.
        let mut state = DeviceState::new();
        state.start_rfd(RfdMode::Single, 0);
        state.stop_rfd();
        assert_eq!(state.rfd_mode, None);
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Enabled);
    }

    // -- BLE connection ----------------------------------------------------

    #[test]
    fn connecting_and_disconnecting_both_count_as_activity() {
        // A disconnect restarting the idle clock is deliberate: the device has
        // just become reachable again and should stay up for a client to return.
        let mut state = DeviceState::new();
        state.on_ble_connected(500);
        assert!(state.is_ble_connected());
        assert_eq!(state.last_activity_time_ms, 500);

        state.on_ble_disconnected(900);
        assert!(!state.is_ble_connected());
        assert_eq!(state.last_activity_time_ms, 900);
    }

    // -- process() ---------------------------------------------------------

    #[test]
    fn the_version_and_id_reported_are_the_ones_boot_resolved() {
        // They disagreed once — the advertised name said 7125 while the ID said
        // AAAAAAAAAAAA — which is the kind of inconsistency an app rejects a
        // device over. Both now come from this one struct.
        let mut state = DeviceState::new();
        state.device_id = [1, 2, 3, 4, 5, 6];
        state.app_version = b"2.0.4";

        assert_eq!(
            apply(&mut state, ControlOpCode::GetProgressorId, 0),
            Outcome::Respond(Response::ProgressorId([1, 2, 3, 4, 5, 6]))
        );
        assert_eq!(
            apply(&mut state, ControlOpCode::GetAppVersion, 0),
            Outcome::Respond(Response::AppVersion(b"2.0.4"))
        );
    }

    #[test]
    fn sampling_the_battery_answers_without_counting_as_activity() {
        // An app polling the battery on a timer must not keep an unused device
        // awake indefinitely — which is why the opcode opts out.
        assert!(!ControlOpCode::SampleBattery.counts_as_activity());
        let mut state = DeviceState::new();
        state.battery_voltage = 3_912;
        state.record_activity(1_000);

        let outcome = apply(&mut state, ControlOpCode::SampleBattery, 60_000);
        assert_eq!(
            outcome,
            Outcome::Respond(Response::SampleBatteryVoltage(3_912))
        );
        assert_eq!(state.last_activity_time_ms, 1_000);
    }

    #[test]
    fn a_calibration_point_needs_a_finite_non_negative_weight() {
        let mut state = DeviceState::new();
        let op_code = ControlOpCode::AddCalibrationPoint;

        let good = write(op_code, &12.5f32.to_le_bytes());
        assert_eq!(
            process(op_code, &good, 0, OnShutdown::default(), &mut state),
            Outcome::Handled
        );
        assert_eq!(
            state.measurement_status,
            MeasurementTaskStatus::Calibration(12.5)
        );

        for bad in [f32::NAN, f32::INFINITY, -1.0] {
            let mut state = DeviceState::new();
            let payload = write(op_code, &bad.to_le_bytes());
            assert_eq!(
                process(op_code, &payload, 0, OnShutdown::default(), &mut state),
                Outcome::Rejected(Rejection::CalibrationWeight),
                "{bad} should be refused"
            );
            assert_eq!(state.measurement_status, MeasurementTaskStatus::Disabled);
        }
    }

    #[test]
    fn a_truncated_calibration_write_is_rejected_rather_than_read_past() {
        let mut state = DeviceState::new();
        let op_code = ControlOpCode::AddCalibrationPoint;
        for length in 0..4 {
            let payload = write(op_code, &[0u8; 4][..length]);
            assert_eq!(
                process(op_code, &payload, 0, OnShutdown::default(), &mut state),
                Outcome::Rejected(Rejection::CalibrationWeight),
                "{length}-byte payload"
            );
        }
    }

    #[test]
    fn a_rejected_command_still_leaves_the_state_usable() {
        // The firmware logs a rejection and carries on; nothing here may be
        // left half-applied.
        let mut state = DeviceState::new();
        state.start_measurement(100);
        let before = state.clone();

        let op_code = ControlOpCode::AddCalibrationPoint;
        let payload = write(op_code, &[]);
        assert!(matches!(
            process(op_code, &payload, 500, OnShutdown::default(), &mut state),
            Outcome::Rejected(_)
        ));
        assert_eq!(state, before);
    }

    /// ISSUES.md section 1: app.crimpdeq.com sends `0x6E` as disconnect cleanup,
    /// so obeying it literally means closing a browser tab powers the device
    /// down — and System OFF here arms no wake source, so it stays down.
    ///
    /// The default is therefore to stop measuring and go idle. The idle timeout
    /// can still reach System OFF, so this defers the decision to a device that
    /// has genuinely been left alone rather than one whose client went away.
    #[test]
    fn shutdown_stops_the_run_and_goes_idle_by_default() {
        let mut state = DeviceState::new();
        state.start_measurement(0);
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Enabled);

        assert_eq!(
            apply(&mut state, ControlOpCode::Shutdown, 100),
            Outcome::Handled
        );
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Disabled);
        assert_eq!(
            state.sleep_state,
            SleepState::Awake,
            "a disconnect must not power the device off"
        );
    }

    /// The literal-protocol build, for a device with no physical switch. The
    /// reason has to survive to the log that explains why a device the user did
    /// not switch off is unreachable.
    #[test]
    fn shutdown_requests_sleep_when_the_build_obeys_it() {
        let mut state = DeviceState::new();
        assert_eq!(
            apply_with(&mut state, ControlOpCode::Shutdown, 0, OnShutdown::PowerOff),
            Outcome::Handled
        );
        assert_eq!(
            state.sleep_state,
            SleepState::Requested(SleepReason::ShutdownCommand)
        );
    }

    #[test]
    fn the_accepted_but_unimplemented_commands_change_nothing() {
        for op_code in [
            ControlOpCode::SaveCalibration,
            ControlOpCode::ClearErrorInformation,
            ControlOpCode::GetErrorInformation,
        ] {
            let mut state = DeviceState::new();
            let before = state.clone();
            assert_eq!(
                apply(&mut state, op_code, 0),
                Outcome::Handled,
                "{op_code:?}"
            );
            // They count as activity, and only that.
            assert_eq!(state.last_activity_time_ms, before.last_activity_time_ms);
            assert_eq!(state.measurement_status, before.measurement_status);
            assert_eq!(state.sleep_state, before.sleep_state);
        }
    }

    #[test]
    fn each_command_selects_the_measurement_mode_it_names() {
        let cases = [
            (ControlOpCode::TareScale, MeasurementTaskStatus::Tare),
            (
                ControlOpCode::StartMeasurement,
                MeasurementTaskStatus::Enabled,
            ),
            (
                ControlOpCode::GetCalibration,
                MeasurementTaskStatus::GetCalibration,
            ),
            (
                ControlOpCode::DefaultCalibration,
                MeasurementTaskStatus::DefaultCalibration,
            ),
        ];
        for (op_code, expected) in cases {
            let mut state = DeviceState::new();
            apply(&mut state, op_code, 0);
            assert_eq!(state.measurement_status, expected, "{op_code:?}");
        }
    }

    #[cfg(feature = "test-mode")]
    #[test]
    fn a_test_mode_command_is_queued_for_the_task_that_owns_the_sensor() {
        use crate::progressor::TestCommand;

        let mut state = DeviceState::new();
        let op_code = ControlOpCode::TestMode;
        // `0x7F 0x09` asks the device to report its configuration.
        let payload = write(op_code, &[0x09]);
        assert_eq!(
            process(op_code, &payload, 0, OnShutdown::default(), &mut state),
            Outcome::Handled
        );
        assert_eq!(state.pending_test_command, Some(TestCommand::QueryConfig));
    }

    #[cfg(feature = "test-mode")]
    #[test]
    fn an_undecodable_test_mode_command_is_rejected_and_queues_nothing() {
        let mut state = DeviceState::new();
        let op_code = ControlOpCode::TestMode;
        let payload = write(op_code, &[]);
        assert_eq!(
            process(op_code, &payload, 0, OnShutdown::default(), &mut state),
            Outcome::Rejected(Rejection::TestCommand)
        );
        assert_eq!(state.pending_test_command, None);
    }
}
