//! Progressor device state and the GATT-facing data point.
//!
//! The wire format itself — opcode decoding and response encoding — lives in
//! [`crimpdeq_core::progressor`], where it is host-tested. What stays here is
//! what genuinely needs this environment: [`DataPoint`], which has to be a local
//! type because it implements TrouBLE's [`AsGatt`]/[`FromGatt`]; the device-state
//! machine, which reads the hardware clock; and the `defmt` logging.
//!
//! See the [Tindeq API documentation] for the protocol itself.
//!
//! [Tindeq API documentation]: https://tindeq.com/progressor_api/

pub use crimpdeq_core::progressor::{ControlOpCode, WEIGHT_MEASUREMENT_SIZE};
use crimpdeq_core::progressor::{DEVICE_ID_SIZE, HEADER_SIZE, Response, parse_calibration_weight};
use defmt::{Format, error, info};
use embassy_futures::select::{Either, select};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, channel::Channel};
use embassy_time::Instant;
use trouble_host::types::gatt_traits::{AsGatt, FromGatt, FromGattError};

use crate::rates::DATA_POINT_QUEUE_DEPTH;

/// Depth of the control-response queue, in notifications.
///
/// Control responses are answers to a specific command, so they arrive in ones
/// and twos and are consumed immediately. Four is room for the deepest burst the
/// API produces — a calibration query, which emits the factor followed by every
/// stored point — without reserving memory that measurement traffic could use.
const CONTROL_QUEUE_DEPTH: usize = 4;

/// The two queues feeding the notification task.
///
/// They are **separate channels on purpose**, not one channel with a rule about
/// what may be discarded. Measurement packets are dropped under backpressure and
/// control responses never are; sharing a queue would make that invariant depend
/// on which message happened to be at the head when the ring wrapped, and the
/// eviction would silently swallow a battery reply that an app polled for while
/// measuring. Splitting them makes it structural instead.
pub struct DataPointChannels {
    /// Weight-measurement packets. Lossy: see [`DataPoint::try_send_measurement`].
    ///
    /// A ring buffer of whole `DataPoint`s, so its cost scales with the packet
    /// size — at 22 samples per packet an entry is 178 bytes, and static SRAM on
    /// the C3 is not free. The depth is derived from the report rate to hold a
    /// constant half second of backlog; see [`crate::rates::DATA_POINT_QUEUE_DEPTH`].
    pub measurements: Channel<NoopRawMutex, DataPoint, DATA_POINT_QUEUE_DEPTH>,
    /// Command responses. Lossless: senders wait for room.
    pub control: Channel<NoopRawMutex, DataPoint, CONTROL_QUEUE_DEPTH>,
}

impl DataPointChannels {
    /// Create both queues empty.
    pub const fn new() -> Self {
        Self {
            measurements: Channel::new(),
            control: Channel::new(),
        }
    }

    /// Discard everything queued in both directions.
    ///
    /// Called around connect and disconnect: data staged for one client is
    /// meaningless to the next, and a stale command response would arrive
    /// unsolicited.
    pub fn clear(&self) {
        self.measurements.clear();
        self.control.clear();
    }

    /// Take the next data point to notify, preferring control responses.
    ///
    /// `select` polls its futures in order, so a queued command answer goes out
    /// ahead of backlogged measurements. That matters exactly when it is hardest
    /// to get right: under the backpressure that made the measurement queue deep
    /// in the first place, a battery or calibration reply would otherwise wait
    /// behind up to half a second of force samples.
    pub async fn receive(&self) -> DataPoint {
        match select(self.control.receive(), self.measurements.receive()).await {
            Either::First(data_point) | Either::Second(data_point) => data_point,
        }
    }
}

impl Default for DataPointChannels {
    fn default() -> Self {
        Self::new()
    }
}

/// Number of samples packed into each BLE measurement packet.
pub use crate::rates::SAMPLES_PER_PACKET;

/// Payload bytes needed for a full batch of weight measurements.
const WEIGHT_PAYLOAD_SIZE: usize = SAMPLES_PER_PACKET * WEIGHT_MEASUREMENT_SIZE;

/// Maximum size of the payload sent in a Data Point notification.
///
/// Normally this is just one full measurement batch. Test-mode builds also have
/// to fit the configuration report, which at low report rates is larger than a
/// batch — so the buffer takes whichever is bigger. Production builds are
/// unaffected.
#[cfg(feature = "test-mode")]
pub const DATA_POINT_MAX_PAYLOAD_SIZE: usize = {
    let report = crimpdeq_core::progressor::TestModeReport::SIZE;
    if WEIGHT_PAYLOAD_SIZE > report {
        WEIGHT_PAYLOAD_SIZE
    } else {
        report
    }
};
#[cfg(not(feature = "test-mode"))]
pub const DATA_POINT_MAX_PAYLOAD_SIZE: usize = WEIGHT_PAYLOAD_SIZE;

/// Maximum size of the payload written to the Control Point characteristic.
pub const CONTROL_POINT_MAX_PAYLOAD_SIZE: usize = 10;
/// Batch of weight measurements sent in a single BLE packet.
pub type WeightMeasurementBatch = arrayvec::ArrayVec<(f32, u32), SAMPLES_PER_PACKET>;

/// Maximum number of calibration points to store
pub const MAX_CALIBRATION_POINTS: usize = 20;

/// Calibration point storing raw value and known weight
pub type CalibrationPoint = (f32, f32);

/// Status of the weight measurement task
#[derive(Copy, Debug, Clone, PartialEq)]
pub enum MeasurementTaskStatus {
    /// Measurements are enabled
    Enabled,
    /// Measurements are disabled
    Disabled,
    /// Device is in calibration mode with target weight
    Calibration(f32),
    /// Taring the scale (used in ClimbHarder App)
    Tare,
    /// Restores default calibration values
    DefaultCalibration,
    /// Get the calibration values
    GetCalibration,
}

/// Reason why the device is transitioning to sleep.
#[derive(Copy, Clone, Debug, PartialEq, Format)]
pub enum SleepReason {
    /// No user or BLE activity has been observed for too long.
    IdleTimeout,
    /// The mobile app explicitly requested device shutdown.
    ShutdownCommand,
}

/// Sleep transition state.
#[derive(Copy, Clone, Debug, PartialEq, Format)]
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
#[derive(Copy, Clone, Debug, PartialEq, Eq, Format)]
pub enum RfdMode {
    /// One peak, answered by response `0x02`.
    Single,
    /// Repeated peaks, each answered by response `0x03`.
    Series,
}

/// Device state management
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceState {
    /// Measurement status
    pub measurement_status: MeasurementTaskStatus,
    /// Monotonic counter bumped each time a measurement starts.
    ///
    /// The measurement task watches this so it knows to reset the resampler,
    /// which is what makes reported timestamps start from zero on every run.
    pub measurement_epoch: u32,
    /// Calibration points (raw value, weight)
    pub calibration_points: [CalibrationPoint; MAX_CALIBRATION_POINTS],
    /// Number of calibration points currently stored
    pub calibration_point_count: usize,
    /// Battery voltage in millivolts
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
    /// A test-mode command waiting for the measurement task to apply it.
    #[cfg(feature = "test-mode")]
    pub pending_test_command: Option<crimpdeq_core::progressor::TestCommand>,
}

impl Default for DeviceState {
    fn default() -> Self {
        Self {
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
            device_id: crimpdeq_core::progressor::PLACEHOLDER_DEVICE_ID,
            #[cfg(feature = "test-mode")]
            pending_test_command: None,
        }
    }
}

impl DeviceState {
    fn now_ms() -> u32 {
        Instant::now().as_millis() as u32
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
    pub fn record_activity(&mut self) {
        self.cancel_idle_sleep_request();
        self.last_activity_time_ms = Self::now_ms();
    }

    /// Start a measurement.
    ///
    /// Bumping the epoch tells the measurement task to reset the resampler, so
    /// the first reported sample of every run is stamped from zero.
    pub fn start_measurement(&mut self) {
        self.record_activity();
        self.measurement_epoch = self.measurement_epoch.wrapping_add(1);
        self.measurement_status = MeasurementTaskStatus::Enabled;
    }

    /// Stop the current measurement
    pub fn stop_measurement(&mut self) {
        self.record_activity();
        self.measurement_status = MeasurementTaskStatus::Disabled;
        // A peak-RFD run rides on the measurement path, so stopping measurement
        // ends it too; leaving it armed would restart it on the next unrelated
        // StartMeasurement.
        self.rfd_mode = None;
    }

    /// Start taring process
    pub fn tare(&mut self) {
        self.record_activity();
        self.measurement_status = MeasurementTaskStatus::Tare;
    }

    /// Set calibration mode with the given weight
    pub fn calibrate(&mut self, weight: f32) {
        self.record_activity();
        self.measurement_status = MeasurementTaskStatus::Calibration(weight);
    }

    /// Request the stored calibration values.
    pub fn get_calibration(&mut self) {
        self.record_activity();
        self.measurement_status = MeasurementTaskStatus::GetCalibration;
    }

    /// Reset to default calibration
    pub fn reset_calibration(&mut self) {
        self.record_activity();
        self.measurement_status = MeasurementTaskStatus::DefaultCalibration;
    }

    /// Mark BLE as connected.
    pub fn on_ble_connected(&mut self) {
        self.ble_connected = true;
        self.record_activity();
    }

    /// Mark BLE as disconnected.
    pub fn on_ble_disconnected(&mut self) {
        self.ble_connected = false;
        self.record_activity();
    }

    /// Returns true when BLE is currently connected.
    pub fn is_ble_connected(&self) -> bool {
        self.ble_connected
    }

    /// Get elapsed inactivity time in milliseconds.
    pub fn get_inactivity_elapsed_ms(&self) -> u32 {
        Self::now_ms().wrapping_sub(self.last_activity_time_ms)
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
    pub fn start_rfd(&mut self, mode: RfdMode) {
        self.rfd_mode = Some(mode);
        self.rfd_epoch = self.rfd_epoch.wrapping_add(1);
        self.start_measurement();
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

/// Act on a decoded control-point command.
///
/// Returns an immediate response when the command requires one; commands that
/// need the sensor are handed to the measurement task through [`DeviceState`].
pub fn process(
    op_code: ControlOpCode,
    data: &[u8],
    device_state: &mut DeviceState,
) -> Option<DataPoint> {
    match op_code {
        ControlOpCode::TareScale => {
            device_state.tare();
            None
        }
        ControlOpCode::StartMeasurement => {
            device_state.start_measurement();
            None
        }
        ControlOpCode::StopMeasurement => {
            device_state.stop_measurement();
            None
        }
        ControlOpCode::GetAppVersion => {
            let response = Response::AppVersion(env!("DEVICE_VERSION_NUMBER").as_bytes());
            info!("AppVersion requested");
            Some(DataPoint::from_response(response))
        }
        ControlOpCode::GetProgressorId => {
            info!("ProgressorId requested");
            Some(DataPoint::from_response(Response::ProgressorId(
                device_state.device_id,
            )))
        }
        ControlOpCode::GetCalibration => {
            info!("GetCalibration requested");
            device_state.get_calibration();
            None
        }
        ControlOpCode::AddCalibrationPoint => {
            let Some(weight) = parse_calibration_weight(data) else {
                error!("AddCalibrationPoint: invalid payload");
                return None;
            };
            device_state.calibrate(weight);
            info!("AddCalibrationPoint at {} kg", weight);
            None
        }
        ControlOpCode::DefaultCalibration => {
            device_state.reset_calibration();
            None
        }
        ControlOpCode::SampleBattery => {
            let voltage = device_state.battery_voltage;
            info!("SampleBattery: {} mV", voltage);
            Some(DataPoint::from_response(Response::SampleBatteryVoltage(
                voltage,
            )))
        }
        ControlOpCode::Shutdown => {
            info!("Shutdown command received");
            device_state.request_sleep(SleepReason::ShutdownCommand);
            None
        }
        // Test mode needs the sensor, which the measurement task owns, so the
        // command is queued rather than handled here.
        #[cfg(feature = "test-mode")]
        ControlOpCode::TestMode => {
            match crimpdeq_core::progressor::TestCommand::parse(data) {
                Some(command) => {
                    info!("Test-mode command queued");
                    device_state.pending_test_command = Some(command);
                }
                None => error!("Test-mode command: invalid payload"),
            }
            None
        }
        // Currently unimplemented operations
        ControlOpCode::StartPeakRfdMeasurement => {
            info!("StartPeakRfdMeasurement requested");
            device_state.start_rfd(RfdMode::Single);
            None
        }
        ControlOpCode::StartPeakRfdMeasurementSeries => {
            info!("StartPeakRfdMeasurementSeries requested");
            device_state.start_rfd(RfdMode::Series);
            None
        }
        // Still accepted and ignored. `SaveCalibration` is genuinely redundant
        // here — points are persisted when they are applied — and no error store
        // exists for the other two to read or clear.
        ControlOpCode::SaveCalibration
        | ControlOpCode::ClearErrorInformation
        | ControlOpCode::GetErrorInformation => None,
    }
}

/// Data point characteristic is where we receive data from the Progressor
#[derive(Debug, Clone)]
#[repr(C, packed)]
pub struct DataPoint {
    /// Response code
    pub(crate) response_code: u8,
    /// Length of the data
    pub(crate) length: u8,
    /// Data
    pub(crate) value: [u8; DATA_POINT_MAX_PAYLOAD_SIZE],
}

impl AsGatt for DataPoint {
    const MIN_SIZE: usize = HEADER_SIZE;
    const MAX_SIZE: usize = DATA_POINT_MAX_PAYLOAD_SIZE + HEADER_SIZE;

    fn as_gatt(&self) -> &[u8] {
        let len = (self.length as usize).min(DATA_POINT_MAX_PAYLOAD_SIZE);
        // `#[repr(C, packed)]` puts the two header bytes ahead of the payload
        // in exactly the order the Progressor wire format wants, so the packet
        // is the struct — no serialization step, and no buffer to size wrong.
        unsafe {
            core::slice::from_raw_parts(self as *const DataPoint as *const u8, HEADER_SIZE + len)
        }
    }
}

impl FromGatt for DataPoint {
    /// Returns an error rather than asserting.
    ///
    /// The `nrf-softdevice` trait this replaces had an infallible signature, so
    /// a malformed write from a client could only be handled by panicking —
    /// which on this board means a reset. TrouBLE lets the length checks fail
    /// the write instead, which is what a peripheral should do with a client's
    /// bad packet.
    fn from_gatt(data: &[u8]) -> Result<Self, FromGattError> {
        if data.len() < HEADER_SIZE || data.len() > <Self as AsGatt>::MAX_SIZE {
            return Err(FromGattError::InvalidLength);
        }
        let length = data[1] as usize;
        if length > DATA_POINT_MAX_PAYLOAD_SIZE || data.len() != HEADER_SIZE + length {
            return Err(FromGattError::InvalidLength);
        }
        Ok(DataPoint::new(data[0], data[1], &data[HEADER_SIZE..]))
    }
}

impl Default for DataPoint {
    fn default() -> Self {
        Self {
            response_code: 0,
            length: 0,
            value: [0; DATA_POINT_MAX_PAYLOAD_SIZE],
        }
    }
}

impl DataPoint {
    /// Create a new data point with specified response code, length and data
    pub fn new(response_code: u8, length: u8, data: &[u8]) -> Self {
        let mut value = [0; DATA_POINT_MAX_PAYLOAD_SIZE];
        let max_len = length.min(DATA_POINT_MAX_PAYLOAD_SIZE as u8) as usize;
        let copy_len = max_len.min(data.len());
        if copy_len > 0 {
            value[..copy_len].copy_from_slice(&data[..copy_len]);
        }

        Self {
            response_code,
            length: copy_len as u8,
            value,
        }
    }

    /// Encode a core [`Response`] into a notification-ready data point.
    ///
    /// This is the only place responses are serialised; the byte layout itself
    /// lives in `crimpdeq-core` and is host-tested there.
    pub fn from_response(response: Response<'_>) -> Self {
        let mut value = [0u8; DATA_POINT_MAX_PAYLOAD_SIZE];
        let length = response.encode_payload(&mut value) as u8;
        Self {
            response_code: response.code(),
            length,
            value,
        }
    }

    /// Queue a data point, waiting for room if the queue is full.
    ///
    /// Use this for **control responses** — battery voltage, calibration factor
    /// and points, the test-mode report. They are answers to a specific request,
    /// there are few of them, and a dropped one looks to the client like a
    /// command that silently did nothing. Waiting is correct: the sender is not
    /// on the acquisition path.
    ///
    /// This queue is never drained to make room for measurements, so waiting here
    /// cannot be starved by acquisition backpressure.
    pub async fn send(self, channels: &'static DataPointChannels) {
        channels.control.send(self).await;
    }

    /// Queue a measurement packet without ever blocking, dropping the oldest
    /// queued packet if the queue is full.
    ///
    /// Measurement data must **never** block the acquisition loop. That loop is
    /// paced by the ADC's data-ready signal, so any time spent waiting here is
    /// time not spent reading conversions — and because reported timestamps are
    /// derived from the resampler's output counter rather than from the clock, a
    /// stall would emit *contiguous* timestamps across a *discontinuous* signal.
    /// The waveform would come back time-compressed with nothing to show for it.
    ///
    /// Dropping is the honest failure mode instead: the client sees a jump in
    /// the microsecond timestamps exactly where data went missing, which is
    /// detectable, whereas silent time compression is not. Dropping the oldest
    /// rather than the newest keeps a live force display current.
    ///
    /// Only the measurement queue is touched, so the packet evicted here is
    /// always another measurement — never a pending command response.
    ///
    /// Returns `true` if a packet had to be discarded.
    pub fn try_send_measurement(self, channels: &'static DataPointChannels) -> bool {
        let queue = &channels.measurements;
        // `TrySendError::Full` hands the packet back, so the common path costs
        // no copy beyond the move into the queue.
        let Err(embassy_sync::channel::TrySendError::Full(packet)) = queue.try_send(self) else {
            return false;
        };
        // Full: make room by discarding the stalest packet, then retry. This
        // function has no `await` point, so on a cooperative executor no other
        // task can run between the receive and the send and steal the slot.
        let _ = queue.try_receive();
        let _ = queue.try_send(packet);
        true
    }

    /// Create a weight measurement data point
    pub fn weight_measurement(measurements: &WeightMeasurementBatch) -> Self {
        Self::from_response(Response::WeightMeasurement(measurements.as_slice()))
    }
}

impl Format for DataPoint {
    fn format(&self, fmt: defmt::Formatter) {
        let len = (self.length as usize).min(DATA_POINT_MAX_PAYLOAD_SIZE);
        defmt::write!(
            fmt,
            "Code: {}, Length: {}, Data: {:x}",
            self.response_code,
            self.length,
            &self.value[0..len]
        );
    }
}
