//! Progressor device state and the GATT-facing data point.
//!
//! The wire format — opcode decoding and response encoding — and the
//! device-state machine both live in [`crimpdeq_core::progressor`], where they
//! are host-tested. What stays here is what genuinely needs this environment:
//! [`DataPoint`], which has to be a local type because it implements TrouBLE's
//! [`AsGatt`]/[`FromGatt`]; the two BLE notification queues; the hardware clock;
//! and the `defmt` logging.
//!
//! See the [Tindeq API documentation] for the protocol itself.
//!
//! [Tindeq API documentation]: https://tindeq.com/progressor_api/

pub use crimpdeq_core::progressor::{
    ControlOpCode,
    WEIGHT_MEASUREMENT_SIZE,
    state::{
        CalibrationPoint,
        DeviceState,
        MAX_CALIBRATION_POINTS,
        MeasurementTaskStatus,
        RfdMode,
        SleepReason,
        SleepState,
    },
};
use crimpdeq_core::progressor::{
    HEADER_SIZE,
    Response,
    state::{Outcome, Rejection},
};
use defmt::{Format, error};
use embassy_futures::select::{Either, select};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, channel::Channel};
use embassy_time::Instant;
use trouble_host::types::gatt_traits::{AsGatt, FromGatt, FromGattError};

use crate::rates::DATA_POINT_QUEUE_DEPTH;

/// Milliseconds since boot, as [`DeviceState`] counts them.
///
/// The device state used to read this itself, and that one call was the only
/// thing keeping the whole state machine out of the host test suite. It is a
/// parameter there now, and this is the firmware's answer to it.
///
/// Truncating to `u32` gives ~49 days before the counter wraps; every elapsed
/// time is computed with `wrapping_sub`, so the wrap is a non-event.
pub fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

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

/// Act on a decoded control-point command, and log what core cannot.
///
/// The decision-making itself is [`crimpdeq_core::progressor::state::process`],
/// which is pure and host-tested. This wrapper turns a response into a
/// notification-ready [`DataPoint`] and reports a malformed payload — the one
/// thing worth saying out loud, because a command that is silently ignored
/// looks to the client exactly like one that did nothing.
///
/// `now_ms` comes from the caller rather than from [`now_ms`] here, so a write
/// that both counts as activity and is dispatched stamps one instant instead of
/// two readings a few microseconds apart.
pub fn process(
    op_code: ControlOpCode,
    data: &[u8],
    now_ms: u32,
    device_state: &mut DeviceState,
) -> Option<DataPoint> {
    match crimpdeq_core::progressor::state::process(op_code, data, now_ms, device_state) {
        Outcome::Handled => None,
        Outcome::Respond(response) => Some(DataPoint::from_response(response)),
        Outcome::Rejected(Rejection::CalibrationWeight) => {
            error!("AddCalibrationPoint: invalid payload");
            None
        }
        #[cfg(feature = "test-mode")]
        Outcome::Rejected(Rejection::TestCommand) => {
            error!("Test-mode command: invalid payload");
            None
        }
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
    pub async fn send(self, channels: &DataPointChannels) {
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
    pub fn try_send_measurement(self, channels: &DataPointChannels) -> bool {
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
