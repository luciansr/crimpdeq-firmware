//! Tindeq Progressor protocol.
//!
//! Mirrors the firmware's `progressor` module: control opcodes and their
//! dispatch, and the byte serialization of the responses the device notifies.
//! All logic here is pure and host-testable; the firmware wraps these types in
//! its `trouble-host` GATT glue and fills in device-specific data (app version,
//! device id) that this crate does not own.
//!
//! See the [Tindeq API documentation](https://tindeq.com/progressor_api/).
use arrayvec::ArrayVec;

use crate::state::{DeviceState, SleepReason};

/// Number of samples packed into each BLE measurement packet.
pub const SAMPLES_PER_PACKET: usize = 5;
/// Size in bytes of one packed weight measurement (f32 weight + u32 timestamp).
pub const WEIGHT_MEASUREMENT_SIZE: usize = 8;
/// Maximum size of the payload written to the Control Point characteristic.
pub const CONTROL_POINT_MAX_PAYLOAD_SIZE: usize = 10;
/// Maximum size of the payload sent in a Data Point notification.
pub const DATA_POINT_MAX_PAYLOAD_SIZE: usize = SAMPLES_PER_PACKET * WEIGHT_MEASUREMENT_SIZE;
/// Number of bytes in the device ID.
pub const DEVICE_ID_SIZE: usize = 6;
/// Total size of an encoded Data Point (response code + length + payload).
pub const DATA_POINT_FRAME_SIZE: usize = DATA_POINT_MAX_PAYLOAD_SIZE + 2;

/// Batch of weight measurements `(weight_kg, timestamp_us)` sent in one packet.
pub type WeightMeasurementBatch = ArrayVec<(f32, u32), SAMPLES_PER_PACKET>;

/// Immediate response a control command asks the firmware to send.
///
/// The variants that need device-specific bytes (app version, device id) are
/// returned as markers; the firmware fills them from its build-time config.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PendingResponse {
    /// Reply with the application version.
    AppVersion,
    /// Reply with the Progressor ID.
    ProgressorId,
    /// Reply with the sampled battery voltage (millivolts).
    BatteryVoltage(u32),
}

/// Commands the Tindeq app can send to the device.
// Source: Tindeq API docs and the Tindeq-Progressor-API reference client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlOpCode {
    /// Zero the weight when no load is applied.
    TareScale = 0x64,
    /// Start continuous measurement (80 Hz).
    StartMeasurement = 0x65,
    /// Stop weight measurement.
    StopMeasurement = 0x66,
    /// Start peak RFD measurement (unimplemented).
    StartPeakRFDMeasurement = 0x67,
    /// Start peak RFD measurement series (unimplemented).
    StartPeakRFDMeasurementSeries = 0x68,
    /// Add a calibration point.
    AddCalibrationPoint = 0x69,
    /// Save calibration (unimplemented).
    SaveCalibration = 0x6A,
    /// Get the error information (unimplemented).
    GetErrorInformation = 0x6C,
    /// Clear the error information (unimplemented).
    ClearErrorInformation = 0x6D,
    /// Turn the Progressor off (enter sleep).
    Shutdown = 0x6E,
    /// Measure the battery voltage in millivolts.
    SampleBattery = 0x6F,
    /// Get the Progressor ID.
    GetProgressorId = 0x70,
    /// Get the application version.
    GetAppVersion = 0x6B,
    /// Get the calibration values (custom, not part of the Tindeq API).
    GetCalibration = 0x72,
    /// Restore default calibration (custom, not part of the Tindeq API).
    DefaultCalibration = 0x74,
}

impl ControlOpCode {
    /// Whether this command should reset the idle timer.
    pub fn counts_as_activity(self) -> bool {
        !matches!(self, ControlOpCode::SampleBattery)
    }

    /// Apply the command to the device state, returning any immediate response.
    ///
    /// `now_us`/`now_ms` are the current time (injected so the transition is
    /// testable). Unknown/unimplemented commands are a no-op.
    pub fn process(
        self,
        data: &[u8],
        state: &mut DeviceState,
        now_us: u32,
        now_ms: u32,
    ) -> Option<PendingResponse> {
        match self {
            ControlOpCode::TareScale => {
                state.tare(now_ms);
                None
            }
            ControlOpCode::StartMeasurement => {
                state.start_measurement(now_us, now_ms);
                None
            }
            ControlOpCode::StopMeasurement => {
                state.stop_measurement(now_ms);
                None
            }
            ControlOpCode::GetAppVersion => Some(PendingResponse::AppVersion),
            ControlOpCode::GetProgressorId => Some(PendingResponse::ProgressorId),
            ControlOpCode::GetCalibration => {
                state.get_calibration(now_ms);
                None
            }
            ControlOpCode::AddCalibrationPoint => {
                if data.len() < 5 {
                    return None;
                }
                let weight = match data[1..5].try_into() {
                    Ok(bytes) => f32::from_le_bytes(bytes),
                    Err(_) => return None,
                };
                if !weight.is_finite() || weight < 0.0 {
                    return None;
                }
                state.calibrate(weight, now_ms);
                None
            }
            ControlOpCode::DefaultCalibration => {
                state.reset_calibration(now_ms);
                None
            }
            ControlOpCode::SampleBattery => {
                Some(PendingResponse::BatteryVoltage(state.battery_voltage))
            }
            ControlOpCode::Shutdown => {
                state.request_sleep(SleepReason::ShutdownCommand);
                None
            }
            ControlOpCode::StartPeakRFDMeasurement
            | ControlOpCode::StartPeakRFDMeasurementSeries
            | ControlOpCode::SaveCalibration
            | ControlOpCode::ClearErrorInformation
            | ControlOpCode::GetErrorInformation => None,
        }
    }
}

impl TryFrom<u8> for ControlOpCode {
    type Error = ();

    fn try_from(op_code: u8) -> Result<Self, Self::Error> {
        match op_code {
            0x64 => Ok(ControlOpCode::TareScale),
            0x65 => Ok(ControlOpCode::StartMeasurement),
            0x66 => Ok(ControlOpCode::StopMeasurement),
            0x69 => Ok(ControlOpCode::AddCalibrationPoint),
            0x6E => Ok(ControlOpCode::Shutdown),
            0x6F => Ok(ControlOpCode::SampleBattery),
            0x70 => Ok(ControlOpCode::GetProgressorId),
            0x6B => Ok(ControlOpCode::GetAppVersion),
            0x72 => Ok(ControlOpCode::GetCalibration),
            0x74 => Ok(ControlOpCode::DefaultCalibration),
            0x6C => Ok(ControlOpCode::GetErrorInformation),
            0x6D => Ok(ControlOpCode::ClearErrorInformation),
            0x67 => Ok(ControlOpCode::StartPeakRFDMeasurement),
            0x68 => Ok(ControlOpCode::StartPeakRFDMeasurementSeries),
            0x6A => Ok(ControlOpCode::SaveCalibration),
            _ => Err(()),
        }
    }
}

/// Responses the device can notify to the Tindeq app.
// Source: Tindeq API docs and the Tindeq-Progressor-API reference client.
#[derive(Clone, Debug)]
pub enum ResponseCode<'a> {
    /// Response to a battery-voltage sample (millivolts).
    SampleBatteryVoltage(u32),
    /// A batch of weight measurements, each with a microsecond timestamp.
    WeightMeasurement(WeightMeasurementBatch),
    /// Calibration factor response.
    CalibrationFactor(f32),
    /// Calibration point response `(raw_value, weight_kg)`.
    CalibrationPoint(f32, f32),
    /// Low-power warning (device turns off after sending it).
    LowPowerWarning,
    /// Response to an app-version request.
    AppVersion(&'a [u8]),
    /// Response to a Progressor-ID request.
    ProgressorId([u8; DEVICE_ID_SIZE]),
    /// RFD peak response (unimplemented).
    RfdPeak,
    /// RFD peak series response (unimplemented).
    RfdPeakSeries,
}

impl ResponseCode<'_> {
    /// The operation code for this response.
    pub fn op_code(&self) -> u8 {
        match self {
            ResponseCode::SampleBatteryVoltage(..)
            | ResponseCode::AppVersion(..)
            | ResponseCode::ProgressorId(..) => 0x00,
            ResponseCode::WeightMeasurement(..) => 0x01,
            ResponseCode::RfdPeak => 0x02,
            ResponseCode::RfdPeakSeries => 0x03,
            ResponseCode::LowPowerWarning => 0x04,
            ResponseCode::CalibrationFactor(..) => 0x05,
            ResponseCode::CalibrationPoint(..) => 0x06,
        }
    }

    /// The length in bytes of the payload for this response.
    pub fn length(&self) -> u8 {
        match self {
            ResponseCode::SampleBatteryVoltage(..) => 4,
            ResponseCode::WeightMeasurement(measurements) => {
                (measurements.len() * WEIGHT_MEASUREMENT_SIZE) as u8
            }
            ResponseCode::CalibrationFactor(..) => 4,
            ResponseCode::CalibrationPoint(..) => 8,
            ResponseCode::LowPowerWarning => 0,
            ResponseCode::AppVersion(version) => {
                version.len().min(DATA_POINT_MAX_PAYLOAD_SIZE) as u8
            }
            ResponseCode::ProgressorId(..) => DEVICE_ID_SIZE as u8,
            ResponseCode::RfdPeak => 0,
            ResponseCode::RfdPeakSeries => 0,
        }
    }

    /// The payload bytes for this response (unused trailing bytes are zero).
    pub fn value(&self) -> [u8; DATA_POINT_MAX_PAYLOAD_SIZE] {
        let mut value = [0; DATA_POINT_MAX_PAYLOAD_SIZE];
        match self {
            ResponseCode::SampleBatteryVoltage(voltage) => {
                value[0..4].copy_from_slice(&voltage.to_le_bytes());
            }
            ResponseCode::WeightMeasurement(measurements) => {
                for (i, (weight, timestamp)) in measurements.iter().enumerate() {
                    let offset = i * WEIGHT_MEASUREMENT_SIZE;
                    value[offset..offset + 4].copy_from_slice(&weight.to_le_bytes());
                    value[offset + 4..offset + WEIGHT_MEASUREMENT_SIZE]
                        .copy_from_slice(&timestamp.to_le_bytes());
                }
            }
            ResponseCode::CalibrationFactor(factor) => {
                value[0..4].copy_from_slice(&factor.to_le_bytes());
            }
            ResponseCode::CalibrationPoint(raw_value, weight) => {
                value[0..4].copy_from_slice(&raw_value.to_le_bytes());
                value[4..8].copy_from_slice(&weight.to_le_bytes());
            }
            ResponseCode::LowPowerWarning => {}
            ResponseCode::ProgressorId(id) => {
                // The ID is sent reversed (little-endian on the wire).
                let mut reversed = *id;
                reversed.reverse();
                value[..DEVICE_ID_SIZE].copy_from_slice(&reversed);
            }
            ResponseCode::AppVersion(version) => {
                let len = version.len().min(DATA_POINT_MAX_PAYLOAD_SIZE);
                value[0..len].copy_from_slice(&version[0..len]);
            }
            ResponseCode::RfdPeak => {}
            ResponseCode::RfdPeakSeries => {}
        }
        value
    }
}

/// Encode a response into the full Data Point notification bytes:
/// `[op_code, length, payload[..length]]`.
pub fn encode_data_point(response: &ResponseCode) -> ArrayVec<u8, DATA_POINT_FRAME_SIZE> {
    let length = (response.length() as usize).min(DATA_POINT_MAX_PAYLOAD_SIZE);
    let value = response.value();
    let mut out = ArrayVec::new();
    out.push(response.op_code());
    out.push(length as u8);
    // Safe: length <= DATA_POINT_MAX_PAYLOAD_SIZE and out capacity is +2.
    out.try_extend_from_slice(&value[..length])
        .expect("payload fits in a data-point frame");
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::MeasurementTaskStatus;

    #[test]
    fn opcode_round_trips_for_all_known_values() {
        let known = [
            0x64u8, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x6B, 0x6C, 0x6D, 0x6E, 0x6F, 0x70, 0x72,
            0x74,
        ];
        for byte in known {
            let op = ControlOpCode::try_from(byte).expect("known opcode");
            assert_eq!(op as u8, byte);
        }
        assert!(ControlOpCode::try_from(0x00).is_err());
        assert!(ControlOpCode::try_from(0xFF).is_err());
        assert!(ControlOpCode::try_from(0x71).is_err());
    }

    #[test]
    fn only_sample_battery_is_not_activity() {
        assert!(!ControlOpCode::SampleBattery.counts_as_activity());
        assert!(ControlOpCode::StartMeasurement.counts_as_activity());
        assert!(ControlOpCode::TareScale.counts_as_activity());
    }

    #[test]
    fn battery_voltage_response_encodes_le() {
        let resp = ResponseCode::SampleBatteryVoltage(4200);
        assert_eq!(resp.op_code(), 0x00);
        assert_eq!(resp.length(), 4);
        let frame = encode_data_point(&resp);
        assert_eq!(&frame[..], &[0x00, 0x04, 0x68, 0x10, 0x00, 0x00]);
    }

    #[test]
    fn calibration_point_response_encodes_both_floats() {
        let resp = ResponseCode::CalibrationPoint(1000.0, 5.0);
        assert_eq!(resp.op_code(), 0x06);
        assert_eq!(resp.length(), 8);
        let value = resp.value();
        assert_eq!(&value[0..4], &1000.0f32.to_le_bytes());
        assert_eq!(&value[4..8], &5.0f32.to_le_bytes());
    }

    #[test]
    fn progressor_id_is_reversed() {
        let resp = ResponseCode::ProgressorId([1, 2, 3, 4, 5, 6]);
        let frame = encode_data_point(&resp);
        assert_eq!(&frame[..], &[0x00, 0x06, 6, 5, 4, 3, 2, 1]);
    }

    #[test]
    fn weight_measurement_packs_each_sample() {
        let mut batch = WeightMeasurementBatch::new();
        batch.push((10.0, 100));
        batch.push((20.0, 200));
        let resp = ResponseCode::WeightMeasurement(batch);
        assert_eq!(resp.op_code(), 0x01);
        assert_eq!(resp.length(), 16);
        let value = resp.value();
        assert_eq!(&value[0..4], &10.0f32.to_le_bytes());
        assert_eq!(&value[4..8], &100u32.to_le_bytes());
        assert_eq!(&value[8..12], &20.0f32.to_le_bytes());
        assert_eq!(&value[12..16], &200u32.to_le_bytes());
    }

    #[test]
    fn app_version_is_clamped_to_payload_size() {
        let long = [b'x'; DATA_POINT_MAX_PAYLOAD_SIZE + 10];
        let resp = ResponseCode::AppVersion(&long);
        assert_eq!(resp.length() as usize, DATA_POINT_MAX_PAYLOAD_SIZE);
        let frame = encode_data_point(&resp);
        assert_eq!(frame.len(), DATA_POINT_FRAME_SIZE);
    }

    #[test]
    fn process_start_and_stop() {
        let mut state = DeviceState::default();
        assert_eq!(
            ControlOpCode::StartMeasurement.process(&[0x65], &mut state, 500, 5),
            None
        );
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Enabled);
        assert_eq!(state.start_time, 500);
        assert_eq!(
            ControlOpCode::StopMeasurement.process(&[0x66], &mut state, 600, 6),
            None
        );
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Disabled);
    }

    #[test]
    fn process_sample_battery_returns_voltage() {
        let mut state = DeviceState {
            battery_voltage: 3999,
            ..DeviceState::default()
        };
        assert_eq!(
            ControlOpCode::SampleBattery.process(&[0x6F], &mut state, 0, 0),
            Some(PendingResponse::BatteryVoltage(3999))
        );
    }

    #[test]
    fn process_add_calibration_point_parses_weight() {
        let mut state = DeviceState::default();
        let mut cmd = [0u8; 5];
        cmd[0] = 0x69;
        cmd[1..5].copy_from_slice(&12.5f32.to_le_bytes());
        assert_eq!(
            ControlOpCode::AddCalibrationPoint.process(&cmd, &mut state, 0, 1),
            None
        );
        assert_eq!(
            state.measurement_status,
            MeasurementTaskStatus::Calibration(12.5)
        );
    }

    #[test]
    fn process_add_calibration_point_rejects_bad_input() {
        let mut state = DeviceState::default();
        // Too short.
        assert_eq!(
            ControlOpCode::AddCalibrationPoint.process(&[0x69, 0x00], &mut state, 0, 1),
            None
        );
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Disabled);
        // Negative weight.
        let mut cmd = [0u8; 5];
        cmd[0] = 0x69;
        cmd[1..5].copy_from_slice(&(-1.0f32).to_le_bytes());
        ControlOpCode::AddCalibrationPoint.process(&cmd, &mut state, 0, 1);
        assert_eq!(state.measurement_status, MeasurementTaskStatus::Disabled);
    }

    #[test]
    fn process_version_and_id_are_pending() {
        let mut state = DeviceState::default();
        assert_eq!(
            ControlOpCode::GetAppVersion.process(&[0x6B], &mut state, 0, 0),
            Some(PendingResponse::AppVersion)
        );
        assert_eq!(
            ControlOpCode::GetProgressorId.process(&[0x70], &mut state, 0, 0),
            Some(PendingResponse::ProgressorId)
        );
    }
}
