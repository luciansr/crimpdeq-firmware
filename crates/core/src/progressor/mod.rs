//! Tindeq Progressor wire protocol: opcode decoding and response encoding.
//!
//! This is the byte-level half of the protocol — the part with no hardware and
//! no GATT stack in it, so it is unit-tested on the host. The firmware keeps
//! everything that genuinely needs its environment: `DataPoint` (which must
//! implement `trouble-host`'s `AsGatt`, so it has to be a local type), the
//! device-state transitions, and the `defmt` logging.
//!
//! Everything is little-endian, per the [Tindeq API documentation].
//!
//! [Tindeq API documentation]: https://tindeq.com/progressor_api/

pub mod state;

#[cfg(feature = "test-mode")]
use crate::sensor::waveform::{Waveform, WaveformConfig};

/// Largest Control Point write the protocol defines, in bytes.
///
/// The longest command is an opcode plus one `f32`; the rest is headroom for a
/// client that writes more than it needs to. A write longer than this is
/// truncated rather than rejected — the opcode is in the first byte, so a
/// trailing excess cannot change what the command means.
pub const MAX_CONTROL_POINT_PAYLOAD: usize = 10;

/// Number of bytes in the device ID.
pub const DEVICE_ID_SIZE: usize = 6;
/// Size in bytes of one packed weight measurement (`f32` weight + `u32` µs).
pub const WEIGHT_MEASUREMENT_SIZE: usize = 8;
/// Bytes of framing ahead of every data-point payload (response code + length).
pub const HEADER_SIZE: usize = 2;
/// Size in bytes of one little-endian `f32` or `u32` field.
const FIELD_SIZE: usize = 4;

/// The placeholder device ID that ships in `crates/firmware/.cargo/config.toml`.
///
/// Twelve identical nibbles: not a serial anyone could have been issued, and a
/// value every unconfigured board would share. A client that expects devices to
/// be distinguishable sees them all as the same one.
pub const PLACEHOLDER_DEVICE_ID: [u8; DEVICE_ID_SIZE] = [0xAA; DEVICE_ID_SIZE];

/// Advertised-name prefix. Kept for Tindeq-app compatibility.
pub const DEVICE_NAME_PREFIX: &str = "Progressor_";
/// Digits of serial in the advertised name, matching a real Progressor.
const DEVICE_NAME_DIGITS: usize = 4;
/// Bytes needed to hold a formatted advertised name.
pub const DEVICE_NAME_SIZE: usize = DEVICE_NAME_PREFIX.len() + DEVICE_NAME_DIGITS;

/// Whether an ID is the unconfigured placeholder rather than a real serial.
pub fn is_placeholder_device_id(id: &[u8; DEVICE_ID_SIZE]) -> bool {
    id == &PLACEHOLDER_DEVICE_ID || id.iter().all(|&byte| byte == 0)
}

/// Parse a device ID from a hex string, e.g. `"AABBCCDDEEFF"`.
///
/// Returns `None` unless the string is exactly [`DEVICE_ID_SIZE`] bytes of valid
/// hex. The previous parser filled what it could and left the rest zeroed, so a
/// typo silently produced a different device rather than an error.
pub fn parse_device_id(hex: &str) -> Option<[u8; DEVICE_ID_SIZE]> {
    let bytes = hex.as_bytes();
    if bytes.len() != DEVICE_ID_SIZE * 2 {
        return None;
    }
    let mut id = [0u8; DEVICE_ID_SIZE];
    for (index, byte) in id.iter_mut().enumerate() {
        let pair = hex.get(index * 2..index * 2 + 2)?;
        *byte = u8::from_str_radix(pair, 16).ok()?;
    }
    Some(id)
}

/// The four-digit serial shown in the advertised name, derived from the ID.
///
/// A real Progressor advertises `Progressor_<serial>`, so the name and the ID
/// describe the same device. Taking the low two bytes means the name changes
/// whenever the ID does, which is what makes them consistent by construction
/// rather than by someone remembering to update both.
pub fn device_name_suffix(id: &[u8; DEVICE_ID_SIZE]) -> u16 {
    let low = u16::from_be_bytes([id[DEVICE_ID_SIZE - 2], id[DEVICE_ID_SIZE - 1]]);
    low % 10_000
}

/// Format the advertised name for an ID into `buffer`.
///
/// `no_std` has no `format!`, and the advertising payload needs a `&str`, so the
/// caller owns the storage and the name borrows it. The firmware allocates the
/// buffer statically, which is what makes the result live long enough to
/// advertise.
pub fn format_device_name<'a>(
    id: &[u8; DEVICE_ID_SIZE],
    buffer: &'a mut [u8; DEVICE_NAME_SIZE],
) -> &'a str {
    let prefix = DEVICE_NAME_PREFIX.as_bytes();
    buffer[..prefix.len()].copy_from_slice(prefix);

    let mut suffix = device_name_suffix(id);
    for offset in (0..DEVICE_NAME_DIGITS).rev() {
        buffer[prefix.len() + offset] = b'0' + (suffix % 10) as u8;
        suffix /= 10;
    }
    // Only ASCII was written: a fixed prefix plus decimal digits.
    core::str::from_utf8(buffer).unwrap_or(DEVICE_NAME_PREFIX)
}

/// Commands the client can write to the Control Point characteristic.
///
/// Values 0x64–0x70 are the published Tindeq set; the rest are Crimpdeq
/// additions, marked below.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ControlOpCode {
    /// Zero the scale with no load applied.
    TareScale = 0x64,
    /// Start continuous weight measurement.
    StartMeasurement = 0x65,
    /// Stop weight measurement (do this before sampling the battery).
    StopMeasurement = 0x66,
    /// Start a peak RFD measurement; answered by response `0x02`.
    StartPeakRfdMeasurement = 0x67,
    /// Start a peak RFD measurement series; answered by response `0x03` per rep.
    StartPeakRfdMeasurementSeries = 0x68,
    /// Add a calibration point at a known weight (`f32` kg at bytes 1..5).
    AddCalibrationPoint = 0x69,
    /// Save calibration. Not implemented.
    SaveCalibration = 0x6A,
    /// Get the application version.
    GetAppVersion = 0x6B,
    /// Get error information. Not implemented.
    GetErrorInformation = 0x6C,
    /// Clear error information. Not implemented.
    ClearErrorInformation = 0x6D,
    /// Turn the Progressor off (enter deep sleep).
    Shutdown = 0x6E,
    /// Measure the battery voltage, in millivolts.
    SampleBattery = 0x6F,
    /// Get the Progressor ID.
    GetProgressorId = 0x70,
    /// Read back the calibration factor and points. Crimpdeq extension.
    GetCalibration = 0x72,
    /// Restore the default calibration factor. Crimpdeq extension.
    DefaultCalibration = 0x74,
    /// Configure the synthetic load cell. **Test-mode builds only** — the
    /// variant does not exist otherwise, so the opcode decodes to `None` and
    /// falls through the firmware's "unsupported opcode" path exactly as any
    /// other unknown byte would. See [`TestCommand`].
    #[cfg(feature = "test-mode")]
    TestMode = 0x7F,
}

impl ControlOpCode {
    /// Decode a control-point opcode byte.
    pub const fn from_byte(byte: u8) -> Option<Self> {
        match byte {
            0x64 => Some(ControlOpCode::TareScale),
            0x65 => Some(ControlOpCode::StartMeasurement),
            0x66 => Some(ControlOpCode::StopMeasurement),
            0x67 => Some(ControlOpCode::StartPeakRfdMeasurement),
            0x68 => Some(ControlOpCode::StartPeakRfdMeasurementSeries),
            0x69 => Some(ControlOpCode::AddCalibrationPoint),
            0x6A => Some(ControlOpCode::SaveCalibration),
            0x6B => Some(ControlOpCode::GetAppVersion),
            0x6C => Some(ControlOpCode::GetErrorInformation),
            0x6D => Some(ControlOpCode::ClearErrorInformation),
            0x6E => Some(ControlOpCode::Shutdown),
            0x6F => Some(ControlOpCode::SampleBattery),
            0x70 => Some(ControlOpCode::GetProgressorId),
            0x72 => Some(ControlOpCode::GetCalibration),
            0x74 => Some(ControlOpCode::DefaultCalibration),
            #[cfg(feature = "test-mode")]
            0x7F => Some(ControlOpCode::TestMode),
            _ => None,
        }
    }

    /// The wire byte for this opcode.
    pub const fn as_byte(self) -> u8 {
        self as u8
    }

    /// Whether this command should reset the idle-sleep timer.
    ///
    /// Battery sampling is polled by apps in the background, so it must not
    /// keep an otherwise-unused device awake indefinitely.
    pub const fn counts_as_activity(self) -> bool {
        !matches!(self, ControlOpCode::SampleBattery)
    }
}

/// Parse the target weight from an [`ControlOpCode::AddCalibrationPoint`] write.
///
/// The payload is `[0x69, f32 kg (little-endian)]`. Returns `None` if the write
/// is short or the weight is not a finite, non-negative number.
pub fn parse_calibration_weight(data: &[u8]) -> Option<f32> {
    let bytes: [u8; FIELD_SIZE] = data.get(1..1 + FIELD_SIZE)?.try_into().ok()?;
    let weight = f32::from_le_bytes(bytes);
    (weight.is_finite() && weight >= 0.0).then_some(weight)
}

/// A response the device sends on the Data Point characteristic.
///
/// Borrows its payload so the firmware can encode straight out of its
/// measurement buffer without a copy.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Response<'a> {
    /// Battery voltage, in millivolts.
    SampleBatteryVoltage(u32),
    /// A batch of `(weight kg, timestamp µs)` samples.
    WeightMeasurement(&'a [(f32, u32)]),
    /// The active calibration factor.
    CalibrationFactor(f32),
    /// One stored calibration point, as `(raw, weight kg)`.
    CalibrationPoint(f32, f32),
    /// The battery is empty; the device powers off after sending this.
    LowPowerWarning,
    /// The application version string.
    AppVersion(&'a [u8]),
    /// The Progressor ID.
    ProgressorId([u8; DEVICE_ID_SIZE]),
    /// Peak rate of force development: `(kg/s, microseconds)`.
    ///
    /// The published API names response `0x02` but not its payload, and there is
    /// no real Progressor here to compare against. This carries the same
    /// `(value, when)` shape every other measurement uses; see [`crate::rfd`] for
    /// why answering in a plausible layout still beats silence.
    RfdPeak(f32, u32),
    /// One peak in a series: `(kg/s, microseconds)`. Payload inferred, as above.
    RfdPeakSeries(f32, u32),
    /// The synthetic load cell's current configuration. Test-mode builds only.
    #[cfg(feature = "test-mode")]
    TestModeConfig(TestModeReport),
}

impl Response<'_> {
    /// The response code byte that leads the notification.
    ///
    /// Command acknowledgements (battery, version, ID) all share code 0x00 —
    /// the client tells them apart by which command it sent.
    pub const fn code(&self) -> u8 {
        match self {
            Response::SampleBatteryVoltage(..)
            | Response::AppVersion(..)
            | Response::ProgressorId(..) => 0x00,
            Response::WeightMeasurement(..) => 0x01,
            Response::RfdPeak(..) => 0x02,
            Response::RfdPeakSeries(..) => 0x03,
            Response::LowPowerWarning => 0x04,
            Response::CalibrationFactor(..) => 0x05,
            Response::CalibrationPoint(..) => 0x06,
            #[cfg(feature = "test-mode")]
            Response::TestModeConfig(..) => 0x7F,
        }
    }

    /// Write just the payload into `buffer`, returning how many bytes were used.
    ///
    /// Truncates to the space available, so an over-long payload can never
    /// overrun the caller's fixed-size data-point buffer.
    pub fn encode_payload(&self, buffer: &mut [u8]) -> usize {
        let mut writer = Writer::new(buffer);
        match self {
            Response::SampleBatteryVoltage(millivolts) => writer.u32(*millivolts),
            Response::WeightMeasurement(samples) => {
                for (weight, timestamp) in *samples {
                    writer.f32(*weight);
                    writer.u32(*timestamp);
                }
            }
            Response::CalibrationFactor(factor) => writer.f32(*factor),
            Response::CalibrationPoint(raw, weight) => {
                writer.f32(*raw);
                writer.f32(*weight);
            }
            Response::LowPowerWarning => {}
            Response::RfdPeak(kg_per_second, timestamp_us)
            | Response::RfdPeakSeries(kg_per_second, timestamp_us) => {
                writer.f32(*kg_per_second);
                writer.u32(*timestamp_us);
            }
            Response::AppVersion(version) => writer.bytes(version),
            Response::ProgressorId(id) => {
                // The ID goes out least-significant byte first.
                let mut reversed = *id;
                reversed.reverse();
                writer.bytes(&reversed);
            }
            #[cfg(feature = "test-mode")]
            Response::TestModeConfig(report) => report.encode(&mut writer),
        }
        writer.written()
    }

    /// Write the complete notification — `[code, length, payload…]` — into
    /// `buffer`, returning how many bytes were used.
    pub fn encode(&self, buffer: &mut [u8]) -> usize {
        if buffer.len() < HEADER_SIZE {
            return 0;
        }
        let written = self.encode_payload(&mut buffer[HEADER_SIZE..]);
        buffer[0] = self.code();
        buffer[1] = written as u8;
        HEADER_SIZE + written
    }
}

/// A bounds-checked little-endian byte writer.
struct Writer<'a> {
    buffer: &'a mut [u8],
    position: usize,
}

impl<'a> Writer<'a> {
    fn new(buffer: &'a mut [u8]) -> Self {
        Self {
            buffer,
            position: 0,
        }
    }

    fn written(&self) -> usize {
        self.position
    }

    fn bytes(&mut self, source: &[u8]) {
        let remaining = self.buffer.len() - self.position;
        let length = source.len().min(remaining);
        self.buffer[self.position..self.position + length].copy_from_slice(&source[..length]);
        self.position += length;
    }

    fn u32(&mut self, value: u32) {
        self.bytes(&value.to_le_bytes());
    }

    fn f32(&mut self, value: f32) {
        self.bytes(&value.to_le_bytes());
    }

    #[cfg(feature = "test-mode")]
    fn u8(&mut self, value: u8) {
        self.bytes(&[value]);
    }
}

/// Runtime control of the synthetic load cell, carried on opcode
/// [`ControlOpCode::TestMode`] (`0x7F`).
///
/// The layout is `[0x7F, sub-command, f32 argument (little-endian)]`, which fits
/// the 10-byte control point, so every command can be typed by hand into a
/// generic BLE tool. Sub-commands that take no argument ignore the remaining
/// bytes.
///
/// This whole surface is compiled out when the `test-mode` feature is off.
#[cfg(feature = "test-mode")]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TestCommand {
    /// Select the waveform shape.
    SetWaveform(Waveform),
    /// Set the peak deviation from the offset, in kilograms.
    SetAmplitude(f32),
    /// Set the baseline load, in kilograms.
    SetOffset(f32),
    /// Set the fundamental (or chirp start) frequency, in hertz.
    SetFrequency(f32),
    /// Set the chirp end frequency, in hertz.
    SetChirpEnd(f32),
    /// Set the chirp sweep / hangboard cycle length, in seconds.
    SetPeriod(f32),
    /// Set the additive noise amplitude, in kilograms.
    SetNoise(f32),
    /// Restart the waveform phase.
    Restart,
    /// Ask the device to report its current configuration.
    QueryConfig,
}

#[cfg(feature = "test-mode")]
impl TestCommand {
    /// Sub-command byte for [`TestCommand::SetWaveform`].
    pub const SUB_SET_WAVEFORM: u8 = 0x01;
    /// Sub-command byte for [`TestCommand::SetAmplitude`].
    pub const SUB_SET_AMPLITUDE: u8 = 0x02;
    /// Sub-command byte for [`TestCommand::SetOffset`].
    pub const SUB_SET_OFFSET: u8 = 0x03;
    /// Sub-command byte for [`TestCommand::SetFrequency`].
    pub const SUB_SET_FREQUENCY: u8 = 0x04;
    /// Sub-command byte for [`TestCommand::SetChirpEnd`].
    pub const SUB_SET_CHIRP_END: u8 = 0x05;
    /// Sub-command byte for [`TestCommand::SetPeriod`].
    pub const SUB_SET_PERIOD: u8 = 0x06;
    /// Sub-command byte for [`TestCommand::SetNoise`].
    pub const SUB_SET_NOISE: u8 = 0x07;
    /// Sub-command byte for [`TestCommand::Restart`].
    pub const SUB_RESTART: u8 = 0x08;
    /// Sub-command byte for [`TestCommand::QueryConfig`].
    pub const SUB_QUERY_CONFIG: u8 = 0x09;

    /// Parse a complete control-point write, including the leading `0x7F`.
    ///
    /// Returns `None` for a short write, an unknown sub-command, or a
    /// non-finite / out-of-range argument.
    pub fn parse(data: &[u8]) -> Option<Self> {
        if data.first().copied()? != ControlOpCode::TestMode.as_byte() {
            return None;
        }
        let sub = data.get(1).copied()?;

        // Sub-commands without an argument first, so a bare 2-byte write works.
        match sub {
            Self::SUB_RESTART => return Some(TestCommand::Restart),
            Self::SUB_QUERY_CONFIG => return Some(TestCommand::QueryConfig),
            Self::SUB_SET_WAVEFORM => {
                return Waveform::from_u8(data.get(2).copied()?).map(TestCommand::SetWaveform);
            }
            _ => {}
        }

        let bytes: [u8; FIELD_SIZE] = data.get(2..2 + FIELD_SIZE)?.try_into().ok()?;
        let argument = f32::from_le_bytes(bytes);
        if !argument.is_finite() {
            return None;
        }

        match sub {
            Self::SUB_SET_AMPLITUDE => {
                (argument >= 0.0).then_some(TestCommand::SetAmplitude(argument))
            }
            Self::SUB_SET_OFFSET => Some(TestCommand::SetOffset(argument)),
            Self::SUB_SET_FREQUENCY => {
                (argument > 0.0).then_some(TestCommand::SetFrequency(argument))
            }
            Self::SUB_SET_CHIRP_END => {
                (argument > 0.0).then_some(TestCommand::SetChirpEnd(argument))
            }
            Self::SUB_SET_PERIOD => (argument > 0.0).then_some(TestCommand::SetPeriod(argument)),
            Self::SUB_SET_NOISE => (argument >= 0.0).then_some(TestCommand::SetNoise(argument)),
            _ => None,
        }
    }

    /// Apply this command to a waveform configuration.
    ///
    /// Returns `true` if the configuration changed, so the caller knows whether
    /// to restart the generator's phase.
    pub fn apply(self, config: &mut WaveformConfig) -> bool {
        match self {
            TestCommand::SetWaveform(waveform) => config.waveform = waveform,
            TestCommand::SetAmplitude(kilograms) => config.amplitude_kg = kilograms,
            TestCommand::SetOffset(kilograms) => config.offset_kg = kilograms,
            TestCommand::SetFrequency(hertz) => config.frequency_hz = hertz,
            TestCommand::SetChirpEnd(hertz) => config.chirp_end_hz = hertz,
            TestCommand::SetPeriod(seconds) => config.period_s = seconds,
            TestCommand::SetNoise(kilograms) => config.noise_kg = kilograms,
            TestCommand::Restart => return true,
            TestCommand::QueryConfig => return false,
        }
        true
    }
}

/// A snapshot of the test-mode configuration, sent in reply to
/// [`TestCommand::QueryConfig`].
#[cfg(feature = "test-mode")]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TestModeReport {
    /// The active waveform.
    pub waveform: Waveform,
    /// Peak deviation from the offset, in kilograms.
    pub amplitude_kg: f32,
    /// Baseline load, in kilograms.
    pub offset_kg: f32,
    /// Fundamental (or chirp start) frequency, in hertz.
    pub frequency_hz: f32,
    /// Additive noise amplitude, in kilograms.
    pub noise_kg: f32,
    /// The simulated ADC acquisition rate, in hertz.
    pub adc_rate_hz: u32,
    /// The BLE report rate, in hertz.
    pub report_rate_hz: u32,
    /// Samples packed into each notification.
    pub samples_per_packet: u8,
}

#[cfg(feature = "test-mode")]
impl TestModeReport {
    /// Encoded size in bytes: waveform + 4 floats + 2 rates + packet size.
    pub const SIZE: usize = 1 + 4 * FIELD_SIZE + 2 * FIELD_SIZE + 1;

    /// Build a report from a waveform configuration and the pipeline rates.
    pub fn new(
        config: &WaveformConfig,
        adc_rate_hz: u32,
        report_rate_hz: u32,
        samples_per_packet: u8,
    ) -> Self {
        Self {
            waveform: config.waveform,
            amplitude_kg: config.amplitude_kg,
            offset_kg: config.offset_kg,
            frequency_hz: config.frequency_hz,
            noise_kg: config.noise_kg,
            adc_rate_hz,
            report_rate_hz,
            samples_per_packet,
        }
    }

    fn encode(&self, writer: &mut Writer<'_>) {
        writer.u8(self.waveform as u8);
        writer.f32(self.amplitude_kg);
        writer.f32(self.offset_kg);
        writer.f32(self.frequency_hz);
        writer.f32(self.noise_kg);
        writer.u32(self.adc_rate_hz);
        writer.u32(self.report_rate_hz);
        writer.u8(self.samples_per_packet);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn published_opcodes_decode_to_their_documented_values() {
        // The Tindeq set, checked against the published API and the reference
        // Python client (CMD_TARE_SCALE = 100 = 0x64, and up from there).
        for (byte, expected) in [
            (0x64u8, ControlOpCode::TareScale),
            (0x65, ControlOpCode::StartMeasurement),
            (0x66, ControlOpCode::StopMeasurement),
            (0x67, ControlOpCode::StartPeakRfdMeasurement),
            (0x68, ControlOpCode::StartPeakRfdMeasurementSeries),
            (0x69, ControlOpCode::AddCalibrationPoint),
            (0x6A, ControlOpCode::SaveCalibration),
            (0x6B, ControlOpCode::GetAppVersion),
            (0x6C, ControlOpCode::GetErrorInformation),
            (0x6D, ControlOpCode::ClearErrorInformation),
            (0x6E, ControlOpCode::Shutdown),
            (0x6F, ControlOpCode::SampleBattery),
            (0x70, ControlOpCode::GetProgressorId),
            (0x72, ControlOpCode::GetCalibration),
            (0x74, ControlOpCode::DefaultCalibration),
        ] {
            assert_eq!(ControlOpCode::from_byte(byte), Some(expected));
            assert_eq!(expected.as_byte(), byte);
        }
    }

    #[test]
    fn unknown_opcodes_are_rejected() {
        for byte in [0x00u8, 0x63, 0x71, 0x73, 0x75, 0xFF] {
            assert_eq!(ControlOpCode::from_byte(byte), None, "byte {byte:#x}");
        }
    }

    #[test]
    fn only_battery_sampling_skips_the_activity_timer() {
        assert!(!ControlOpCode::SampleBattery.counts_as_activity());
        assert!(ControlOpCode::TareScale.counts_as_activity());
        assert!(ControlOpCode::StartMeasurement.counts_as_activity());
        assert!(ControlOpCode::Shutdown.counts_as_activity());
    }

    #[test]
    fn calibration_weight_parses_a_little_endian_float() {
        let mut write = [0u8; 5];
        write[0] = ControlOpCode::AddCalibrationPoint.as_byte();
        write[1..5].copy_from_slice(&12.5f32.to_le_bytes());
        assert_eq!(parse_calibration_weight(&write), Some(12.5));
    }

    #[test]
    fn calibration_weight_rejects_short_and_invalid_payloads() {
        assert_eq!(parse_calibration_weight(&[0x69, 0x00, 0x00]), None);
        assert_eq!(parse_calibration_weight(&[]), None);

        let mut negative = [0u8; 5];
        negative[1..5].copy_from_slice(&(-1.0f32).to_le_bytes());
        assert_eq!(parse_calibration_weight(&negative), None);

        let mut not_a_number = [0u8; 5];
        not_a_number[1..5].copy_from_slice(&f32::NAN.to_le_bytes());
        assert_eq!(parse_calibration_weight(&not_a_number), None);
    }

    #[test]
    fn weight_measurements_encode_as_f32_kg_plus_u32_micros() {
        let samples = [(12.5f32, 6_250u32), (-3.25, 18_750)];
        let mut buffer = [0u8; 32];
        let written = Response::WeightMeasurement(&samples).encode(&mut buffer);

        assert_eq!(written, HEADER_SIZE + 2 * WEIGHT_MEASUREMENT_SIZE);
        assert_eq!(buffer[0], 0x01, "weight measurement response code");
        assert_eq!(buffer[1], 16, "payload length");
        assert_eq!(f32::from_le_bytes(buffer[2..6].try_into().unwrap()), 12.5);
        assert_eq!(u32::from_le_bytes(buffer[6..10].try_into().unwrap()), 6_250);
        assert_eq!(
            f32::from_le_bytes(buffer[10..14].try_into().unwrap()),
            -3.25
        );
        assert_eq!(
            u32::from_le_bytes(buffer[14..18].try_into().unwrap()),
            18_750
        );
    }

    #[test]
    fn battery_voltage_encodes_as_a_u32_in_millivolts() {
        let mut buffer = [0u8; 16];
        let written = Response::SampleBatteryVoltage(4_137).encode(&mut buffer);
        assert_eq!(written, HEADER_SIZE + 4);
        assert_eq!(buffer[0], 0x00, "command response code");
        assert_eq!(buffer[1], 4);
        assert_eq!(u32::from_le_bytes(buffer[2..6].try_into().unwrap()), 4_137);
    }

    #[test]
    fn calibration_responses_use_their_own_codes() {
        let mut buffer = [0u8; 16];
        let written = Response::CalibrationFactor(0.08).encode(&mut buffer);
        assert_eq!(written, HEADER_SIZE + 4);
        assert_eq!(buffer[0], 0x05);
        assert_eq!(f32::from_le_bytes(buffer[2..6].try_into().unwrap()), 0.08);

        let written = Response::CalibrationPoint(1234.0, 20.0).encode(&mut buffer);
        assert_eq!(written, HEADER_SIZE + 8);
        assert_eq!(buffer[0], 0x06);
        assert_eq!(f32::from_le_bytes(buffer[2..6].try_into().unwrap()), 1234.0);
        assert_eq!(f32::from_le_bytes(buffer[6..10].try_into().unwrap()), 20.0);
    }

    /// The shipped placeholder has to be recognisable, because it is what the
    /// firmware falls back off of when deriving an ID from the chip.
    #[test]
    fn the_placeholder_id_is_detected() {
        assert!(is_placeholder_device_id(&PLACEHOLDER_DEVICE_ID));
        assert!(is_placeholder_device_id(&[0; DEVICE_ID_SIZE]));
        assert!(!is_placeholder_device_id(&[
            0xE4, 0xB0, 0x63, 0x00, 0x1B, 0xD5
        ]));
    }

    /// The old parser filled what it could and left the rest zeroed, so a typo
    /// silently produced a *different* device instead of an error.
    #[test]
    fn parsing_a_device_id_rejects_anything_malformed() {
        assert_eq!(
            parse_device_id("E4B063001BD5"),
            Some([0xE4, 0xB0, 0x63, 0x00, 0x1B, 0xD5])
        );
        assert_eq!(parse_device_id("E4B063001BD"), None, "too short");
        assert_eq!(parse_device_id("E4B063001BD5FF"), None, "too long");
        assert_eq!(parse_device_id("E4B063001BZZ"), None, "not hex");
        assert_eq!(parse_device_id(""), None);
    }

    /// The advertised name and the ID have to describe the same device — an app
    /// that cross-checks them sees an inconsistent device otherwise, which is the
    /// most likely reason a placeholder ID is rejected.
    #[test]
    fn the_advertised_name_is_derived_from_the_id() {
        let id = [0xE4, 0xB0, 0x63, 0x00, 0x1B, 0xD5];
        assert_eq!(device_name_suffix(&id), 7125, "0x1BD5 is 7125");

        let mut buffer = [0u8; DEVICE_NAME_SIZE];
        assert_eq!(format_device_name(&id, &mut buffer), "Progressor_7125");
    }

    /// Suffixes are always four digits: a short serial has to be zero-padded, or
    /// the advertised name changes length between boards.
    #[test]
    fn short_serials_are_zero_padded() {
        let mut buffer = [0u8; DEVICE_NAME_SIZE];
        assert_eq!(
            format_device_name(&[0, 0, 0, 0, 0x00, 0x2A], &mut buffer),
            "Progressor_0042"
        );
        assert_eq!(
            format_device_name(&[0, 0, 0, 0, 0xFF, 0xFF], &mut buffer),
            "Progressor_5535",
            "65535 wraps into four digits"
        );
    }

    /// Two boards must not advertise the same name, which is exactly what the
    /// placeholder guaranteed.
    #[test]
    fn different_ids_give_different_names() {
        let mut left = [0u8; DEVICE_NAME_SIZE];
        let mut right = [0u8; DEVICE_NAME_SIZE];
        let a = format_device_name(&[0xAE, 0x27, 0x6E, 0x82, 0x50, 0x99], &mut left).to_owned();
        let b = format_device_name(&[0xAE, 0x27, 0x6E, 0x82, 0x51, 0x02], &mut right).to_owned();
        assert_ne!(a, b);
    }

    #[test]
    fn progressor_id_goes_out_least_significant_byte_first() {
        let mut buffer = [0u8; 16];
        let written = Response::ProgressorId([1, 2, 3, 4, 5, 6]).encode(&mut buffer);
        assert_eq!(written, HEADER_SIZE + DEVICE_ID_SIZE);
        assert_eq!(buffer[0], 0x00);
        assert_eq!(&buffer[2..8], &[6, 5, 4, 3, 2, 1]);
    }

    #[test]
    fn empty_responses_carry_only_the_header() {
        let mut buffer = [0u8; 8];
        let written = Response::LowPowerWarning.encode(&mut buffer);
        assert_eq!(written, HEADER_SIZE);
        assert_eq!(buffer[0], 0x04);
        assert_eq!(buffer[1], 0);
    }

    /// The declared length byte must always equal the number of payload bytes
    /// actually written — a client reads the former and trusts it.
    #[test]
    fn the_declared_length_always_matches_the_bytes_written() {
        let samples = [(1.0f32, 0u32); 3];
        let responses = [
            (Response::SampleBatteryVoltage(4_000), 4),
            (Response::WeightMeasurement(&samples), 24),
            (Response::CalibrationFactor(0.08), 4),
            (Response::CalibrationPoint(1.0, 2.0), 8),
            (Response::LowPowerWarning, 0),
            (Response::AppVersion(b"2.0.4"), 5),
            (Response::ProgressorId([0; DEVICE_ID_SIZE]), DEVICE_ID_SIZE),
            (Response::RfdPeak(0.0, 0), WEIGHT_MEASUREMENT_SIZE),
            (Response::RfdPeakSeries(0.0, 0), WEIGHT_MEASUREMENT_SIZE),
        ];
        let mut buffer = [0u8; 64];
        for (response, expected) in responses {
            let written = response.encode(&mut buffer);
            assert_eq!(written - HEADER_SIZE, expected, "{response:?} payload size");
            assert_eq!(
                buffer[1] as usize,
                written - HEADER_SIZE,
                "{response:?} declared length must match what was written"
            );
        }
    }

    #[test]
    fn encoding_truncates_rather_than_overrunning_a_small_buffer() {
        // Six samples need 48 payload bytes; only 16 are available.
        let samples = [(1.0f32, 2u32); 6];
        let mut buffer = [0u8; HEADER_SIZE + 16];
        let written = Response::WeightMeasurement(&samples).encode(&mut buffer);
        assert_eq!(written, HEADER_SIZE + 16);
        assert_eq!(buffer[1], 16, "declared length must match what fits");

        // A buffer too small even for the header writes nothing.
        let mut tiny = [0u8; 1];
        assert_eq!(Response::LowPowerWarning.encode(&mut tiny), 0);
    }

    #[cfg(feature = "test-mode")]
    mod test_mode {
        use super::*;
        use crate::sensor::waveform::Waveform;

        fn write(sub: u8, argument: f32) -> [u8; 6] {
            let mut data = [0u8; 6];
            data[0] = ControlOpCode::TestMode.as_byte();
            data[1] = sub;
            data[2..6].copy_from_slice(&argument.to_le_bytes());
            data
        }

        #[test]
        fn the_vendor_opcode_sits_clear_of_the_tindeq_range() {
            // Published commands occupy 0x64..=0x70; ours must not collide.
            let byte = ControlOpCode::TestMode.as_byte();
            assert_eq!(byte, 0x7F);
            assert!(byte > 0x74, "must sit above every real opcode");
        }

        #[test]
        fn every_sub_command_round_trips() {
            assert_eq!(
                TestCommand::parse(&write(TestCommand::SUB_SET_AMPLITUDE, 25.0)),
                Some(TestCommand::SetAmplitude(25.0))
            );
            assert_eq!(
                TestCommand::parse(&write(TestCommand::SUB_SET_OFFSET, -2.5)),
                Some(TestCommand::SetOffset(-2.5))
            );
            assert_eq!(
                TestCommand::parse(&write(TestCommand::SUB_SET_FREQUENCY, 3.5)),
                Some(TestCommand::SetFrequency(3.5))
            );
            assert_eq!(
                TestCommand::parse(&write(TestCommand::SUB_SET_CHIRP_END, 40.0)),
                Some(TestCommand::SetChirpEnd(40.0))
            );
            assert_eq!(
                TestCommand::parse(&write(TestCommand::SUB_SET_PERIOD, 8.0)),
                Some(TestCommand::SetPeriod(8.0))
            );
            assert_eq!(
                TestCommand::parse(&write(TestCommand::SUB_SET_NOISE, 0.25)),
                Some(TestCommand::SetNoise(0.25))
            );
        }

        #[test]
        fn argument_free_sub_commands_accept_a_two_byte_write() {
            let restart = [ControlOpCode::TestMode.as_byte(), TestCommand::SUB_RESTART];
            assert_eq!(TestCommand::parse(&restart), Some(TestCommand::Restart));

            let query = [
                ControlOpCode::TestMode.as_byte(),
                TestCommand::SUB_QUERY_CONFIG,
            ];
            assert_eq!(TestCommand::parse(&query), Some(TestCommand::QueryConfig));
        }

        #[test]
        fn waveform_selection_takes_a_single_byte() {
            let data = [
                ControlOpCode::TestMode.as_byte(),
                TestCommand::SUB_SET_WAVEFORM,
                Waveform::Chirp as u8,
            ];
            assert_eq!(
                TestCommand::parse(&data),
                Some(TestCommand::SetWaveform(Waveform::Chirp))
            );

            let unknown = [
                ControlOpCode::TestMode.as_byte(),
                TestCommand::SUB_SET_WAVEFORM,
                200,
            ];
            assert_eq!(TestCommand::parse(&unknown), None);
        }

        #[test]
        fn malformed_test_commands_are_rejected() {
            // Wrong leading opcode.
            assert_eq!(TestCommand::parse(&[0x65, TestCommand::SUB_RESTART]), None);
            // Truncated argument.
            assert_eq!(
                TestCommand::parse(&[
                    ControlOpCode::TestMode.as_byte(),
                    TestCommand::SUB_SET_AMPLITUDE,
                    0x00
                ]),
                None
            );
            // Unknown sub-command.
            assert_eq!(TestCommand::parse(&write(0xEE, 1.0)), None);
            // Non-finite and out-of-range arguments.
            assert_eq!(
                TestCommand::parse(&write(TestCommand::SUB_SET_AMPLITUDE, f32::NAN)),
                None
            );
            assert_eq!(
                TestCommand::parse(&write(TestCommand::SUB_SET_AMPLITUDE, -1.0)),
                None
            );
            assert_eq!(
                TestCommand::parse(&write(TestCommand::SUB_SET_FREQUENCY, 0.0)),
                None
            );
            // Empty write.
            assert_eq!(TestCommand::parse(&[]), None);
        }

        #[test]
        fn commands_apply_to_a_waveform_config() {
            let mut config = WaveformConfig::default();
            assert!(TestCommand::SetWaveform(Waveform::Ramp).apply(&mut config));
            assert!(TestCommand::SetAmplitude(33.0).apply(&mut config));
            assert!(TestCommand::SetFrequency(7.0).apply(&mut config));
            assert!(TestCommand::SetNoise(0.75).apply(&mut config));
            assert_eq!(config.waveform, Waveform::Ramp);
            assert_eq!(config.amplitude_kg, 33.0);
            assert_eq!(config.frequency_hz, 7.0);
            assert_eq!(config.noise_kg, 0.75);

            // Querying must not mutate anything.
            let before = config.amplitude_kg;
            assert!(!TestCommand::QueryConfig.apply(&mut config));
            assert_eq!(config.amplitude_kg, before);
        }

        #[test]
        fn the_config_report_encodes_to_a_fixed_layout() {
            let config = WaveformConfig {
                waveform: Waveform::Sine,
                amplitude_kg: 20.0,
                offset_kg: 25.0,
                frequency_hz: 1.5,
                noise_kg: 0.05,
                ..WaveformConfig::default()
            };
            let report = TestModeReport::new(&config, 2000, 80, 5);
            let mut buffer = [0u8; 64];
            let written = Response::TestModeConfig(report).encode(&mut buffer);

            assert_eq!(buffer[0], 0x7F, "vendor response code");
            assert_eq!(written, HEADER_SIZE + TestModeReport::SIZE);
            assert_eq!(buffer[2], Waveform::Sine as u8);
            assert_eq!(f32::from_le_bytes(buffer[3..7].try_into().unwrap()), 20.0);
            assert_eq!(f32::from_le_bytes(buffer[7..11].try_into().unwrap()), 25.0);
            assert_eq!(f32::from_le_bytes(buffer[11..15].try_into().unwrap()), 1.5);
            assert_eq!(f32::from_le_bytes(buffer[15..19].try_into().unwrap()), 0.05);
            assert_eq!(u32::from_le_bytes(buffer[19..23].try_into().unwrap()), 2000);
            assert_eq!(u32::from_le_bytes(buffer[23..27].try_into().unwrap()), 80);
            assert_eq!(buffer[27], 5);
        }
    }
}
