//! An independent implementation of the Tindeq Progressor wire format.
//!
//! Deliberately **not** shared with `crimpdeq-core`. If the harness decoded
//! notifications with the same code the firmware encodes them with, an error in
//! that code would cancel out and the test would pass. Written from the
//! [published API](https://tindeq.com/progressor_api/) instead, so the two are
//! only in agreement when the firmware is actually correct.

use uuid::Uuid;

/// Progressor service.
pub const SERVICE_UUID: Uuid = Uuid::from_u128(0x7e4e1701_1ea6_40c9_9dcc_13d34ffead57);
/// Data Point characteristic — notifications carrying measurements and replies.
pub const DATA_POINT_UUID: Uuid = Uuid::from_u128(0x7e4e1702_1ea6_40c9_9dcc_13d34ffead57);
/// Control Point characteristic — commands written by the client.
pub const CONTROL_POINT_UUID: Uuid = Uuid::from_u128(0x7e4e1703_1ea6_40c9_9dcc_13d34ffead57);

/// Advertised-name prefix the firmware keeps for Tindeq app compatibility.
pub const NAME_PREFIX: &str = "Progressor";

// Commands (Control Point).
pub const CMD_TARE: u8 = 0x64;
pub const CMD_START_MEASUREMENT: u8 = 0x65;
pub const CMD_STOP_MEASUREMENT: u8 = 0x66;
pub const CMD_START_PEAK_RFD: u8 = 0x67;
pub const CMD_START_PEAK_RFD_SERIES: u8 = 0x68;
pub const CMD_GET_APP_VERSION: u8 = 0x6B;
pub const CMD_SAMPLE_BATTERY: u8 = 0x6F;
pub const CMD_GET_PROGRESSOR_ID: u8 = 0x70;
pub const CMD_GET_CALIBRATION: u8 = 0x72;
/// Vendor extension: test-mode configuration. Only exists in test-mode builds.
pub const CMD_TEST_MODE: u8 = 0x7F;

// Response codes (Data Point).
pub const RES_COMMAND: u8 = 0x00;
pub const RES_WEIGHT: u8 = 0x01;
pub const RES_RFD_PEAK: u8 = 0x02;
pub const RES_RFD_PEAK_SERIES: u8 = 0x03;
pub const RES_LOW_POWER: u8 = 0x04;
pub const RES_CALIBRATION_FACTOR: u8 = 0x05;
pub const RES_CALIBRATION_POINT: u8 = 0x06;
pub const RES_TEST_MODE_CONFIG: u8 = 0x7F;

// Test-mode subcommands, written after `CMD_TEST_MODE`.
pub const SUB_SET_WAVEFORM: u8 = 0x01;
pub const SUB_SET_AMPLITUDE: u8 = 0x02;
pub const SUB_SET_OFFSET: u8 = 0x03;
pub const SUB_SET_FREQUENCY: u8 = 0x04;
pub const SUB_SET_NOISE: u8 = 0x07;
pub const SUB_RESTART: u8 = 0x08;
pub const SUB_QUERY_CONFIG: u8 = 0x09;

/// Bytes each weight sample occupies: `f32` kilograms + `u32` microseconds.
pub const SAMPLE_SIZE: usize = 8;

/// Waveform selectors, matching the firmware's `Waveform` discriminants.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Waveform {
    Constant = 0,
    Sine = 1,
    Ramp = 2,
    Step = 3,
    Chirp = 4,
    Hangboard = 5,
    Table = 6,
    CriticalForce = 7,
}

impl Waveform {
    /// Name as the device reports it back, for assertions on the `0x7F` reply.
    pub fn name(self) -> &'static str {
        match self {
            Self::Constant => "constant",
            Self::Sine => "sine",
            Self::Ramp => "ramp",
            Self::Step => "step",
            Self::Chirp => "chirp",
            Self::Hangboard => "hangboard",
            Self::Table => "table",
            Self::CriticalForce => "critical-force",
        }
    }

    /// Decode a selector byte.
    pub fn from_byte(byte: u8) -> Option<Self> {
        Some(match byte {
            0 => Self::Constant,
            1 => Self::Sine,
            2 => Self::Ramp,
            3 => Self::Step,
            4 => Self::Chirp,
            5 => Self::Hangboard,
            6 => Self::Table,
            7 => Self::CriticalForce,
            _ => return None,
        })
    }
}

/// One reported measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    pub weight_kg: f32,
    pub timestamp_us: u32,
}

/// The synthetic load cell's configuration, as the device reports it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TestModeConfig {
    pub waveform: Waveform,
    pub amplitude_kg: f32,
    pub offset_kg: f32,
    pub frequency_hz: f32,
    pub noise_kg: f32,
    pub adc_rate_hz: u32,
    pub report_rate_hz: u32,
    pub samples_per_packet: u8,
}

/// A decoded Data Point notification.
#[derive(Debug, Clone, PartialEq)]
pub enum Notification {
    /// A batch of weight measurements.
    Weight(Vec<Sample>),
    /// A reply to battery / version / ID, disambiguated by what was asked.
    Command(Vec<u8>),
    /// Calibration factor, in kilograms per count.
    CalibrationFactor(f32),
    /// One `(raw, kilograms)` calibration point.
    CalibrationPoint(f32, f32),
    /// Peak rate of force development: `(kg/s, microseconds)`.
    ///
    /// The published API names response `0x02` but not its payload. This decodes
    /// the layout the firmware sends — `f32` then `u32` — which is an inference
    /// from the shape every other measurement uses, not a specification. See
    /// `docs/testing/tindeq-api-audit.md`.
    RfdPeak(f32, u32),
    /// One entry of a peak-RFD series. Same caveat as [`Notification::RfdPeak`].
    RfdPeakSeries(f32, u32),
    /// The battery is empty and the device is about to power off.
    LowPower,
    /// Test-mode configuration report.
    TestMode(Box<TestModeConfig>),
    /// A response code the harness does not model.
    Other { code: u8, body: Vec<u8> },
}

/// Why a notification could not be decoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DecodeError {
    /// Fewer than the two header bytes.
    TooShort(usize),
    /// The declared length does not match the bytes that followed.
    LengthMismatch { declared: usize, actual: usize },
    /// A weight batch whose payload is not a whole number of samples.
    RaggedWeightPayload(usize),
    /// A field was shorter than its type.
    TruncatedField(&'static str),
}

fn take_f32(bytes: &[u8], at: usize, field: &'static str) -> Result<f32, DecodeError> {
    let slice = bytes
        .get(at..at + 4)
        .ok_or(DecodeError::TruncatedField(field))?;
    Ok(f32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

fn take_u32(bytes: &[u8], at: usize, field: &'static str) -> Result<u32, DecodeError> {
    let slice = bytes
        .get(at..at + 4)
        .ok_or(DecodeError::TruncatedField(field))?;
    Ok(u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

/// Decode one Data Point notification.
///
/// The framing is `[response code][payload length][payload...]`, little-endian
/// throughout.
pub fn decode(payload: &[u8]) -> Result<Notification, DecodeError> {
    if payload.len() < 2 {
        return Err(DecodeError::TooShort(payload.len()));
    }
    let code = payload[0];
    let declared = payload[1] as usize;
    let body = &payload[2..];
    if body.len() != declared {
        return Err(DecodeError::LengthMismatch {
            declared,
            actual: body.len(),
        });
    }

    Ok(match code {
        RES_WEIGHT => {
            if !body.len().is_multiple_of(SAMPLE_SIZE) {
                return Err(DecodeError::RaggedWeightPayload(body.len()));
            }
            let mut samples = Vec::with_capacity(body.len() / SAMPLE_SIZE);
            for chunk in body.chunks_exact(SAMPLE_SIZE) {
                samples.push(Sample {
                    weight_kg: take_f32(chunk, 0, "weight")?,
                    timestamp_us: take_u32(chunk, 4, "timestamp")?,
                });
            }
            Notification::Weight(samples)
        }
        RES_COMMAND => Notification::Command(body.to_vec()),
        RES_RFD_PEAK => {
            Notification::RfdPeak(take_f32(body, 0, "rfd")?, take_u32(body, 4, "rfd time")?)
        }
        RES_RFD_PEAK_SERIES => {
            Notification::RfdPeakSeries(take_f32(body, 0, "rfd")?, take_u32(body, 4, "rfd time")?)
        }
        RES_LOW_POWER => Notification::LowPower,
        RES_CALIBRATION_FACTOR => Notification::CalibrationFactor(take_f32(body, 0, "factor")?),
        RES_CALIBRATION_POINT => Notification::CalibrationPoint(
            take_f32(body, 0, "raw")?,
            take_f32(body, 4, "kilograms")?,
        ),
        RES_TEST_MODE_CONFIG => Notification::TestMode(Box::new(TestModeConfig {
            waveform: Waveform::from_byte(
                *body
                    .first()
                    .ok_or(DecodeError::TruncatedField("waveform"))?,
            )
            .ok_or(DecodeError::TruncatedField("waveform"))?,
            amplitude_kg: take_f32(body, 1, "amplitude")?,
            offset_kg: take_f32(body, 5, "offset")?,
            frequency_hz: take_f32(body, 9, "frequency")?,
            noise_kg: take_f32(body, 13, "noise")?,
            adc_rate_hz: take_u32(body, 17, "adc rate")?,
            report_rate_hz: take_u32(body, 21, "report rate")?,
            samples_per_packet: *body
                .get(25)
                .ok_or(DecodeError::TruncatedField("per packet"))?,
        })),
        other => Notification::Other {
            code: other,
            body: body.to_vec(),
        },
    })
}

/// Build a `0x7F` write that sets one float parameter.
pub fn test_mode_float(sub: u8, value: f32) -> Vec<u8> {
    let mut out = vec![CMD_TEST_MODE, sub];
    out.extend_from_slice(&value.to_le_bytes());
    out
}

/// Build a `0x7F` write that selects a waveform.
pub fn test_mode_waveform(waveform: Waveform) -> Vec<u8> {
    vec![CMD_TEST_MODE, SUB_SET_WAVEFORM, waveform as u8]
}

/// Build a `0x7F` write with no argument (restart, query).
pub fn test_mode_bare(sub: u8) -> Vec<u8> {
    vec![CMD_TEST_MODE, sub]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Framing, decoded from bytes written by hand against the published API
    /// rather than produced by the firmware.
    #[test]
    fn decodes_a_two_sample_weight_batch() {
        let mut payload = vec![RES_WEIGHT, 16];
        payload.extend_from_slice(&12.5f32.to_le_bytes());
        payload.extend_from_slice(&6250u32.to_le_bytes());
        payload.extend_from_slice(&(-3.25f32).to_le_bytes());
        payload.extend_from_slice(&18750u32.to_le_bytes());

        let decoded = decode(&payload).expect("valid batch");
        assert_eq!(
            decoded,
            Notification::Weight(vec![
                Sample {
                    weight_kg: 12.5,
                    timestamp_us: 6250
                },
                Sample {
                    weight_kg: -3.25,
                    timestamp_us: 18750
                },
            ])
        );
    }

    #[test]
    fn decodes_a_battery_reply() {
        let mut payload = vec![RES_COMMAND, 4];
        payload.extend_from_slice(&4021u32.to_le_bytes());
        let Notification::Command(body) = decode(&payload).unwrap() else {
            panic!("expected a command reply");
        };
        assert_eq!(u32::from_le_bytes(body.try_into().unwrap()), 4021);
    }

    /// A truncated notification must be reported, not silently accepted — this
    /// is the check that would catch a packet fragmented by a small MTU.
    #[test]
    fn rejects_a_length_that_disagrees_with_the_payload() {
        assert_eq!(
            decode(&[RES_WEIGHT, 16, 0, 0]),
            Err(DecodeError::LengthMismatch {
                declared: 16,
                actual: 2
            })
        );
    }

    #[test]
    fn rejects_a_weight_batch_that_is_not_whole_samples() {
        let payload = [vec![RES_WEIGHT, 5], vec![0; 5]].concat();
        assert_eq!(decode(&payload), Err(DecodeError::RaggedWeightPayload(5)));
    }

    #[test]
    fn rejects_a_notification_with_no_header() {
        assert_eq!(decode(&[RES_WEIGHT]), Err(DecodeError::TooShort(1)));
    }

    #[test]
    fn unknown_response_codes_are_preserved_rather_than_dropped() {
        assert_eq!(
            decode(&[0x42, 1, 9]),
            Ok(Notification::Other {
                code: 0x42,
                body: vec![9]
            })
        );
    }

    /// The layout is an inference from the API's other measurements, so pin it:
    /// if the firmware's encoding drifts, this fails rather than silently
    /// decoding garbage.
    #[test]
    fn decodes_a_peak_rfd_response() {
        let mut payload = vec![RES_RFD_PEAK, 8];
        payload.extend_from_slice(&176.5f32.to_le_bytes());
        payload.extend_from_slice(&412_500u32.to_le_bytes());

        assert_eq!(
            decode(&payload).unwrap(),
            Notification::RfdPeak(176.5, 412_500)
        );
    }

    #[test]
    fn decodes_a_low_power_warning() {
        assert_eq!(decode(&[RES_LOW_POWER, 0]).unwrap(), Notification::LowPower);
    }

    #[test]
    fn waveform_selectors_round_trip() {
        for waveform in [
            Waveform::Constant,
            Waveform::Sine,
            Waveform::Ramp,
            Waveform::Step,
            Waveform::Chirp,
            Waveform::Hangboard,
            Waveform::Table,
            Waveform::CriticalForce,
        ] {
            assert_eq!(Waveform::from_byte(waveform as u8), Some(waveform));
        }
        assert_eq!(Waveform::from_byte(8), None);
    }

    #[test]
    fn control_point_writes_are_little_endian() {
        assert_eq!(
            test_mode_float(SUB_SET_FREQUENCY, 3.0),
            vec![0x7F, 0x04, 0x00, 0x00, 0x40, 0x40]
        );
        assert_eq!(
            test_mode_waveform(Waveform::CriticalForce),
            vec![0x7F, 0x01, 0x07]
        );
    }
}
