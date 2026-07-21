//! Load-cell calibration handling.
//!
//! Mirrors the firmware's calibration logic, but the flash-backed store is
//! generic over [`embedded_storage::Storage`] (esp `FlashStorage` implements it;
//! tests use an in-memory fake) and the pure math/serialization is exposed as
//! free functions so it can be unit-tested.
//!
//! Weight is `raw_tared * calibration_factor / 1000.0` kilograms, so the factor
//! maps raw ADC counts to grams. The persisted 16-byte blob is byte-compatible
//! with the original HX711-only firmware.
use embedded_storage::Storage;

/// Magic value the original HX711 firmware used to tag stored calibration.
pub const HX711_STORAGE_MAGIC: u32 = 0x4344_5146;

/// Storage format version for persisted calibration data.
const CALIBRATION_STORAGE_VERSION: u32 = 1;
/// Number of bytes used to store the persisted calibration blob.
pub const CALIBRATION_STORAGE_SIZE: usize = 16;
/// Constant mixed into the checksum to detect corrupted/blank flash.
const CHECKSUM_SALT: u32 = 0xA5A5_5A5A;

/// Errors that can occur while reading or writing calibration data.
#[derive(Debug, PartialEq, Eq)]
pub enum CalibrationError {
    /// Storage read/write error.
    Flash,
    /// The calibration value is missing, corrupt or out of range.
    Invalid,
}

/// A calibration factor is valid when it is not NaN and non-zero.
///
/// Matches the original firmware exactly (note: infinities pass this check).
pub fn is_valid_factor(factor: f32) -> bool {
    !factor.is_nan() && factor != 0.0
}

/// Checksum tying a stored factor to its magic and version.
fn checksum(magic: u32, factor_bits: u32) -> u32 {
    magic ^ CALIBRATION_STORAGE_VERSION ^ factor_bits ^ CHECKSUM_SALT
}

/// Encode a calibration factor into its 16-byte persisted blob.
pub fn encode_blob(magic: u32, factor: f32) -> [u8; CALIBRATION_STORAGE_SIZE] {
    let factor_bits = factor.to_bits();
    let mut bytes = [0u8; CALIBRATION_STORAGE_SIZE];
    bytes[0..4].copy_from_slice(&magic.to_le_bytes());
    bytes[4..8].copy_from_slice(&CALIBRATION_STORAGE_VERSION.to_le_bytes());
    bytes[8..12].copy_from_slice(&factor_bits.to_le_bytes());
    bytes[12..16].copy_from_slice(&checksum(magic, factor_bits).to_le_bytes());
    bytes
}

/// Decode and validate a persisted blob, returning the factor if it is valid
/// and tagged with the expected `magic`.
pub fn decode_blob(magic: u32, bytes: &[u8; CALIBRATION_STORAGE_SIZE]) -> Option<f32> {
    let stored_magic = u32::from_le_bytes(bytes[0..4].try_into().unwrap());
    let version = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
    let factor_bits = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
    let stored_checksum = u32::from_le_bytes(bytes[12..16].try_into().unwrap());

    if stored_magic != magic || version != CALIBRATION_STORAGE_VERSION {
        return None;
    }
    if stored_checksum != checksum(magic, factor_bits) {
        return None;
    }
    let factor = f32::from_bits(factor_bits);
    if !is_valid_factor(factor) {
        return None;
    }
    Some(factor)
}

/// Fit a best-fit calibration factor (raw counts -> grams) from
/// `(raw_value, weight_kg)` reference points using a least-squares slope.
///
/// Returns `None` if fewer than two valid points remain or they are collinear
/// in raw value. The offset cancels because the factor is later applied to
/// tared readings.
pub fn fit_scale_factor(points: &[(f32, f32)]) -> Option<f32> {
    if points.len() < 2 {
        return None;
    }

    let mut valid_count = 0usize;
    let mut base_point: Option<(f32, f32)> = None;
    let mut sum_delta_raw_weight = 0.0f32;
    let mut sum_delta_raw_sq = 0.0f32;

    for (raw_value, weight) in points {
        if !raw_value.is_finite() || !weight.is_finite() || *weight < 0.0 {
            continue;
        }
        valid_count += 1;
        if let Some((base_raw, base_weight)) = base_point {
            let delta_raw = raw_value - base_raw;
            // Reference weights are kg; the factor operates on grams.
            let delta_weight = (weight - base_weight) * 1000.0;
            sum_delta_raw_weight += delta_raw * delta_weight;
            sum_delta_raw_sq += delta_raw * delta_raw;
        } else {
            base_point = Some((*raw_value, *weight));
        }
    }

    if valid_count < 2 || sum_delta_raw_sq.abs() < f32::EPSILON {
        return None;
    }
    Some(sum_delta_raw_weight / sum_delta_raw_sq)
}

/// Owns the calibration factor and its persistence in a flash-like store.
pub struct CalibrationStore<S> {
    storage: S,
    offset: u32,
    factor: f32,
    default_factor: f32,
    magic: u32,
}

impl<S> CalibrationStore<S>
where
    S: Storage,
{
    /// Create a store at `offset`, loading the persisted factor or the default.
    pub fn new(storage: S, offset: u32, default_factor: f32, magic: u32) -> Self {
        let mut store = Self {
            storage,
            offset,
            factor: default_factor,
            default_factor,
            magic,
        };
        store.factor = store.stored_or_default().unwrap_or(default_factor);
        store
    }

    /// The currently active calibration factor.
    pub fn factor(&self) -> f32 {
        self.factor
    }

    /// The factory default calibration factor.
    pub fn default_factor(&self) -> f32 {
        self.default_factor
    }

    /// Convert a tared raw reading to kilograms.
    pub fn calibrated(&self, raw_tared: i32) -> f32 {
        (raw_tared as f32) * self.factor / 1000.0
    }

    /// Read and validate the persisted calibration factor.
    fn read_from_flash(&mut self) -> Result<f32, CalibrationError> {
        let mut bytes = [0u8; CALIBRATION_STORAGE_SIZE];
        self.storage
            .read(self.offset, &mut bytes)
            .map_err(|_| CalibrationError::Flash)?;
        decode_blob(self.magic, &bytes).ok_or(CalibrationError::Invalid)
    }

    /// Persist a calibration factor to flash.
    fn write_to_flash(&mut self, factor: f32) -> Result<(), CalibrationError> {
        if !is_valid_factor(factor) {
            return Err(CalibrationError::Invalid);
        }
        let bytes = encode_blob(self.magic, factor);
        self.storage
            .write(self.offset, &bytes)
            .map_err(|_| CalibrationError::Flash)
    }

    /// Return the stored factor, or the default when none is valid.
    ///
    /// Only a genuine storage error propagates; a missing/invalid blob resolves
    /// to the default so the device is always usable.
    pub fn stored_or_default(&mut self) -> Result<f32, CalibrationError> {
        match self.read_from_flash() {
            Ok(factor) => Ok(factor),
            Err(CalibrationError::Invalid) => Ok(self.default_factor),
            Err(e) => Err(e),
        }
    }

    /// Update the active calibration factor and persist it.
    pub fn update(&mut self, factor: f32) -> Result<(), CalibrationError> {
        if !is_valid_factor(factor) {
            return Err(CalibrationError::Invalid);
        }
        self.write_to_flash(factor)?;
        self.factor = factor;
        Ok(())
    }

    /// Restore and persist the factory default calibration factor.
    pub fn reset_to_default(&mut self) -> Result<(), CalibrationError> {
        self.write_to_flash(self.default_factor)?;
        self.factor = self.default_factor;
        Ok(())
    }

    /// Fit and apply a best-fit factor from `(raw_value, weight_kg)` points.
    ///
    /// Returns `true` if a valid factor was fitted and persisted.
    pub fn apply_multi_point(&mut self, points: &[(f32, f32)]) -> bool {
        match fit_scale_factor(points) {
            Some(scale) => self.update(scale).is_ok(),
            None => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use embedded_storage::ReadStorage;

    use super::*;

    /// Minimal in-memory `embedded_storage::Storage` for tests.
    struct FakeFlash {
        data: std::vec::Vec<u8>,
    }

    impl FakeFlash {
        fn new(size: usize) -> Self {
            Self {
                // Blank flash reads as 0xFF.
                data: std::vec![0xFF; size],
            }
        }
    }

    impl ReadStorage for FakeFlash {
        type Error = ();
        fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), ()> {
            let start = offset as usize;
            bytes.copy_from_slice(&self.data[start..start + bytes.len()]);
            Ok(())
        }
        fn capacity(&self) -> usize {
            self.data.len()
        }
    }

    impl Storage for FakeFlash {
        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), ()> {
            let start = offset as usize;
            self.data[start..start + bytes.len()].copy_from_slice(bytes);
            Ok(())
        }
    }

    const MAGIC: u32 = HX711_STORAGE_MAGIC;
    const OFFSET: u32 = 0;

    #[test]
    fn blob_round_trips() {
        let blob = encode_blob(MAGIC, 0.08);
        assert_eq!(decode_blob(MAGIC, &blob), Some(0.08));
    }

    #[test]
    fn blob_rejects_wrong_magic() {
        let blob = encode_blob(MAGIC, 0.08);
        assert_eq!(decode_blob(0xDEAD_BEEF, &blob), None);
    }

    #[test]
    fn blob_rejects_corrupted_checksum() {
        let mut blob = encode_blob(MAGIC, 0.08);
        blob[12] ^= 0xFF;
        assert_eq!(decode_blob(MAGIC, &blob), None);
    }

    #[test]
    fn blob_rejects_invalid_factor() {
        let nan = encode_blob(MAGIC, f32::NAN);
        assert_eq!(decode_blob(MAGIC, &nan), None);
        let zero = encode_blob(MAGIC, 0.0);
        assert_eq!(decode_blob(MAGIC, &zero), None);
    }

    #[test]
    fn fit_two_points() {
        let scale = fit_scale_factor(&[(0.0, 0.0), (1000.0, 5.0)]).unwrap();
        assert!((scale - 5.0).abs() < 1e-3);
    }

    #[test]
    fn fit_rejects_degenerate_and_sparse() {
        // Only one point.
        assert_eq!(fit_scale_factor(&[(0.0, 0.0)]), None);
        // Two points at the same raw value.
        assert_eq!(fit_scale_factor(&[(10.0, 0.0), (10.0, 5.0)]), None);
        // Invalid points leave fewer than two valid ones.
        assert_eq!(
            fit_scale_factor(&[(f32::NAN, 1.0), (1.0, -1.0), (2.0, 3.0)]),
            None
        );
    }

    #[test]
    fn store_defaults_when_blank_then_persists() {
        let flash = FakeFlash::new(256);
        let mut store = CalibrationStore::new(flash, OFFSET, 0.08, MAGIC);
        assert_eq!(store.factor(), 0.08);

        store.update(0.05).unwrap();
        assert_eq!(store.factor(), 0.05);
        // Round-trips through storage.
        assert_eq!(store.stored_or_default().unwrap(), 0.05);

        store.reset_to_default().unwrap();
        assert_eq!(store.factor(), 0.08);
    }

    #[test]
    fn store_ignores_blob_from_a_different_sensor() {
        let mut flash = FakeFlash::new(256);
        // Pre-load a blob written by a different sensor magic.
        let other = encode_blob(0x1234_5678, 0.5);
        flash.write(OFFSET, &other).unwrap();
        let store = CalibrationStore::new(flash, OFFSET, 0.08, MAGIC);
        assert_eq!(store.factor(), 0.08);
    }

    #[test]
    fn apply_multi_point_persists_fit() {
        let flash = FakeFlash::new(256);
        let mut store = CalibrationStore::new(flash, OFFSET, 0.08, MAGIC);
        assert!(store.apply_multi_point(&[(0.0, 0.0), (1000.0, 5.0)]));
        assert!((store.factor() - 5.0).abs() < 1e-3);
        // 1000 tared counts -> 5 kg.
        assert!((store.calibrated(1000) - 5.0).abs() < 1e-3);
    }
}
