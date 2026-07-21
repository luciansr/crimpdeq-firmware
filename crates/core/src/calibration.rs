//! Load-cell calibration: the least-squares fit, the raw→weight conversion, and
//! the persisted calibration blob.
//!
//! This is the pure, hardware-agnostic part of every load-cell driver. The
//! firmware plugs its concrete flash type into [`CalibrationStore`]; host tests
//! plug in an in-memory storage. Nothing here depends on `esp-hal`, so it is
//! unit-tested with a plain `cargo test`.

use embedded_storage::Storage;

/// Magic value used to validate stored calibration data.
const CALIBRATION_STORAGE_MAGIC: u32 = 0x4344_5146;
/// Storage format version for persisted calibration data.
const CALIBRATION_STORAGE_VERSION: u32 = 1;
/// Number of bytes used to store the persisted calibration blob.
const CALIBRATION_STORAGE_SIZE: usize = 16;
/// The default calibration value, applied when flash holds no valid blob.
pub const DEFAULT_CALIBRATION_FACTOR: f32 = 0.08;

/// Errors that can occur while loading or storing calibration data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationError {
    /// The backing flash storage failed or is too small.
    Flash,
    /// The stored blob is missing, malformed, or holds an invalid factor.
    InvalidCalibration,
}

/// A calibration factor is valid if it is a non-zero, non-NaN number.
///
/// Infinities are intentionally allowed here to mirror the original firmware
/// behavior; [`fit_calibration_factor`] never produces one.
fn is_valid_calibration_factor(factor: f32) -> bool {
    !factor.is_nan() && factor != 0.0
}

/// Convert a tared raw reading to kilograms using a calibration factor.
///
/// The factor operates on grams (matching the units stored in flash); the
/// division by 1000 converts to kilograms.
pub fn raw_tared_to_kg(raw_tared: i32, factor: f32) -> f32 {
    (raw_tared as f32) * factor / 1000.0
}

/// Fit a single calibration factor to a set of `(raw_value, weight_kg)` points
/// using a least-squares line through the first valid point.
///
/// Points with a non-finite raw value or weight, or a negative weight, are
/// skipped. Returns `None` when fewer than two valid points remain or the valid
/// points are collinear in raw value (no spread to fit against).
pub fn fit_calibration_factor(points: &[(f32, f32)]) -> Option<f32> {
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
            // Calibration weights arrive in kg, while the factor operates on
            // grams before `raw_tared_to_kg` converts back to kg.
            let delta_weight = (weight - base_weight) * 1000.0;
            sum_delta_raw_weight += delta_raw * delta_weight;
            sum_delta_raw_sq += delta_raw * delta_raw;
        } else {
            base_point = Some((*raw_value, *weight));
        }
    }

    if valid_count < 2 {
        return None;
    }

    if sum_delta_raw_sq.abs() < f32::EPSILON {
        return None;
    }

    let factor = sum_delta_raw_weight / sum_delta_raw_sq;
    is_valid_calibration_factor(factor).then_some(factor)
}

fn calibration_checksum(factor_bits: u32) -> u32 {
    CALIBRATION_STORAGE_MAGIC ^ CALIBRATION_STORAGE_VERSION ^ factor_bits ^ 0xA5A5_5A5A
}

/// Encode a calibration factor into its 16-byte on-flash representation.
fn encode_blob(factor: f32) -> [u8; CALIBRATION_STORAGE_SIZE] {
    let factor_bits = factor.to_bits();
    let checksum = calibration_checksum(factor_bits);
    let mut bytes = [0u8; CALIBRATION_STORAGE_SIZE];
    bytes[0..4].copy_from_slice(&CALIBRATION_STORAGE_MAGIC.to_le_bytes());
    bytes[4..8].copy_from_slice(&CALIBRATION_STORAGE_VERSION.to_le_bytes());
    bytes[8..12].copy_from_slice(&factor_bits.to_le_bytes());
    bytes[12..16].copy_from_slice(&checksum.to_le_bytes());
    bytes
}

/// Decode a 16-byte on-flash blob back into a validated calibration factor.
fn decode_blob(bytes: &[u8; CALIBRATION_STORAGE_SIZE]) -> Result<f32, CalibrationError> {
    let magic = u32::from_le_bytes(bytes[0..4].try_into().unwrap());
    let version = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
    let factor_bits = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
    let checksum = u32::from_le_bytes(bytes[12..16].try_into().unwrap());

    if magic != CALIBRATION_STORAGE_MAGIC || version != CALIBRATION_STORAGE_VERSION {
        return Err(CalibrationError::InvalidCalibration);
    }
    if checksum != calibration_checksum(factor_bits) {
        return Err(CalibrationError::InvalidCalibration);
    }

    let factor = f32::from_bits(factor_bits);
    if !is_valid_calibration_factor(factor) {
        return Err(CalibrationError::InvalidCalibration);
    }

    Ok(factor)
}

/// Persisted calibration storage, generic over an `embedded-storage` backend.
///
/// The blob lives in the last erase sector of the backing storage; the sector
/// size is supplied at construction because `embedded-storage` does not expose
/// it. The firmware passes its flash's sector size; tests pass their own.
pub struct CalibrationStore<S> {
    storage: S,
    sector_size: u32,
}

impl<S: Storage> CalibrationStore<S> {
    /// Wrap a storage backend, reserving its last `sector_size` bytes for the blob.
    pub fn new(storage: S, sector_size: u32) -> Self {
        Self {
            storage,
            sector_size,
        }
    }

    fn offset(&self) -> Result<u32, CalibrationError> {
        let capacity = self.storage.capacity() as u32;
        if capacity < self.sector_size {
            return Err(CalibrationError::Flash);
        }
        Ok(capacity - self.sector_size)
    }

    /// Read and validate the stored calibration factor.
    ///
    /// Returns [`CalibrationError::InvalidCalibration`] when no valid blob is
    /// present (blank flash, version mismatch, bad checksum, invalid factor).
    pub fn load(&mut self) -> Result<f32, CalibrationError> {
        let offset = self.offset()?;
        let mut bytes = [0u8; CALIBRATION_STORAGE_SIZE];
        self.storage
            .read(offset, &mut bytes)
            .map_err(|_| CalibrationError::Flash)?;
        decode_blob(&bytes)
    }

    /// Like [`load`](Self::load) but returns the default factor when the stored
    /// blob is merely absent or invalid, propagating only real flash failures.
    pub fn load_or_default(&mut self) -> Result<f32, CalibrationError> {
        match self.load() {
            Ok(factor) => Ok(factor),
            Err(CalibrationError::InvalidCalibration) => Ok(DEFAULT_CALIBRATION_FACTOR),
            Err(other) => Err(other),
        }
    }

    /// Validate and persist a calibration factor.
    pub fn save(&mut self, factor: f32) -> Result<(), CalibrationError> {
        if !is_valid_calibration_factor(factor) {
            return Err(CalibrationError::InvalidCalibration);
        }
        let offset = self.offset()?;
        let bytes = encode_blob(factor);
        self.storage
            .write(offset, &bytes)
            .map_err(|_| CalibrationError::Flash)
    }
}

#[cfg(test)]
mod tests {
    use embedded_storage::{ReadStorage, Storage};

    use super::*;

    /// An in-memory, byte-addressable storage used to exercise `CalibrationStore`.
    /// Blank storage reads back `0xFF`, mirroring erased flash.
    struct MemStorage {
        data: [u8; 64],
    }

    impl MemStorage {
        fn new() -> Self {
            Self { data: [0xFF; 64] }
        }
    }

    impl ReadStorage for MemStorage {
        type Error = ();
        fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
            let start = offset as usize;
            bytes.copy_from_slice(&self.data[start..start + bytes.len()]);
            Ok(())
        }
        fn capacity(&self) -> usize {
            self.data.len()
        }
    }

    impl Storage for MemStorage {
        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
            let start = offset as usize;
            self.data[start..start + bytes.len()].copy_from_slice(bytes);
            Ok(())
        }
    }

    // The store reserves a 16-byte "sector" so the 64-byte MemStorage keeps the
    // blob in its final 16 bytes (offset 48).
    const SECTOR: u32 = 16;

    #[test]
    fn save_then_load_round_trips() {
        let mut store = CalibrationStore::new(MemStorage::new(), SECTOR);
        store.save(0.08).unwrap();
        assert_eq!(store.load().unwrap(), 0.08);
    }

    #[test]
    fn blank_storage_is_invalid_but_defaults() {
        let mut store = CalibrationStore::new(MemStorage::new(), SECTOR);
        assert_eq!(store.load(), Err(CalibrationError::InvalidCalibration));
        assert_eq!(store.load_or_default().unwrap(), DEFAULT_CALIBRATION_FACTOR);
    }

    #[test]
    fn corrupted_checksum_is_rejected() {
        let mut store = CalibrationStore::new(MemStorage::new(), SECTOR);
        store.save(0.05).unwrap();
        // Flip a bit in the stored checksum region (last 4 bytes of the blob).
        store.storage.data[60] ^= 0x01;
        assert_eq!(store.load(), Err(CalibrationError::InvalidCalibration));
    }

    #[test]
    fn version_mismatch_is_rejected() {
        let mut blob = encode_blob(0.08);
        blob[4] = 0xFF; // corrupt the version field
        assert_eq!(
            decode_blob(&blob),
            Err(CalibrationError::InvalidCalibration)
        );
    }

    #[test]
    fn save_rejects_invalid_factors() {
        let mut store = CalibrationStore::new(MemStorage::new(), SECTOR);
        assert_eq!(store.save(0.0), Err(CalibrationError::InvalidCalibration));
        assert_eq!(
            store.save(f32::NAN),
            Err(CalibrationError::InvalidCalibration)
        );
    }

    #[test]
    fn capacity_smaller_than_sector_is_a_flash_error() {
        let mut store = CalibrationStore::new(MemStorage::new(), 128);
        assert_eq!(store.load(), Err(CalibrationError::Flash));
        assert_eq!(store.save(0.08), Err(CalibrationError::Flash));
    }

    #[test]
    fn fit_recovers_a_known_slope() {
        // weight_g = 0.5 * raw  ->  factor (g per raw count) == 0.5
        let points = [(0.0, 0.0), (200.0, 0.1)]; // 0.1 kg == 100 g at raw 200
        let factor = fit_calibration_factor(&points).unwrap();
        assert!((factor - 0.5).abs() < 1e-4, "got {factor}");
    }

    #[test]
    fn fit_needs_two_valid_points() {
        assert_eq!(fit_calibration_factor(&[(1.0, 1.0)]), None);
        // Second point invalid (negative weight) -> only one valid point.
        assert_eq!(fit_calibration_factor(&[(0.0, 0.0), (100.0, -1.0)]), None);
    }

    #[test]
    fn fit_rejects_degenerate_points() {
        // Same raw value on both points: no spread to fit against.
        assert_eq!(fit_calibration_factor(&[(100.0, 0.0), (100.0, 1.0)]), None);
    }

    #[test]
    fn raw_to_kg_scales_and_converts() {
        // 1000 raw counts * 0.08 g/count = 80 g = 0.08 kg
        assert!((raw_tared_to_kg(1000, 0.08) - 0.08).abs() < 1e-6);
        assert_eq!(raw_tared_to_kg(0, 0.08), 0.0);
    }
}
