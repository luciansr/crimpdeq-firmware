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
/// The default calibration factor for a converter that names no other.
///
/// **This is not a universal constant, and treating it as one was a bug.** It is
/// grams per raw count, which depends on the converter's full-scale span, its
/// PGA gain, and the load cell's own sensitivity and capacity — so it belongs to
/// a *driver*, not to this module. 0.08 is the value fitted for the upstream
/// HX711 build at gain 64; applying it unchanged to an ADS1220 at gain 128
/// against a full bridge-excitation reference gives a plausible-looking number
/// that is wrong by a fixed multiple, with nothing to indicate it.
///
/// Each driver now names its own and passes it to [`Calibration::new`]. This
/// remains as the fallback for a driver that has not been characterised, and as
/// the value the mock uses so its inverse-calibration round trip is exact.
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
    /// What [`load_or_default`](Self::load_or_default) returns for blank flash.
    /// The driver's, not this module's — see [`DEFAULT_CALIBRATION_FACTOR`].
    default_factor: f32,
}

impl<S: Storage> CalibrationStore<S> {
    /// Wrap a storage backend, reserving its last `sector_size` bytes for the blob.
    pub fn new(storage: S, sector_size: u32, default_factor: f32) -> Self {
        Self {
            storage,
            sector_size,
            default_factor,
        }
    }

    /// The factor this store falls back to when flash holds no valid blob.
    pub fn default_factor(&self) -> f32 {
        self.default_factor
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
            Err(CalibrationError::InvalidCalibration) => Ok(self.default_factor),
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

/// In-memory calibration state shared by every load-cell driver: the persisted
/// factor, the live tare offset, and the flash-backed store behind them.
///
/// Drivers keep one of these and route all calibration through it, so the fit,
/// the raw→kg conversion and the persistence live in exactly one place.
pub struct Calibration<S> {
    store: CalibrationStore<S>,
    factor: f32,
    tare: i32,
    uncalibrated: bool,
}

impl<S: Storage> Calibration<S> {
    /// Build calibration state, loading the persisted factor (or the default).
    ///
    /// `default_factor` is the driver's, because grams per raw count is a
    /// property of the converter and the cell in front of it. See
    /// [`DEFAULT_CALIBRATION_FACTOR`].
    pub fn new(storage: S, sector_size: u32, default_factor: f32) -> Self {
        let mut store = CalibrationStore::new(storage, sector_size, default_factor);
        let stored = store.load();
        let uncalibrated = matches!(stored, Err(CalibrationError::InvalidCalibration));
        let factor = stored.unwrap_or(default_factor);
        Self {
            store,
            factor,
            tare: 0,
            uncalibrated,
        }
    }

    /// Whether this device booted onto its driver's default factor.
    ///
    /// True means flash held no valid blob, so reported kilograms are a guess
    /// derived from an assumed cell rather than a measurement of *this* one. It
    /// is worth saying out loud at startup: an uncalibrated device reports
    /// numbers that look entirely reasonable and are simply wrong by a fixed
    /// multiple, which is not a failure any downstream check can see.
    pub fn is_uncalibrated(&self) -> bool {
        self.uncalibrated
    }

    /// The calibration factor currently held in memory.
    pub fn factor(&self) -> f32 {
        self.factor
    }

    /// Set the tare offset (a raw, untared reading taken with no load).
    pub fn set_tare(&mut self, tare: i32) {
        self.tare = tare;
    }

    /// The current tare offset.
    pub fn tare(&self) -> i32 {
        self.tare
    }

    /// Convert an untared raw reading to kilograms using the tare and factor.
    pub fn to_kg(&self, raw: i32) -> f32 {
        raw_tared_to_kg(raw - self.tare, self.factor)
    }

    /// Validate, persist and adopt a new calibration factor.
    pub fn update_factor(&mut self, factor: f32) -> Result<(), CalibrationError> {
        self.store.save(factor)?;
        self.factor = factor;
        self.uncalibrated = false;
        Ok(())
    }

    /// Persist and adopt this driver's default calibration factor.
    pub fn reset_to_default(&mut self) -> Result<(), CalibrationError> {
        let default_factor = self.store.default_factor();
        self.store.save(default_factor)?;
        self.factor = default_factor;
        // The factor is now the default, and persisted — which is still not a
        // measurement of this cell, so the device is uncalibrated again.
        self.uncalibrated = true;
        Ok(())
    }

    /// Read the persisted factor from flash, falling back to the default.
    pub fn stored_factor(&mut self) -> Result<f32, CalibrationError> {
        self.store.load_or_default()
    }

    /// Fit a factor to `(raw, weight_kg)` points, then persist and adopt it.
    ///
    /// Returns the applied factor, or [`CalibrationError::InvalidCalibration`]
    /// if no valid factor could be fit.
    pub fn apply_points(&mut self, points: &[(f32, f32)]) -> Result<f32, CalibrationError> {
        let factor = fit_calibration_factor(points).ok_or(CalibrationError::InvalidCalibration)?;
        self.update_factor(factor)?;
        Ok(factor)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_util::MemStorage;

    const SECTOR: u32 = MemStorage::SECTOR;

    #[test]
    fn save_then_load_round_trips() {
        let mut store =
            CalibrationStore::new(MemStorage::new(), SECTOR, DEFAULT_CALIBRATION_FACTOR);
        store.save(0.08).unwrap();
        assert_eq!(store.load().unwrap(), 0.08);
    }

    #[test]
    fn blank_storage_is_invalid_but_defaults() {
        let mut store =
            CalibrationStore::new(MemStorage::new(), SECTOR, DEFAULT_CALIBRATION_FACTOR);
        assert_eq!(store.load(), Err(CalibrationError::InvalidCalibration));
        assert_eq!(store.load_or_default().unwrap(), DEFAULT_CALIBRATION_FACTOR);
    }

    #[test]
    fn corrupted_checksum_is_rejected() {
        // Flip a bit in the checksum region (last 4 bytes of the blob).
        let mut blob = encode_blob(0.05);
        blob[12] ^= 0x01;
        assert_eq!(
            decode_blob(&blob),
            Err(CalibrationError::InvalidCalibration)
        );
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
        let mut store =
            CalibrationStore::new(MemStorage::new(), SECTOR, DEFAULT_CALIBRATION_FACTOR);
        assert_eq!(store.save(0.0), Err(CalibrationError::InvalidCalibration));
        assert_eq!(
            store.save(f32::NAN),
            Err(CalibrationError::InvalidCalibration)
        );
    }

    #[test]
    fn capacity_smaller_than_sector_is_a_flash_error() {
        let mut store = CalibrationStore::new(MemStorage::new(), 128, DEFAULT_CALIBRATION_FACTOR);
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

    #[test]
    fn calibration_applies_tare_before_scaling() {
        let mut cal = Calibration::new(MemStorage::new(), SECTOR, DEFAULT_CALIBRATION_FACTOR);
        cal.set_tare(500);
        // (1500 - 500) counts * 0.08 g = 80 g = 0.08 kg
        assert!((cal.to_kg(1500) - 0.08).abs() < 1e-6);
        // A reading at the tare point weighs nothing.
        assert_eq!(cal.to_kg(500), 0.0);
    }

    #[test]
    fn calibration_persists_and_reloads_the_factor() {
        let mut cal = Calibration::new(MemStorage::new(), SECTOR, DEFAULT_CALIBRATION_FACTOR);
        assert_eq!(cal.factor(), DEFAULT_CALIBRATION_FACTOR); // blank flash -> default
        cal.update_factor(0.05).unwrap();
        assert_eq!(cal.factor(), 0.05);
        assert_eq!(cal.stored_factor().unwrap(), 0.05);
        cal.reset_to_default().unwrap();
        assert_eq!(cal.factor(), DEFAULT_CALIBRATION_FACTOR);
    }

    #[test]
    fn calibration_apply_points_fits_and_stores() {
        let mut cal = Calibration::new(MemStorage::new(), SECTOR, DEFAULT_CALIBRATION_FACTOR);
        let factor = cal.apply_points(&[(0.0, 0.0), (200.0, 0.1)]).unwrap();
        assert!((factor - 0.5).abs() < 1e-4);
        assert_eq!(cal.factor(), factor);
        // Too few valid points -> rejected, factor unchanged.
        assert_eq!(
            cal.apply_points(&[(1.0, 1.0)]),
            Err(CalibrationError::InvalidCalibration)
        );
        assert_eq!(cal.factor(), factor);
    }
}
