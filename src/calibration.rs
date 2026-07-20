//! Shared load-cell calibration handling.
//!
//! Every supported ADC (HX711, NAU7802, ADS1220) reports a raw, tared integer
//! reading that is converted to kilograms with a single linear factor:
//!
//! ```text
//! weight_kg = raw_tared * calibration_factor / 1000.0
//! ```
//!
//! The `calibration_factor` therefore maps raw ADC counts to grams. This module
//! owns everything sensor-agnostic about calibration: computing the best-fit
//! factor from user-provided reference points and persisting it to flash. Each
//! sensor backend embeds a [`CalibrationStore`] and delegates to it.
//!
//! The persisted blob is intentionally byte-compatible with the original
//! HX711-only firmware so devices keep their stored calibration across an
//! upgrade. A per-sensor [`magic`](CalibrationStore) value keeps a factor
//! written by one sensor backend from being accepted by another after
//! reflashing a different build onto the same board.
use defmt::{debug, error, info};
use embedded_storage::{ReadStorage, Storage};
use esp_storage::FlashStorage;

/// Magic value the original HX711 firmware used to tag stored calibration.
///
/// Reused verbatim for the HX711 backend so existing devices keep their
/// calibration after upgrading.
pub const HX711_STORAGE_MAGIC: u32 = 0x4344_5146;
/// Magic value tagging NAU7802 calibration blobs.
pub const NAU7802_STORAGE_MAGIC: u32 = 0x4344_4E38;
/// Magic value tagging ADS1220 calibration blobs.
pub const ADS1220_STORAGE_MAGIC: u32 = 0x4344_4132;

/// Storage format version for persisted calibration data.
const CALIBRATION_STORAGE_VERSION: u32 = 1;
/// Number of bytes used to store the persisted calibration blob.
const CALIBRATION_STORAGE_SIZE: usize = 16;
/// Constant mixed into the checksum to detect corrupted/blank flash.
const CHECKSUM_SALT: u32 = 0xA5A5_5A5A;

/// Errors that can occur while reading or writing calibration data.
#[derive(Debug)]
pub enum CalibrationError {
    /// Flash storage read/write error.
    Flash,
    /// The calibration value is missing, corrupt or out of range.
    Invalid,
}

/// Owns the calibration factor and its persistence in flash.
pub struct CalibrationStore {
    /// Flash storage backing the persisted calibration factor.
    flash: FlashStorage<'static>,
    /// Currently active calibration factor (raw counts -> grams).
    factor: f32,
    /// Factory default factor to fall back to when nothing valid is stored.
    default_factor: f32,
    /// Magic value identifying which sensor backend owns the stored blob.
    magic: u32,
}

impl CalibrationStore {
    /// Create a store, loading the persisted factor or falling back to default.
    pub fn new(flash: FlashStorage<'static>, default_factor: f32, magic: u32) -> Self {
        let mut store = Self {
            flash,
            factor: default_factor,
            default_factor,
            magic,
        };
        store.factor = store.stored_or_default().unwrap_or(default_factor);
        store
    }

    /// A calibration factor is valid when finite and non-zero.
    pub fn is_valid_factor(factor: f32) -> bool {
        factor.is_finite() && factor != 0.0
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

    /// Flash offset of the calibration blob (last sector of the chip).
    fn storage_offset(&self) -> Result<u32, CalibrationError> {
        let capacity = self.flash.capacity();
        let sector_size = FlashStorage::SECTOR_SIZE as usize;
        if capacity < sector_size {
            error!("Flash capacity too small for calibration storage");
            return Err(CalibrationError::Flash);
        }
        Ok((capacity - sector_size) as u32)
    }

    /// Checksum tying the stored factor to its magic and version.
    fn checksum(&self, factor_bits: u32) -> u32 {
        self.magic ^ CALIBRATION_STORAGE_VERSION ^ factor_bits ^ CHECKSUM_SALT
    }

    /// Read and validate the persisted calibration factor.
    fn read_from_flash(&mut self) -> Result<f32, CalibrationError> {
        let mut bytes = [0u8; CALIBRATION_STORAGE_SIZE];
        let offset = self.storage_offset()?;

        self.flash.read(offset, &mut bytes).map_err(|_| {
            error!("Failed to read calibration factor from flash");
            CalibrationError::Flash
        })?;

        let magic = u32::from_le_bytes(bytes[0..4].try_into().unwrap());
        let version = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
        let factor_bits = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
        let checksum = u32::from_le_bytes(bytes[12..16].try_into().unwrap());

        if magic != self.magic || version != CALIBRATION_STORAGE_VERSION {
            info!("Calibration storage missing or for a different sensor");
            return Err(CalibrationError::Invalid);
        }

        if checksum != self.checksum(factor_bits) {
            error!("Calibration storage checksum mismatch");
            return Err(CalibrationError::Invalid);
        }

        let factor = f32::from_bits(factor_bits);
        if !Self::is_valid_factor(factor) {
            info!("Invalid calibration factor read from flash");
            return Err(CalibrationError::Invalid);
        }

        Ok(factor)
    }

    /// Persist a calibration factor to flash.
    fn write_to_flash(&mut self, factor: f32) -> Result<(), CalibrationError> {
        if !Self::is_valid_factor(factor) {
            return Err(CalibrationError::Invalid);
        }

        let factor_bits = factor.to_bits();
        let checksum = self.checksum(factor_bits);
        let mut bytes = [0u8; CALIBRATION_STORAGE_SIZE];
        bytes[0..4].copy_from_slice(&self.magic.to_le_bytes());
        bytes[4..8].copy_from_slice(&CALIBRATION_STORAGE_VERSION.to_le_bytes());
        bytes[8..12].copy_from_slice(&factor_bits.to_le_bytes());
        bytes[12..16].copy_from_slice(&checksum.to_le_bytes());

        let offset = self.storage_offset()?;
        self.flash.write(offset, &bytes).map_err(|_| {
            error!("Failed to write calibration factor to flash");
            CalibrationError::Flash
        })?;

        Ok(())
    }

    /// Return the stored factor, or the default when none is valid.
    ///
    /// Only a genuine flash error propagates; a missing/invalid blob resolves
    /// to the default so the device is always usable.
    pub fn stored_or_default(&mut self) -> Result<f32, CalibrationError> {
        match self.read_from_flash() {
            Ok(factor) => {
                info!("Calibration factor read from flash: {:?}", factor);
                Ok(factor)
            }
            Err(CalibrationError::Invalid) => {
                info!("Using default calibration factor");
                Ok(self.default_factor)
            }
            Err(e) => Err(e),
        }
    }

    /// Update the active calibration factor and persist it.
    pub fn update(&mut self, factor: f32) -> Result<(), CalibrationError> {
        if !Self::is_valid_factor(factor) {
            error!("Invalid calibration factor: {}", factor);
            return Err(CalibrationError::Invalid);
        }
        info!("Updating calibration factor: {}", factor);
        self.write_to_flash(factor)?;
        self.factor = factor;
        Ok(())
    }

    /// Restore and persist the factory default calibration factor.
    pub fn reset_to_default(&mut self) -> Result<(), CalibrationError> {
        debug!("Restoring default calibration factor");
        self.write_to_flash(self.default_factor)?;
        self.factor = self.default_factor;
        Ok(())
    }

    /// Fit and apply a best-fit calibration factor from reference points.
    ///
    /// Each point is a `(raw_value, weight_kg)` pair. A least-squares slope is
    /// fitted through the points (the offset cancels because [`calibrated`] is
    /// applied to tared readings). Returns `true` if a valid factor was applied.
    ///
    /// [`calibrated`]: CalibrationStore::calibrated
    pub fn apply_multi_point(&mut self, points: &[(f32, f32)]) -> bool {
        if points.len() < 2 {
            error!("Calibration requires at least two points");
            return false;
        }

        let mut valid_count = 0usize;
        let mut base_point: Option<(f32, f32)> = None;
        let mut sum_delta_raw_weight = 0.0;
        let mut sum_delta_raw_sq = 0.0;

        for (raw_value, weight) in points {
            if !raw_value.is_finite() || !weight.is_finite() || *weight < 0.0 {
                error!(
                    "Skipping invalid calibration point raw={}, weight={}",
                    raw_value, weight
                );
                continue;
            }

            valid_count += 1;
            if let Some((base_raw, base_weight)) = base_point {
                let delta_raw = raw_value - base_raw;
                // Reference weights are in kg while the factor operates on grams
                // (calibrated() divides by 1000 to convert back to kg).
                let delta_weight = (weight - base_weight) * 1000.0;
                sum_delta_raw_weight += delta_raw * delta_weight;
                sum_delta_raw_sq += delta_raw * delta_raw;
            } else {
                base_point = Some((*raw_value, *weight));
            }
        }

        if valid_count < 2 {
            error!("Calibration requires at least two valid points");
            return false;
        }

        if sum_delta_raw_sq.abs() < f32::EPSILON {
            error!("Invalid calibration - points are too close together");
            return false;
        }

        let scale_factor = sum_delta_raw_weight / sum_delta_raw_sq;
        match self.update(scale_factor) {
            Ok(_) => {
                info!(
                    "Calibration factor successfully applied: {:?}",
                    scale_factor
                );
                true
            }
            Err(e) => {
                error!(
                    "Failed to apply calibration factor: {:?}",
                    defmt::Debug2Format(&e)
                );
                false
            }
        }
    }
}
