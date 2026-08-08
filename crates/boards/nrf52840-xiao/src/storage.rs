//! Calibration storage in the page immediately below the XIAO's factory UF2
//! bootloader.
//!
//! This used to be considerably more machinery: a RAM shadow updated
//! synchronously, a generation counter, a signal, an async task, and a barrier
//! for deep sleep to wait on. None of that was about calibration — it existed
//! because S140 arbitrates `NVMC` while it is enabled, so the only way to write
//! flash was to hand an operation to the SoftDevice and be told later whether it
//! landed. With the SoftDevice gone (see `ble.rs`), `NVMC` is the
//! application's, writes are synchronous, and the whole apparatus goes with it.
//!
//! What remains is the cost of that simplicity, stated plainly: an erase blocks
//! for roughly 85 ms. Calibration is a deliberate user action that happens
//! rarely, and the radio is unaffected — MPSL and the controller run from
//! interrupts above the executor — so the stall costs a few dropped measurement
//! samples at worst, and only if a run is in progress during a calibration.

use embassy_nrf::pac;
use embedded_storage::{ReadStorage, Storage};

/// One nRF52840 erase page, reserved immediately below the factory bootloader.
const PAGE_SIZE: usize = 4096;
const STORAGE_BASE: u32 = 0x000F_3000;

/// The calibration store writes one 16-byte, word-aligned blob.
const BLOB_SIZE: usize = 16;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashStorageError {
    OutOfBounds,
}

/// Calibration store backed directly by the reserved flash page.
///
/// A unit struct, and deliberately so: it holds no peripheral handle, which is
/// what lets the sensor drivers keep taking it by value and staying `Copy`.
#[derive(Clone, Copy, Default)]
pub struct FlashStorage;

impl FlashStorage {
    pub const SECTOR_SIZE: u32 = PAGE_SIZE as u32;

    pub const fn new() -> Self {
        Self
    }
}

impl ReadStorage for FlashStorage {
    type Error = FlashStorageError;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        if offset as usize + bytes.len() > PAGE_SIZE {
            return Err(FlashStorageError::OutOfBounds);
        }
        // Flash is memory-mapped, so a read is just a read.
        // SAFETY: the bounds check above keeps the slice inside the reserved
        // page, which is outside the application image (see `memory.x`).
        let source = unsafe {
            core::slice::from_raw_parts((STORAGE_BASE + offset) as *const u8, bytes.len())
        };
        bytes.copy_from_slice(source);
        Ok(())
    }

    fn capacity(&self) -> usize {
        PAGE_SIZE
    }
}

impl Storage for FlashStorage {
    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        if offset != 0 || bytes.len() > BLOB_SIZE {
            return Err(FlashStorageError::OutOfBounds);
        }

        let nvmc = pac::NVMC;
        nvmc.config()
            .write(|config| config.set_wen(pac::nvmc::vals::Wen::Een));
        wait_ready();
        nvmc.erasepage().write_value(STORAGE_BASE);
        wait_ready();

        nvmc.config()
            .write(|config| config.set_wen(pac::nvmc::vals::Wen::Wen));
        wait_ready();

        // Word at a time, padding the tail with the erased value so a short
        // blob leaves the rest of the word blank rather than zeroed.
        for (index, chunk) in bytes.chunks(4).enumerate() {
            let mut word = [0xFFu8; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            // SAFETY: `index` is bounded by `BLOB_SIZE / 4`, well inside the page.
            unsafe {
                core::ptr::write_volatile(
                    (STORAGE_BASE as *mut u32).add(index),
                    u32::from_le_bytes(word),
                );
            }
            wait_ready();
        }

        nvmc.config()
            .write(|config| config.set_wen(pac::nvmc::vals::Wen::Ren));
        wait_ready();
        Ok(())
    }
}

fn wait_ready() {
    while !pac::NVMC.ready().read().ready() {}
}

/// Wait until every accepted calibration change is durable.
///
/// Writes are synchronous now, so this is already true on return from
/// [`Storage::write`]. Kept because deep sleep calls it, and because the
/// guarantee it names is one the caller should keep asking for even if the
/// implementation ever goes back to being asynchronous.
pub async fn flush_pending() {}
