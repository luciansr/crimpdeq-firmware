//! Calibration storage in the page immediately below the XIAO's factory UF2
//! bootloader.
//!
//! # Why writes go through an MPSL timeslot
//!
//! An nRF52840 page erase stalls the CPU for up to ~85 ms, and a word write for
//! ~41 us. The stall is not something interrupts escape: the vector table and
//! every ISR live in the flash that is busy, so MPSL's radio and timer handlers
//! are frozen along with the executor. The controller misses its radio deadlines
//! and MPSL asserts. Calibration commands only ever arrive over a live BLE
//! connection, so a direct NVMC erase here was very likely to reset the board
//! *after* erasing the old factor and *before* writing the new one — losing the
//! calibration outright.
//!
//! [`nrf_mpsl::Flash`] exists for exactly this: it asks MPSL for a timeslot the
//! radio is not using and does the erase and write inside it.
//!
//! # Why the port stays synchronous
//!
//! The calibration code in `crimpdeq-core` is written against the synchronous
//! [`embedded_storage::Storage`], and the drivers keep their store by value. So
//! [`FlashStorage::write`] only *stages* the blob in RAM and wakes
//! [`storage_task`], which owns the timeslot flash and makes it durable. Reads
//! see the staged blob until it lands, so a save followed by a load is
//! consistent, and [`flush_pending`] — which the sleep path calls before System
//! OFF — waits for the write to finish.

use core::cell::RefCell;

use defmt::{error, info, warn};
use embassy_sync::{
    blocking_mutex::{Mutex, raw::CriticalSectionRawMutex},
    signal::Signal,
};
use embassy_time::{Duration, Instant, Timer};
use embedded_storage::{ReadStorage, Storage};

/// One nRF52840 erase page, reserved immediately below the factory bootloader.
const PAGE_SIZE: usize = 4096;
const STORAGE_BASE: u32 = 0x000F_3000;

/// The calibration store writes one 16-byte, word-aligned blob.
const BLOB_SIZE: usize = 16;

/// How long [`flush_pending`] waits for a staged write before giving up.
///
/// A timeslot is normally granted within a connection interval, and the erase
/// itself is under 100 ms. Two seconds is generous; the bound exists so a flash
/// that keeps failing cannot hold the device awake forever.
const FLUSH_TIMEOUT: Duration = Duration::from_secs(2);

/// Retries for a failed timeslot write before the staged blob is abandoned.
const WRITE_ATTEMPTS: u32 = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashStorageError {
    OutOfBounds,
}

/// A write accepted by [`FlashStorage::write`] and not yet durable.
#[derive(Clone, Copy)]
struct Staged {
    blob: [u8; BLOB_SIZE],
    /// Bumped on every staging, so the writer can tell whether the blob it just
    /// wrote is still the latest one or was replaced while it was in flight.
    generation: u32,
}

static STAGED: Mutex<CriticalSectionRawMutex, RefCell<Option<Staged>>> =
    Mutex::new(RefCell::new(None));
static GENERATION: Mutex<CriticalSectionRawMutex, RefCell<u32>> = Mutex::new(RefCell::new(0));
static WRITE_REQUESTED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Calibration store backed by the reserved flash page.
///
/// A unit struct, and deliberately so: it holds no peripheral handle, which is
/// what lets the sensor drivers keep taking it by value and staying `Copy`. The
/// peripheral lives in [`storage_task`].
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

        // A staged blob is what the page *will* hold, so it wins over what the
        // page holds now. The rest of the page is erased by the write, so it
        // reads as 0xFF.
        STAGED.lock(|staged| {
            if let Some(staged) = *staged.borrow() {
                for (index, byte) in bytes.iter_mut().enumerate() {
                    let address = offset as usize + index;
                    *byte = staged.blob.get(address).copied().unwrap_or(0xFF);
                }
            }
        });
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

        let mut blob = [0xFFu8; BLOB_SIZE];
        blob[..bytes.len()].copy_from_slice(bytes);
        let generation = GENERATION.lock(|generation| {
            let mut generation = generation.borrow_mut();
            *generation = generation.wrapping_add(1);
            *generation
        });
        STAGED.lock(|staged| *staged.borrow_mut() = Some(Staged { blob, generation }));
        WRITE_REQUESTED.signal(());
        Ok(())
    }
}

/// Make staged calibration writes durable, inside MPSL timeslots.
///
/// Owns the flash peripheral for the life of the program. Spawned by
/// [`crate::Board::init`] once MPSL is running.
#[embassy_executor::task]
pub async fn storage_task(mut flash: nrf_mpsl::Flash<'static>) -> ! {
    loop {
        WRITE_REQUESTED.wait().await;

        // Drain: a write staged while this one was in flight is picked up on
        // the next pass without waiting for another signal.
        while let Some(staged) = STAGED.lock(|staged| *staged.borrow()) {
            let mut written = false;
            for attempt in 1..=WRITE_ATTEMPTS {
                match write_blob(&mut flash, &staged.blob).await {
                    Ok(()) => {
                        written = true;
                        break;
                    }
                    Err(failure) => {
                        warn!(
                            "calibration flash write failed (attempt {}/{}): {:?}",
                            attempt,
                            WRITE_ATTEMPTS,
                            defmt::Debug2Format(&failure)
                        );
                        Timer::after(Duration::from_millis(50)).await;
                    }
                }
            }
            if written {
                info!("calibration flash write complete");
            } else {
                error!(
                    "calibration flash write abandoned; the stored calibration may be lost"
                );
            }

            // Clear only if nothing newer was staged meanwhile.
            STAGED.lock(|current| {
                let mut current = current.borrow_mut();
                if current.is_some_and(|current| current.generation == staged.generation) {
                    *current = None;
                }
            });
        }
    }
}

/// `nrf_mpsl::Flash::write` copies whole words out of its source, so the source
/// has to be word-aligned; a bare `[u8; 16]` is not guaranteed to be.
#[repr(C, align(4))]
struct WordAligned([u8; BLOB_SIZE]);

async fn write_blob(
    flash: &mut nrf_mpsl::Flash<'static>,
    blob: &[u8; BLOB_SIZE],
) -> Result<(), nrf_mpsl::FlashError> {
    let aligned = WordAligned(*blob);
    flash
        .erase(STORAGE_BASE, STORAGE_BASE + PAGE_SIZE as u32)
        .await?;
    flash.write(STORAGE_BASE, &aligned.0).await
}

/// Wait until every accepted calibration change is durable.
///
/// Called before System OFF, where RAM — and so a staged blob — is lost.
/// Bounded by [`FLUSH_TIMEOUT`] so a failing flash cannot keep the device up.
pub async fn flush_pending() {
    let deadline = Instant::now() + FLUSH_TIMEOUT;
    while STAGED.lock(|staged| staged.borrow().is_some()) {
        if Instant::now() >= deadline {
            error!("calibration flash write still pending at power-off; it will be lost");
            return;
        }
        Timer::after(Duration::from_millis(10)).await;
    }
}
