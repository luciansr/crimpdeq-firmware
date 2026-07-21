//! Test-only helpers shared across the core unit tests.

use embedded_storage::{ReadStorage, Storage};

/// A small in-memory, byte-addressable storage. Blank storage reads back
/// `0xFF`, mirroring erased flash, so calibration loads fall through to the
/// default until something is written.
pub struct MemStorage {
    data: [u8; 64],
}

impl MemStorage {
    /// A 64-byte erased storage.
    pub fn new() -> Self {
        Self { data: [0xFF; 64] }
    }

    /// Sector size to reserve for the calibration blob so it lands in the final
    /// 16 bytes of the 64-byte backing store.
    pub const SECTOR: u32 = 16;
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
