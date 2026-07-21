//! BLE advertising payload construction.
//!
//! Mirrors the firmware's advertising-data builder so its byte layout and
//! length validation can be tested on the host.
use arrayvec::ArrayVec;

/// Maximum length of a legacy advertising payload.
pub const ADV_DATA_MAX: usize = 27;
/// Maximum length of the device name that fits alongside the flags AD structure.
pub const MAX_NAME_LEN: usize = 24;

/// Build the advertising data for the given device name.
///
/// Layout: a Flags AD structure (LE General Discoverable, BR/EDR not supported)
/// followed by the Complete Local Name. Returns `Err(())` if the name is too
/// long to fit.
// Faithful to the firmware's original `Result<_, ()>` signature.
#[allow(clippy::result_unit_err)]
pub fn advertising_data(name: &[u8]) -> Result<ArrayVec<u8, ADV_DATA_MAX>, ()> {
    // BLE AD type and flag constants.
    const AD_TYPE_FLAGS: u8 = 0x01;
    const AD_TYPE_COMPLETE_LOCAL_NAME: u8 = 0x09;
    const FLAG_LE_GENERAL_DISC_MODE: u8 = 0x02;
    const FLAG_BR_EDR_NOT_SUPPORTED: u8 = 0x04;

    if name.len() > MAX_NAME_LEN {
        // Max allowed (27 - 3 bytes for the flags AD structure).
        return Err(());
    }

    let mut adv_data: ArrayVec<u8, ADV_DATA_MAX> = ArrayVec::new();

    // Flags AD structure: length = 2, type, flags.
    adv_data.push(2);
    adv_data.push(AD_TYPE_FLAGS);
    adv_data.push(FLAG_LE_GENERAL_DISC_MODE | FLAG_BR_EDR_NOT_SUPPORTED);

    // Complete Local Name AD structure: length = name.len() + 1, type, name.
    adv_data.push(name.len() as u8 + 1);
    adv_data.push(AD_TYPE_COMPLETE_LOCAL_NAME);
    adv_data.try_extend_from_slice(name).map_err(|_| ())?;

    Ok(adv_data)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_flags_then_name() {
        let data = advertising_data(b"Progressor_7125").unwrap();
        assert_eq!(&data[0..3], &[0x02, 0x01, 0x06]);
        assert_eq!(data[3], b"Progressor_7125".len() as u8 + 1);
        assert_eq!(data[4], 0x09);
        assert_eq!(&data[5..], b"Progressor_7125");
    }

    #[test]
    fn name_length_bounds() {
        // With 5 bytes of overhead (flags + name header), up to 22 bytes fit in
        // the 27-byte payload.
        assert!(advertising_data(&[b'a'; 22]).is_ok());
        // The length guard rejects names longer than 24.
        assert!(advertising_data(&[b'a'; MAX_NAME_LEN + 1]).is_err());
        // NOTE (characterizes a latent bug mirrored from the original firmware):
        // names of 23-24 bytes pass the `> 24` guard but then overflow the
        // 27-byte buffer, so they still return `Err`. The guard bound should be
        // 22, not 24; kept as-is here so Branch 1 changes no behavior.
        assert!(advertising_data(&[b'a'; 23]).is_err());
        assert!(advertising_data(&[b'a'; MAX_NAME_LEN]).is_err());
    }
}
