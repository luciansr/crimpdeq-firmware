//! Read the firmware's boot journal out of the bootloader's UF2 volume.
//!
//! ```text
//! cargo run -p crimpdeq-hil --bin journal
//! ```
//!
//! The board must be in the factory bootloader, which is where it parks itself
//! when it cannot boot — so this works precisely when nothing else does. The
//! bootloader publishes flash back to the host as `CURRENT.UF2` on a mass
//! storage volume; the firmware reserves the last page that file covers and
//! writes the previous boot's outcome there before the SoftDevice takes NVMC
//! away. See `crates/firmware/src/usb_diag.rs`.

use std::{path::PathBuf, process::ExitCode};

/// Reserved journal page, matching `usb_diag::journal::PAGE`.
const JOURNAL_PAGE: u32 = 0x000E_9000;
/// "JRNL".
const MAGIC: u32 = 0x4A52_4E4C;
/// UF2 block magic, first word of every 512-byte block.
const UF2_MAGIC_START: u32 = 0x0A32_4655;

fn main() -> ExitCode {
    let path = match std::env::args().nth(1) {
        Some(path) => PathBuf::from(path),
        None => match find_uf2_volume() {
            Some(path) => path,
            None => {
                eprintln!(
                    "journal: no UF2 volume found.\n  \
                     The board must be in the factory bootloader — it parks itself there when \
                     it cannot boot,\n  or double-tap reset. Look for a drive named XIAO-SENSE \
                     containing CURRENT.UF2.\n  \
                     You can also pass a path to a saved CURRENT.UF2."
                );
                return ExitCode::FAILURE;
            }
        },
    };

    println!("journal: reading {}", path.display());
    let data = match std::fs::read(&path) {
        Ok(data) => data,
        Err(error) => {
            eprintln!("journal: cannot read {}: {error}", path.display());
            return ExitCode::FAILURE;
        }
    };

    let Some(page) = extract_page(&data, JOURNAL_PAGE) else {
        eprintln!(
            "journal: {JOURNAL_PAGE:#07x} is not covered by this UF2 image ({} blocks)",
            data.len() / 512
        );
        return ExitCode::FAILURE;
    };

    report(&page);
    ExitCode::SUCCESS
}

/// Find a mounted volume that looks like the nRF52 UF2 bootloader.
fn find_uf2_volume() -> Option<PathBuf> {
    // Windows drive letters, then the usual Linux/macOS mount points. Matching
    // on the presence of CURRENT.UF2 rather than the volume label keeps this
    // working across board variants.
    let mut candidates: Vec<PathBuf> = ('D'..='Z')
        .map(|l| PathBuf::from(format!("{l}:\\")))
        .collect();
    for root in ["/media", "/run/media", "/Volumes"] {
        if let Ok(entries) = std::fs::read_dir(root) {
            candidates.extend(entries.flatten().map(|entry| entry.path()));
        }
    }
    candidates
        .into_iter()
        .map(|root| root.join("CURRENT.UF2"))
        .find(|path| path.exists())
}

/// Pull the 4 KiB page starting at `address` out of a UF2 image.
fn extract_page(data: &[u8], address: u32) -> Option<Vec<u8>> {
    let mut page = vec![0xFFu8; 4096];
    let mut found = false;
    for block in data.chunks_exact(512) {
        let word = |index: usize| {
            u32::from_le_bytes([
                block[index * 4],
                block[index * 4 + 1],
                block[index * 4 + 2],
                block[index * 4 + 3],
            ])
        };
        if word(0) != UF2_MAGIC_START {
            continue;
        }
        let target = word(3);
        let size = word(4).min(476) as usize;
        if target >= address && target < address + 4096 {
            let offset = (target - address) as usize;
            page[offset..offset + size].copy_from_slice(&block[32..32 + size]);
            found = true;
        }
    }
    found.then_some(page)
}

fn report(page: &[u8]) {
    let word = |index: usize| {
        u32::from_le_bytes([
            page[index * 4],
            page[index * 4 + 1],
            page[index * 4 + 2],
            page[index * 4 + 3],
        ])
    };

    if word(0) != MAGIC {
        println!("journal: page is empty (0x{:08x}).", word(0));
        println!(
            "  The firmware never reached the journal write, which happens very early — before \
             the\n  SoftDevice, right after the HAL comes up. Either this image predates the \
             journal, or\n  it is failing inside embassy_nrf::init or before main."
        );
        return;
    }

    let reason = word(1);
    let stage = word(2);
    let boot_state = word(3);
    let has_panic = word(4) != 0;
    let length = word(5) as usize;

    println!("--- boot journal ---");
    println!("previous reset : {}", describe_reason(reason));
    println!("previous stage : {stage} ({})", describe_stage(stage));
    println!(
        "boot state     : {}",
        match boot_state {
            0xB007_0001 => "IN PROGRESS — that boot never finished initializing",
            0xB007_0002 => "complete",
            other => return println!("boot state     : unknown ({other:#010x})"),
        }
    );

    if has_panic && length > 0 {
        let bytes = &page[32..(32 + length).min(page.len())];
        println!("panic / fault  : {}", String::from_utf8_lossy(bytes));
    } else {
        println!("panic / fault  : none recorded");
    }
}

fn describe_reason(bits: u32) -> &'static str {
    if bits & 0b0_0010 != 0 {
        "watchdog — the board stopped executing"
    } else if bits & 0b0_1000 != 0 {
        "CPU lockup"
    } else if bits & 0b0_0001 != 0 {
        "reset pin"
    } else if bits & 0b0_0100 != 0 {
        "software reset (panic handler, fault handler, or DFU entry)"
    } else if bits & 0b1_0000 != 0 {
        "wake from System OFF"
    } else {
        "power-on"
    }
}

/// Mirrors `usb_diag::Stage`.
fn describe_stage(stage: u32) -> &'static str {
    match stage {
        0 => "before the HAL was initialized",
        1 => "in embassy_nrf::init (clocks, GPIO, time driver)",
        2 => "resolving the device identity",
        3 => "after starting USB, before enabling the SoftDevice",
        4 => "inside Softdevice::enable",
        5 => "registering the GATT server",
        6 => "initializing the sensor and battery ADC",
        7 => "starting tasks and advertising",
        8 => "running normally",
        _ => "unknown",
    }
}
