//! Build, package and upload firmware over USB DFU, with no button presses.
//!
//! ```text
//! cargo run -p crimpdeq-hil --bin flash
//! cargo run -p crimpdeq-hil --bin flash -- --features board-xiao-nrf52840,test-mode,status-led,usb-diag
//! cargo run -p crimpdeq-hil --bin flash -- --no-monitor
//! ```
//!
//! The XIAO's factory bootloader is reached by setting `POWER.GPREGRET` to
//! `0x57` and resetting, which the running firmware does for itself when the
//! host opens its console at 1200 baud. So the sequence is: touch the console,
//! wait for the bootloader to enumerate as a *new* port, upload, wait for the
//! application's console to come back, then stream it.
//!
//! Two things make that hold up in practice rather than only on a good day.
//! The bootloader is found by "which port appeared", never by number — it does
//! not keep the application's COM number on Windows. And a board that panicked
//! or hung comes back in the firmware's console-only safe mode, which still
//! honours the touch; that is the case where a reset button would otherwise be
//! the only way in.
//!
//! Pressing reset twice by hand remains the fallback, and is still needed once:
//! to escape an image that predates the console.

use std::{
    collections::BTreeSet,
    path::{Path, PathBuf},
    process::{Command, ExitCode},
    time::{Duration, Instant},
};

use crimpdeq_hil::serial;

/// Seeed/Adafruit device type in the factory bootloader's DFU manifest.
const DEVICE_TYPE: &str = "0x0052";
/// Firmware ID of the factory S140 7.3.0 the XIAO ships with. The bootloader
/// refuses a package that asks for a SoftDevice it does not have, which is the
/// check that stops a wrong image bricking the board.
const SOFTDEVICE_REQ: &str = "0x0123";
/// The application-only region. Packaging never includes a SoftDevice or a
/// bootloader image, so neither can be overwritten.
const DEFAULT_FEATURES: &str = "board-xiao-nrf52840,test-mode,status-led,usb-diag";

/// The application binary's package.
const APP_PACKAGE: &str = "crimpdeq";
/// The controller's package, which is where the bench binaries live — they
/// drive peripherals directly, which is the whole point of a bring-up tool and
/// exactly what the application must not do.
const BOARD_PACKAGE: &str = "crimpdeq-board-nrf52840-xiao";

struct Options {
    /// Seconds to wait for the bootloader to appear before giving up.
    wait_seconds: u64,
    /// Cargo package owning `binary`. The bench binaries are not in the
    /// application's package, and `--bin` alone cannot reach across.
    package: String,
    binary: String,
    features: String,
    monitor: bool,
    monitor_seconds: u64,
    skip_build: bool,
}

fn main() -> ExitCode {
    let mut options = Options {
        wait_seconds: 0,
        package: APP_PACKAGE.to_string(),
        binary: APP_PACKAGE.to_string(),
        features: DEFAULT_FEATURES.to_string(),
        monitor: true,
        monitor_seconds: 25,
        skip_build: false,
    };

    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--features" | "-f" => {
                let Some(value) = args.next() else {
                    eprintln!("--features needs a value");
                    return ExitCode::FAILURE;
                };
                options.features = value;
            }
            "--bin" => {
                let Some(value) = args.next() else {
                    eprintln!("--bin needs a value");
                    return ExitCode::FAILURE;
                };
                // `led-self-test` is the control experiment: it drives the RGB
                // channels with nothing but GPIO and busy-waits, then returns
                // itself to the bootloader. If it runs, the image layout, the
                // reset vector and the bootloader hand-off are all sound and
                // the fault is in the application; if it does not, they are
                // not. It costs nothing to try, because it comes back on its
                // own.
                if value == "led-self-test" {
                    options.package = BOARD_PACKAGE.to_string();
                    options.features = "board-xiao-nrf52840,led-self-test,status-led".to_string();
                    options.monitor = false;
                }
                // The S140 control experiment. Like the LED self-test it hands
                // the board back on its own, so it can be run as often as
                // needed without touching the reset button.
                if value == "sd-probe" {
                    options.package = BOARD_PACKAGE.to_string();
                    options.features = "board-xiao-nrf52840,sd-probe".to_string();
                    options.monitor = false;
                }
                // BLE without the factory SoftDevice, via TrouBLE + nrf-sdc.
                // Also self-recovering.
                if value == "trouble-probe" {
                    options.package = BOARD_PACKAGE.to_string();
                    options.features = "board-xiao-nrf52840,trouble-probe".to_string();
                    options.monitor = false;
                }
                options.binary = value;
            }
            "--no-monitor" => options.monitor = false,
            "--seconds" | "-s" => {
                options.monitor_seconds = args.next().and_then(|v| v.parse().ok()).unwrap_or(25);
            }
            "--skip-build" => options.skip_build = true,
            "--wait" | "-w" => {
                options.wait_seconds = args.next().and_then(|v| v.parse().ok()).unwrap_or(300);
            }
            "--help" | "-h" => {
                println!(
                    "usage: flash [--features LIST] [--seconds N] [--no-monitor] [--skip-build]\n\
                     \n\
                     Builds the firmware, packages it as an application-only DFU archive,\n\
                     resets the board into the factory bootloader over USB, uploads, and\n\
                     then streams the diagnostics console.\n\
                     \n\
                     default features: {DEFAULT_FEATURES}"
                );
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("unknown argument: {other}");
                return ExitCode::FAILURE;
            }
        }
    }

    match run(&options) {
        Ok(code) => code,
        Err(error) => {
            eprintln!("flash: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run(options: &Options) -> Result<ExitCode, String> {
    let root = repo_root()?;

    let elf = if options.skip_build {
        firmware_elf(&root, &options.binary)
    } else {
        build_firmware(&root, &options.package, &options.binary, &options.features)?
    };
    let hex = objcopy_to_hex(&root, &elf)?;
    let package = generate_package(&root, &hex)?;

    // Packaging happens before the board is touched, on purpose: the factory
    // bootloader does not always linger. Entered by GPREGRET rather than a
    // double-tap it can hand back to the application within a couple of
    // seconds, which is less time than objcopy and genpkg take — so a tool that
    // packages *after* spotting the port reliably watches it disappear again.
    let port = enter_bootloader(&root, options.wait_seconds)?;
    upload(&root, &package, &port)?;

    if !options.monitor {
        println!("flash: upload complete");
        return Ok(ExitCode::SUCCESS);
    }

    println!("flash: upload complete, waiting for the application console");
    let Some(console) = serial::wait_for_console(Duration::from_secs(20)).map_err(err)? else {
        return Err("the application never brought its USB console back up.\n  \
             That is itself the finding: the new image is not reaching the point where it \
             starts USB.\n  \
             Press reset once and run `--bin monitor`; if the board panicked or hung it \
             comes back in safe mode and will say so."
            .to_string());
    };
    println!("flash: console back on {}", console.name);

    println!("flash: streaming for {}s\n", options.monitor_seconds);
    let start = Instant::now();
    let deadline = Some(start + Duration::from_secs(options.monitor_seconds));
    let _ = serial::stream_lines(&console.name, deadline, |line| {
        println!("{:8.3} {line}", start.elapsed().as_secs_f64());
        true
    });
    Ok(ExitCode::SUCCESS)
}

fn repo_root() -> Result<PathBuf, String> {
    // `crates/hil/..../` — the crate manifest is the one fixed point that does
    // not depend on where the command was invoked from.
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    manifest
        .parent()
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .ok_or_else(|| "could not locate the repository root".to_string())
}

fn firmware_elf(root: &Path, binary: &str) -> PathBuf {
    root.join("target/thumbv7em-none-eabihf/release")
        .join(binary)
}

fn build_firmware(
    root: &Path,
    package: &str,
    binary: &str,
    features: &str,
) -> Result<PathBuf, String> {
    println!("flash: building {binary} [{features}]");
    // rustc on this box intermittently dies with STATUS_HEAP_CORRUPTION mid
    // build. It is not deterministic and not ours; retry rather than reporting
    // a toolchain crash as a firmware failure.
    let mut last = String::new();
    for attempt in 1..=3 {
        let status = Command::new("cargo")
            .current_dir(root.join("crates/firmware"))
            .args([
                "+nightly",
                "build",
                "--release",
                "--no-default-features",
                "-p",
                package,
                "--bin",
                binary,
                "--features",
                features,
            ])
            .status()
            .map_err(err)?;
        if status.success() {
            return Ok(firmware_elf(root, binary));
        }
        last = format!("cargo build failed ({status})");
        if attempt < 3 {
            println!("flash: build failed, retrying ({attempt}/3)");
        }
    }
    Err(last)
}

/// Locate `rust-objcopy`, which ships with the toolchain's llvm-tools.
fn objcopy() -> Result<PathBuf, String> {
    let output = Command::new("rustc")
        .args(["+nightly", "--print", "sysroot"])
        .output()
        .map_err(err)?;
    let sysroot = String::from_utf8_lossy(&output.stdout).trim().to_string();
    let root = PathBuf::from(sysroot).join("lib/rustlib");
    for host in ["x86_64-pc-windows-msvc", "x86_64-unknown-linux-gnu"] {
        for name in ["rust-objcopy.exe", "rust-objcopy"] {
            let candidate = root.join(host).join("bin").join(name);
            if candidate.exists() {
                return Ok(candidate);
            }
        }
    }
    Err("rust-objcopy not found; install it with `rustup component add llvm-tools`".to_string())
}

fn objcopy_to_hex(root: &Path, elf: &Path) -> Result<PathBuf, String> {
    let hex = root.join("target/thumbv7em-none-eabihf/release/crimpdeq.hex");
    let status = Command::new(objcopy()?)
        .args(["-O", "ihex"])
        .arg(elf)
        .arg(&hex)
        .status()
        .map_err(err)?;
    if !status.success() {
        return Err(format!("objcopy failed ({status})"));
    }
    verify_hex_range(&hex)?;
    Ok(hex)
}

/// Refuse to package an image that reaches outside the application region.
///
/// The factory MBR, S140 and bootloader are not recoverable over USB — losing
/// them means finding an SWD probe. `memory.x` is supposed to guarantee this,
/// so a failure here means the linker script and the flash map have diverged,
/// which is exactly the moment to stop.
fn verify_hex_range(hex: &Path) -> Result<(), String> {
    const APPLICATION_START: u32 = 0x0002_7000;
    const APPLICATION_END: u32 = 0x000F_2FFF;

    let text = std::fs::read_to_string(hex).map_err(err)?;
    // Both addressing extensions have to be handled: `rust-objcopy` emits
    // *segment* records (0x02) for this image, and assuming the linear form
    // (0x04) silently reads every address as its low 16 bits — which reports a
    // correctly-placed image as overlapping the MBR.
    let mut base: u32 = 0;
    let mut low = u32::MAX;
    let mut high = 0u32;

    for line in text.lines() {
        let line = line.trim();
        let Some(body) = line.strip_prefix(':') else {
            continue;
        };
        if body.len() < 8 {
            continue;
        }
        let count = u32::from_str_radix(&body[0..2], 16).map_err(err)?;
        let offset = u32::from_str_radix(&body[2..6], 16).map_err(err)?;
        let kind = u8::from_str_radix(&body[6..8], 16).map_err(err)?;
        match kind {
            0x00 if count > 0 => {
                let address = base + offset;
                low = low.min(address);
                high = high.max(address + count - 1);
            }
            // Extended segment address: base = segment << 4.
            0x02 => base = u32::from_str_radix(&body[8..12], 16).map_err(err)? << 4,
            // Extended linear address: base = upper 16 bits.
            0x04 => base = u32::from_str_radix(&body[8..12], 16).map_err(err)? << 16,
            _ => {}
        }
    }

    if low == u32::MAX {
        return Err("the generated HEX contains no data records".to_string());
    }
    println!(
        "flash: image {low:#07x}..{high:#07x} ({} bytes)",
        high - low + 1
    );
    if low < APPLICATION_START || high > APPLICATION_END {
        return Err(format!(
            "image {low:#07x}..{high:#07x} escapes the application region \
             {APPLICATION_START:#07x}..{APPLICATION_END:#07x}.\n  \
             Refusing to package: this would overwrite the factory MBR, S140 or bootloader, \
             none of which can be restored over USB."
        ));
    }
    Ok(())
}

fn nrfutil(root: &Path) -> Command {
    let mut command = Command::new("python");
    command.env("PYTHONPATH", root.join("target/tools/adafruit-nrfutil"));
    command.arg("-m").arg("nordicsemi");
    command
}

fn generate_package(root: &Path, hex: &Path) -> Result<PathBuf, String> {
    let package = root.join("target/thumbv7em-none-eabihf/release/crimpdeq-dfu.zip");
    // genpkg refuses to overwrite.
    let _ = std::fs::remove_file(&package);
    let status = nrfutil(root)
        .args([
            "dfu",
            "genpkg",
            "--dev-type",
            DEVICE_TYPE,
            "--sd-req",
            SOFTDEVICE_REQ,
        ])
        .arg("--application")
        .arg(hex)
        .arg(&package)
        .output()
        .map_err(err)?;

    let transcript = format!(
        "{}{}",
        String::from_utf8_lossy(&status.stdout),
        String::from_utf8_lossy(&status.stderr)
    );
    print!("{transcript}");
    let status = status.status;
    if !status.success() {
        return Err(format!(
            "DFU packaging failed ({status}){}",
            if transcript.trim().is_empty() {
                " with no output at all — python died before it ran, which on this box \
                 is usually the flaky access violation. Retry."
            } else {
                ""
            }
        ));
    }
    // nrfutil's exit code cannot be trusted: it prints a Python traceback and
    // still exits 0. Observed with a `PermissionError` on the output path, and
    // the tool went on to "upload" a package that did not exist. The artifact
    // is the only honest signal, so check for it.
    if !package.exists() {
        return Err(format!(
            "DFU packaging reported success but produced no package at {}.\n  \
             nrfutil exits 0 even after a traceback — scroll up for the real error.",
            package.display()
        ));
    }
    Ok(package)
}

/// Get the board into the factory bootloader and return the port it appears on.
fn enter_bootloader(root: &Path, wait_seconds: u64) -> Result<String, String> {
    let _ = root;
    let before = serial::port_names();

    // Already there? A previous run may have left it in DFU.
    if let Some(existing) = existing_bootloader_port(&before) {
        println!("flash: bootloader already present on {existing}");
        return Ok(existing);
    }

    let console = serial::find_console().map_err(err)?;
    if console.is_none() && wait_seconds > 0 {
        println!("flash: waiting up to {wait_seconds}s for the bootloader (press reset now)");
        let deadline = Instant::now() + Duration::from_secs(wait_seconds);
        while Instant::now() < deadline {
            let names = serial::port_names();
            if let Some(name) = names.iter().next() {
                println!("flash: bootloader appeared on {name}");
                return Ok(name.clone());
            }
            std::thread::sleep(Duration::from_millis(100));
        }
        return Err(format!("no bootloader appeared within {wait_seconds}s"));
    }
    let Some(console) = console else {
        return Err(format!(
            "no Crimpdeq console and no bootloader port found.\n  \
             Ports present: {}\n  \
             The running image predates the USB console (or the board is asleep). \
             Double-press reset to expose the bootloader, then re-run — after this \
             flash the button is no longer needed.",
            describe_ports()
        ));
    };

    println!("flash: touching {} at 1200 baud", console.name);
    // The board resets as a result, so the port disappearing here is success.
    let _ = serial::touch_into_bootloader(&console.name);

    let before: BTreeSet<String> = before
        .into_iter()
        .filter(|name| name != &console.name)
        .collect();
    serial::wait_for_new_port(&before, Duration::from_secs(15)).ok_or_else(|| {
        format!(
            "the board did not come back as a bootloader within 15s.\n  \
             Ports present: {}\n  \
             Double-press reset to enter DFU by hand and re-run with --skip-build.",
            describe_ports()
        )
    })
}

/// A non-console USB serial port is most likely the bootloader waiting.
fn existing_bootloader_port(names: &BTreeSet<String>) -> Option<String> {
    let ports = serial::usb_ports().ok()?;
    if ports.iter().any(serial::Port::is_console) {
        return None;
    }
    ports
        .into_iter()
        .find(|port| names.contains(&port.name))
        .map(|port| port.name)
}

fn describe_ports() -> String {
    let ports = serial::usb_ports().unwrap_or_default();
    if ports.is_empty() {
        return "none".to_string();
    }
    ports
        .into_iter()
        .map(|port| format!("{} ({:04x}:{:04x})", port.name, port.vid, port.pid))
        .collect::<Vec<_>>()
        .join(", ")
}

fn upload(root: &Path, package: &Path, port: &str) -> Result<(), String> {
    println!("flash: uploading to {port}");
    // Captured rather than inherited so the transcript can be inspected: like
    // `genpkg`, this exits 0 after a traceback, and a serial hiccup mid-upload
    // ("ClearCommError failed") otherwise reads as a clean flash. It is still
    // echoed, so a watching human sees the progress bar as before.
    let output = nrfutil(root)
        .args(["dfu", "serial", "-pkg"])
        .arg(package)
        .args(["-p", port, "-b", "115200", "--singlebank"])
        .output()
        .map_err(err)?;

    let transcript = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    print!("{transcript}");

    if !output.status.success() {
        return Err(format!("DFU upload failed ({})", output.status));
    }
    if transcript.contains("Traceback (most recent call last)") {
        return Err(
            "DFU upload reported success but raised an exception — see the traceback above.\n  \
             The board's flash is in an unknown state; re-run before assuming the firmware hung."
                .to_string(),
        );
    }
    Ok(())
}

fn err(error: impl std::fmt::Display) -> String {
    error.to_string()
}
