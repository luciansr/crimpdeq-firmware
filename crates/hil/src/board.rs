//! Building, flashing, and reading the boot log over RTT.
//!
//! `cargo` and `probe-rs` are driven as subprocesses rather than as libraries:
//! the goal is to exercise the same commands a person would type, so a break in
//! the documented flashing path shows up here too.

use std::{
    error::Error,
    fs,
    io::Write,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    time::{Duration, Instant},
};

use crate::config::BuildConfig;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

/// Repository root, derived from this crate's manifest directory.
pub fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("crates/hil sits two levels below the repo root")
        .to_path_buf()
}

/// Path of the firmware ELF that `probe-rs` flashes.
pub fn firmware_elf() -> PathBuf {
    repo_root().join("target/riscv32imc-unknown-none-elf/release/crimpdeq")
}

/// Build the firmware for `config`.
///
/// `DEFMT_LOG` is forced to `info` for this build: the firmware's
/// `.cargo/config.toml` pins it to `off`, and the harness reads the boot banner.
/// An environment variable wins over cargo's `[env]` table, so nothing in the
/// repository has to change.
pub fn build(config: &BuildConfig) -> Result<()> {
    let output = Command::new("cargo")
        .current_dir(repo_root().join("crates/firmware"))
        .env("DEFMT_LOG", "info")
        .args([
            "+nightly",
            "build",
            "--release",
            "--no-default-features",
            "--features",
            config.features,
        ])
        .output()
        .map_err(|error| format!("could not run cargo: {error}"))?;

    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!(
            "building '{}' failed:\n{}",
            config.features,
            diagnostics(&stderr)
        )
        .into());
    }
    Ok(())
}

/// Pull the diagnostics out of a cargo failure.
///
/// Every test in the binary reports the same setup error, so this has to be
/// short. A raw tail of stderr is useless here: a rustc ICE ends with the whole
/// invocation, thousands of characters of `--extern` paths that say nothing
/// about what went wrong.
fn diagnostics(stderr: &str) -> String {
    let lines: Vec<&str> = stderr
        .lines()
        .map(str::trim_end)
        .filter(|line| {
            line.starts_with("error")
                || line.starts_with("warning: unused")
                || line.contains("STATUS_ACCESS_VIOLATION")
                || line.contains("SIGSEGV")
        })
        .map(|line| tail(line, 300))
        .take(12)
        .collect();

    if lines.is_empty() {
        return tail(stderr, 1200).to_string();
    }
    lines.join("\n")
}

/// Flash the built ELF and capture the boot log.
///
/// `probe-rs run` streams RTT for as long as it lives, so it is started
/// detached, watched until the firmware reaches advertising, then killed — the
/// probe is a single-holder resource and a later run could not open it
/// otherwise. The firmware keeps running after the probe detaches.
pub fn flash_and_capture_boot_log(timeout: Duration) -> Result<String> {
    let elf = firmware_elf();
    if !elf.exists() {
        return Err(format!("firmware ELF not found at {}", elf.display()).into());
    }
    ensure_probe_present()?;

    let log_path = std::env::temp_dir().join("crimpdeq-hil-boot.log");
    let sink = fs::File::create(&log_path)?;
    let mut child = Command::new("probe-rs")
        .current_dir(repo_root())
        .args([
            "run",
            "--chip",
            "esp32c3",
            "--no-location",
            "--preverify",
            "--restore-unwritten",
            "--always-print-stacktrace",
        ])
        .arg(&elf)
        .stdout(Stdio::from(sink.try_clone()?))
        .stderr(Stdio::from(sink))
        .spawn()
        .map_err(|error| format!("could not run probe-rs (is it installed?): {error}"))?;

    let result = watch_boot(&log_path, &mut child, timeout);
    let _ = child.kill();
    let _ = child.wait();
    release_probe();
    result
}

/// Fail early, and usefully, when no probe is visible.
///
/// "No connected probes were found" is a misleading message here, because the
/// usual cause is not a missing cable. The firmware deep-sleeps after four idle
/// minutes and calls `rtc.sleep_deep(&[])` — an **empty wake-source list** — so
/// it cannot wake itself. Deep sleep also powers down the ESP32-C3's USB
/// Serial/JTAG peripheral, so the board vanishes from USB *and* stops
/// advertising, and only a power cycle brings it back.
///
/// That is easy to hit here: leave a board idle between two runs of the suite
/// and the next one starts against a board that is no longer there.
fn ensure_probe_present() -> Result<()> {
    let listed = Command::new("probe-rs").arg("list").output();
    let text = match listed {
        Ok(output) => format!(
            "{}{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        ),
        // Let the flash step report a missing probe-rs; that is a different
        // problem with its own message.
        Err(_) => return Ok(()),
    };

    if !text.contains("No debug probes were found") {
        return Ok(());
    }
    Err("no debug probe is visible.\n\
         \n\
         If the board was working a moment ago, it has most likely deep-slept: \
         the firmware sleeps after 4 idle minutes and passes an empty wake-source \
         list to rtc.sleep_deep(), so it cannot wake itself, and deep sleep also \
         powers down the USB Serial/JTAG peripheral. The board disappears from USB \
         and stops advertising until it is power-cycled.\n\
         \n\
         Unplug and replug the board, then run the suite again."
        .into())
}

/// Leave the chip running after the probe detaches.
///
/// `probe-rs run` is killed rather than asked to exit, because it streams RTT
/// for as long as it lives and the probe is a single-holder resource. Killing it
/// mid-session can leave the core halted, which looks from the host like the
/// board fell off the bus entirely — no USB, no BLE, nothing to debug. An
/// explicit reset makes the end state deterministic instead of a side effect of
/// how the process happened to die.
fn release_probe() {
    std::thread::sleep(Duration::from_millis(500));
    let reset = Command::new("probe-rs")
        .args(["reset", "--chip", "esp32c3"])
        .output();
    match reset {
        Ok(output) if output.status.success() => {}
        Ok(output) => eprintln!(
            "[hil] warning: could not reset the chip after detaching: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        ),
        Err(error) => eprintln!("[hil] warning: could not run probe-rs reset: {error}"),
    }
    // Let the firmware boot and the BLE stack settle before anyone scans.
    std::thread::sleep(Duration::from_secs(3));
}

fn watch_boot(log_path: &Path, child: &mut Child, timeout: Duration) -> Result<String> {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        let text = fs::read_to_string(log_path).unwrap_or_default();
        if text.to_lowercase().contains("panicked") {
            return Err(format!("firmware panicked at boot:\n{text}").into());
        }
        if text.contains("Starting advertising and GATT service") {
            // Give the host-stack lines that follow a moment to land.
            std::thread::sleep(Duration::from_millis(1500));
            return Ok(fs::read_to_string(log_path)?);
        }
        if let Ok(Some(status)) = child.try_wait() {
            return Err(format!(
                "probe-rs exited early ({status}):\n{}",
                fs::read_to_string(log_path).unwrap_or_default()
            )
            .into());
        }
        std::thread::sleep(Duration::from_millis(400));
    }
    Err(format!(
        "firmware did not reach advertising within {timeout:?}:\n{}",
        fs::read_to_string(log_path).unwrap_or_default()
    )
    .into())
}

/// Build and flash in one step, returning the boot log.
pub fn provision(config: &BuildConfig) -> Result<String> {
    let mut stderr = std::io::stderr();
    let _ = writeln!(stderr, "[hil] building '{}'", config.features);
    build(config)?;
    let _ = writeln!(stderr, "[hil] flashing and waiting for boot");
    let log = flash_and_capture_boot_log(Duration::from_secs(90))?;
    let _ = writeln!(stderr, "[hil] booted");
    Ok(log)
}

fn tail(text: &str, bytes: usize) -> &str {
    if text.len() <= bytes {
        return text;
    }
    let start = text.len() - bytes;
    match text.char_indices().find(|(index, _)| *index >= start) {
        Some((index, _)) => &text[index..],
        None => text,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repo_root_contains_the_workspace_manifest() {
        assert!(repo_root().join("Cargo.toml").is_file());
        assert!(repo_root().join("crates/firmware/Cargo.toml").is_file());
    }

    #[test]
    fn tail_does_not_split_a_character() {
        let text = "aaaa\u{00e9}bbbb";
        assert_eq!(tail(text, 100), text);
        assert!(tail(text, 5).is_char_boundary(0));
    }

    /// A rustc crash ends with the entire invocation. Reporting that verbatim,
    /// once per test in the binary, buries the one line that matters.
    #[test]
    fn diagnostics_keep_the_error_and_drop_the_invocation() {
        let stderr = format!(
            "   Compiling crimpdeq v0.3.1\n\
             error: could not compile `crimpdeq` (bin \"crimpdeq\")\n\
             Caused by:\n  process didn't exit successfully: `rustc {} \
             (exit code: 0xc0000005, STATUS_ACCESS_VIOLATION)`\n",
            "--extern foo=bar ".repeat(400)
        );

        let summary = diagnostics(&stderr);
        assert!(summary.contains("could not compile"));
        assert!(summary.contains("STATUS_ACCESS_VIOLATION"));
        assert!(
            summary.len() < 1000,
            "summary was {} characters; it has to stay readable",
            summary.len()
        );
    }

    #[test]
    fn diagnostics_fall_back_to_a_tail_when_nothing_matches() {
        assert_eq!(diagnostics("something unexpected"), "something unexpected");
    }
}
