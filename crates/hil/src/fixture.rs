//! The session-scoped fixture the tests share.
//!
//! Flashing takes ~30 s and a connect/record/disconnect cycle ~15 s, so both
//! happen **once** per test binary and every assertion reads the same result.
//! Rust's test harness runs tests in parallel by default; a `OnceLock` makes the
//! setup happen once regardless, and the tests must still be run with
//! `--test-threads=1` because there is one board and one radio.

use std::{
    error::Error,
    sync::OnceLock,
    time::{Duration, Instant},
};

use crate::{
    analysis::{Analysis, Capture, analyse},
    board,
    config::{self, BuildConfig},
    device::Device,
    proto::TestModeConfig,
};

/// Environment variable selecting which configuration to flash.
pub const CONFIG_VAR: &str = "CRIMPDEQ_HIL_CONFIG";
/// Set to `1` to test whatever is already flashed, skipping build and flash.
pub const NO_FLASH_VAR: &str = "CRIMPDEQ_HIL_NO_FLASH";
/// Length of the shared baseline recording, in seconds.
pub const SECONDS_VAR: &str = "CRIMPDEQ_HIL_SECONDS";

/// Everything the tests assert against, gathered once.
pub struct Session {
    /// The configuration that was flashed.
    pub config: &'static BuildConfig,
    /// Boot log over RTT. Empty when flashing was skipped.
    pub boot_log: String,
    /// The device's own description of its synthetic load cell.
    pub reported: Option<TestModeConfig>,
    /// One recording of the startup waveform.
    pub capture: Capture,
    /// Statistics over [`Session::capture`].
    pub analysis: Analysis,
    /// Length of the baseline recording that was requested.
    pub seconds: f64,
}

static SESSION: OnceLock<Result<Session, String>> = OnceLock::new();

/// The shared session, provisioning the board on first use.
///
/// Panics with the underlying error if setup failed, so every test in the
/// binary reports the same root cause rather than a cascade of timeouts.
pub fn session() -> &'static Session {
    match SESSION.get_or_init(|| build_session().map_err(|error| error.to_string())) {
        Ok(session) => session,
        Err(error) => panic!("HIL setup failed: {error}"),
    }
}

/// The configuration selected for this run.
pub fn selected_config() -> Result<&'static BuildConfig, Box<dyn Error>> {
    let name = std::env::var(CONFIG_VAR).unwrap_or_else(|_| "default".to_string());
    config::by_name(&name).ok_or_else(|| {
        format!(
            "unknown {CONFIG_VAR}={name:?}; choose one of: {}",
            config::names().join(", ")
        )
        .into()
    })
}

fn build_session() -> Result<Session, Box<dyn Error>> {
    let config = selected_config()?;
    let seconds = std::env::var(SECONDS_VAR)
        .ok()
        .and_then(|value| value.parse::<f64>().ok())
        .unwrap_or(20.0);

    let skip_flash = std::env::var(NO_FLASH_VAR).is_ok_and(|value| value == "1");
    let boot_log = if skip_flash {
        String::new()
    } else {
        board::provision(config)?
    };

    let runtime = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()?;

    let (reported, capture) = runtime.block_on(async {
        let mut device = connect_with_retries(3).await?;
        let reported = device.test_mode_config(Duration::from_secs(3)).await?;
        let capture = device.record(seconds, Duration::from_millis(400)).await?;
        device.disconnect().await;
        Ok::<_, Box<dyn Error>>((reported, capture))
    })?;

    let analysis = analyse(&capture, config.report_hz);
    Ok(Session {
        config,
        boot_log,
        reported,
        capture,
        analysis,
        seconds,
    })
}

/// Connect, retrying transient adapter failures.
///
/// A firmware hang fails every attempt and still surfaces, so retrying here
/// hides flaky hosts rather than flaky firmware.
async fn connect_with_retries(attempts: u32) -> Result<Device, Box<dyn Error>> {
    let mut last: Option<Box<dyn Error>> = None;
    for attempt in 1..=attempts {
        match Device::connect(None, Duration::from_secs(12)).await {
            Ok(device) => return Ok(device),
            Err(error) => {
                eprintln!("[hil] connect attempt {attempt}/{attempts} failed: {error}");
                last = Some(error);
                tokio::time::sleep(Duration::from_secs(3)).await;
            }
        }
    }
    Err(last.unwrap_or_else(|| "could not connect".into()))
}

/// How many times a whole device session is attempted before failing.
const SESSION_ATTEMPTS: u32 = 3;

/// Run a one-off coroutine against a fresh connection.
///
/// For tests that drive the device themselves rather than reading the shared
/// baseline — changing a waveform, or polling while measuring.
///
/// The **whole session** is retried, not just the connect. A link that drops
/// mid-session takes the writes and the notification stream with it, and at high
/// report rates that happens occasionally for reasons that have nothing to do
/// with the firmware. Retrying does not hide a firmware fault: a hang, a wrong
/// rate or a dropped control response reproduces on every attempt and still
/// fails. Each retry is logged so a test that only passes on the third go is
/// visible rather than silently green.
pub fn with_device<T, F>(body: F) -> T
where
    F: for<'a> Fn(
        &'a mut Device,
    ) -> std::pin::Pin<Box<dyn Future<Output = Result<T, Box<dyn Error>>> + 'a>>,
{
    // Ensure the board has been provisioned before anyone connects to it.
    let _ = session();

    let runtime = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .expect("tokio runtime");

    runtime.block_on(async {
        let mut last = String::new();
        for attempt in 1..=SESSION_ATTEMPTS {
            let mut device = match connect_with_retries(3).await {
                Ok(device) => device,
                Err(error) => {
                    last = format!("connect failed: {error}");
                    continue;
                }
            };

            let started = Instant::now();
            let result = body(&mut device).await;
            device.disconnect().await;
            // Give the peripheral a moment to notice, so the next connect is clean.
            tokio::time::sleep(Duration::from_millis(700)).await;

            match result {
                Ok(value) => {
                    if attempt > 1 {
                        eprintln!("[hil] session succeeded on attempt {attempt}");
                    }
                    return value;
                }
                Err(error) => {
                    last = format!("{error} (after {:?})", started.elapsed());
                    eprintln!("[hil] session attempt {attempt}/{SESSION_ATTEMPTS} failed: {last}");
                    tokio::time::sleep(Duration::from_secs(2)).await;
                }
            }
        }
        panic!("device session failed {SESSION_ATTEMPTS} times; last error: {last}");
    })
}
