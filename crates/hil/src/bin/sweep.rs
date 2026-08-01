//! Run the hardware suite against every build configuration, in one command.
//!
//! ```text
//! cargo run -p crimpdeq-hil --bin sweep              # every configuration
//! cargo run -p crimpdeq-hil --bin sweep -- default decimate-2
//! ```
//!
//! Each configuration is a separate `cargo test` process, because the suite
//! resolves its configuration once per process: the shared fixture builds,
//! flashes and records a baseline the first time a test asks for it, and there
//! is one board to flash. Sequencing whole processes is the honest way to say
//! "now test a different firmware", and it is why this is a driver rather than a
//! flag on the suite.
//!
//! Rust rather than a shell script for the reason the Python client was dropped:
//! one toolchain. A `.sh` would not run on the Windows box this is developed on
//! without extra ceremony, and a `.ps1` would not run in CI.

use std::{
    collections::BTreeMap,
    env,
    fs,
    io::{BufRead, BufReader},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    time::{Duration, Instant},
};

use crimpdeq_hil::config::{self, BuildConfig};

/// What one configuration's run came to.
struct Outcome {
    passed: u32,
    failed: u32,
    failures: Vec<String>,
    seconds: f64,
    /// Set when the run never got as far as reporting results — a build error, a
    /// missing probe, a deep-slept board.
    aborted: Option<String>,
    /// Set when the fixture could not build or flash. Every test in the binary
    /// then reports the same error, which otherwise reads as 25 test failures
    /// and sends you looking at firmware that was never flashed.
    setup_error: Option<String>,
    /// Whether this configuration was attempted more than once.
    attempts: u32,
}

impl Outcome {
    fn is_success(&self) -> bool {
        self.aborted.is_none() && self.setup_error.is_none() && self.failed == 0 && self.passed > 0
    }
}

fn main() {
    let requested: Vec<String> = env::args().skip(1).collect();
    if requested.iter().any(|a| a == "-h" || a == "--help") {
        println!(
            "sweep — run the hardware suite against every build configuration\n\n\
             USAGE:\n    \
             cargo run -p crimpdeq-hil --bin sweep [CONFIG ...]\n\n\
             CONFIGURATIONS:\n{}\n\n\
             Each named configuration is flashed and tested in turn; with none \
             named, all of them are.\nFull logs land in target/hil-logs/.",
            config::CONFIGS
                .iter()
                .map(|c| format!(
                    "    {:<12} {:>5} -> {:<5} Hz  ({})",
                    c.name, c.adc_hz, c.report_hz, c.features
                ))
                .collect::<Vec<_>>()
                .join("\n")
        );
        return;
    }

    let selected = match select(&requested) {
        Ok(selected) => selected,
        Err(error) => {
            eprintln!("error: {error}");
            std::process::exit(2);
        }
    };

    let log_dir = repo_root().join("target/hil-logs");
    if let Err(error) = fs::create_dir_all(&log_dir) {
        eprintln!("error: could not create {}: {error}", log_dir.display());
        std::process::exit(1);
    }

    println!(
        "Sweeping {} configuration(s). Each one builds, flashes and runs the full \
         suite, so budget ~5 minutes apiece.",
        selected.len()
    );
    println!("Logs: {}\n", log_dir.display());

    let started = Instant::now();
    let mut outcomes: BTreeMap<&str, Outcome> = BTreeMap::new();
    for (index, config) in selected.iter().enumerate() {
        println!(
            "──── [{}/{}] {} — {} → {} Hz, {} samples/packet ────",
            index + 1,
            selected.len(),
            config.name,
            config.adc_hz,
            config.report_hz,
            config.samples_per_packet
        );
        let outcome = run_with_retry(config, &log_dir);
        summarise(config, &outcome);
        outcomes.insert(config.name, outcome);
    }

    report(&outcomes, started.elapsed());
    if outcomes.values().any(|outcome| !outcome.is_success()) {
        std::process::exit(1);
    }
}

/// Resolve the requested names, or every configuration when none were given.
fn select(requested: &[String]) -> Result<Vec<&'static BuildConfig>, String> {
    if requested.is_empty() {
        return Ok(config::CONFIGS.iter().collect());
    }
    requested
        .iter()
        .map(|name| {
            config::by_name(name).ok_or_else(|| {
                format!(
                    "unknown configuration {name:?}; choose from: {}",
                    config::names().join(", ")
                )
            })
        })
        .collect()
}

/// Run one configuration, retrying once if the fixture could not set up.
///
/// `probe-rs` on the Windows box this is developed on segfaults mid-flash often
/// enough that CLAUDE.md tells you to retry before diagnosing — and the first
/// sweep hit exactly that, reporting 25 failures for firmware that was never
/// flashed. A tool that makes you apply that advice by hand has not saved you
/// anything, so it is applied here. Only *setup* failures are retried: a test
/// that genuinely failed is a result, and re-running it until it passes is how
/// a suite stops meaning anything.
fn run_with_retry(config: &BuildConfig, log_dir: &Path) -> Outcome {
    let mut outcome = run_one(config, log_dir);
    if let Some(reason) = outcome.setup_error.clone() {
        println!("  ⚠ setup failed: {reason}");
        println!("  retrying once — this is usually probe-rs, not the firmware");
        let mut retried = run_one(config, log_dir);
        retried.attempts += outcome.attempts;
        outcome = retried;
    }
    outcome
}

/// Run the suite once, echoing per-test progress and keeping the full log.
///
/// The child's output is read line by line rather than inherited: the lines
/// worth watching live are few, a whole suite's output is not, and the full
/// thing still has to land in a file for whatever failed.
fn run_one(config: &BuildConfig, log_dir: &Path) -> Outcome {
    let started = Instant::now();
    let log_path = log_dir.join(format!("{}.log", config.name));

    let child = Command::new("cargo")
        .current_dir(repo_root())
        .env("CRIMPDEQ_HIL_CONFIG", config.name)
        .args([
            "test",
            "-p",
            "crimpdeq-hil",
            "--test",
            "hil",
            "--",
            "--ignored",
            "--test-threads=1",
        ])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn();

    let mut child = match child {
        Ok(child) => child,
        Err(error) => {
            return Outcome {
                passed: 0,
                failed: 0,
                failures: Vec::new(),
                seconds: started.elapsed().as_secs_f64(),
                aborted: Some(format!("could not run cargo: {error}")),
                setup_error: None,
                attempts: 1,
            };
        }
    };

    let mut transcript = String::new();
    let mut passed = 0;
    let mut failed = 0;
    let mut failures = Vec::new();

    if let Some(stdout) = child.stdout.take() {
        for line in BufReader::new(stdout).lines().map_while(Result::ok) {
            transcript.push_str(&line);
            transcript.push('\n');

            if let Some(name) = line.strip_prefix("test ") {
                if let Some(name) = name.strip_suffix(" ... ok") {
                    passed += 1;
                    println!("  ok    {name}");
                } else if let Some(name) = name.strip_suffix(" ... FAILED") {
                    failed += 1;
                    failures.push(name.to_string());
                    println!("  FAIL  {name}");
                }
            } else if line.starts_with("[hil]") {
                // Build/flash progress from the fixture; the slow part.
                println!("  {line}");
            }
        }
    }

    let mut stderr = String::new();
    if let Some(handle) = child.stderr.take() {
        for line in BufReader::new(handle).lines().map_while(Result::ok) {
            stderr.push_str(&line);
            stderr.push('\n');
        }
    }
    let status = child.wait();
    transcript.push_str("\n--- stderr ---\n");
    transcript.push_str(&stderr);
    let _ = fs::write(&log_path, &transcript);

    // A run that reported nothing did not fail a test — it never got to run one.
    // Naming that separately keeps "0 failed" from reading as success.
    let aborted = if passed == 0 && failed == 0 {
        Some(match status {
            Ok(status) => format!("no tests ran (cargo exited {status})"),
            Err(error) => format!("could not wait for cargo: {error}"),
        })
    } else {
        None
    };

    Outcome {
        passed,
        failed,
        failures,
        seconds: started.elapsed().as_secs_f64(),
        aborted,
        setup_error: setup_error(&transcript),
        attempts: 1,
    }
}

/// The fixture's setup error, if the run hit one.
///
/// The fixture panics with the same message in every test when it cannot build
/// or flash, so one occurrence is the whole story and the count is noise.
fn setup_error(transcript: &str) -> Option<String> {
    transcript
        .lines()
        .find_map(|line| line.split_once("HIL setup failed: "))
        .map(|(_, reason)| reason.trim().to_string())
        .filter(|reason| !reason.is_empty())
}

fn summarise(config: &BuildConfig, outcome: &Outcome) {
    if let Some(reason) = &outcome.aborted {
        println!(
            "  ⚠ {} did not run: {reason}\n    See target/hil-logs/{}.log — a missing \
             probe usually means the board deep-slept and needs a power cycle.\n",
            config.name, config.name
        );
    } else if let Some(reason) = &outcome.setup_error {
        println!(
            "  ⚠ {} was never flashed: {reason}\n    Its tests did not fail — they \
             never ran against this build. Full log in target/hil-logs/{}.log.\n",
            config.name, config.name
        );
    } else {
        println!(
            "  {} passed, {} failed in {:.0} s\n",
            outcome.passed, outcome.failed, outcome.seconds
        );
    }
}

fn report(outcomes: &BTreeMap<&str, Outcome>, elapsed: Duration) {
    println!("════ sweep summary ════");
    for (name, outcome) in outcomes {
        let verdict = if outcome.aborted.is_some() {
            "DID NOT RUN".to_string()
        } else if outcome.setup_error.is_some() {
            "NEVER FLASHED".to_string()
        } else if outcome.failed == 0 {
            format!("{} passed", outcome.passed)
        } else {
            format!("{} passed, {} FAILED", outcome.passed, outcome.failed)
        };
        let attempts = if outcome.attempts > 1 {
            format!("  ({} attempts)", outcome.attempts)
        } else {
            String::new()
        };
        println!(
            "  {name:<12} {verdict:<24} {:>6.0} s{attempts}",
            outcome.seconds
        );
        if let Some(reason) = &outcome.setup_error {
            println!("                 ↳ {reason}");
        }
        for failure in &outcome.failures {
            println!("                 ↳ {failure}");
        }
    }
    println!("  total {:.0} s", elapsed.as_secs_f64());

    let unrun: Vec<&str> = outcomes
        .iter()
        .filter(|(_, outcome)| outcome.aborted.is_some() || outcome.setup_error.is_some())
        .map(|(name, _)| *name)
        .collect();
    if !unrun.is_empty() {
        println!(
            "\n{} configuration(s) never ran: {}. That is not a pass.",
            unrun.len(),
            unrun.join(", ")
        );
    }
}

/// The workspace root, two levels up from this crate.
fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|path| path.parent())
        .expect("crate lives at <root>/crates/hil")
        .to_path_buf()
}
