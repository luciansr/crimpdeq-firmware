//! `crimpdeq` — drive a board by hand over BLE.
//!
//! The interactive half of the harness: the same connection, decoding and
//! analysis the automated suite uses, exposed as commands. Replaces the former
//! Python client so there is one toolchain and one wire-format implementation.
//!
//! ```text
//! cargo run -p crimpdeq-hil -- scan
//! cargo run -p crimpdeq-hil -- info
//! cargo run -p crimpdeq-hil -- waveform --shape sine --frequency 3 --amplitude 20 --offset 0
//! cargo run -p crimpdeq-hil -- measure --seconds 20 --frequency 3
//! cargo run -p crimpdeq-hil -- matrix
//! ```

use std::{error::Error, time::Duration};

use crimpdeq_hil::{
    analysis::{analyse, correlate_tone, dominant_frequency},
    device::Device,
    proto::{self, Waveform},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

const USAGE: &str = "\
crimpdeq — drive Crimpdeq firmware over BLE

USAGE:
    crimpdeq [--address ADDR] [--scan-timeout SECS] <COMMAND>

COMMANDS:
    scan                    list devices advertising a Progressor name
    info                    version, id, battery, calibration, test-mode config
    measure                 record a run and report on what arrived
    waveform                reconfigure the synthetic load cell
    matrix                  sweep every waveform at this build's rates
    rfd                     run a peak rate-of-force-development measurement

MEASURE OPTIONS:
    --seconds N             recording length (default 10)
    --settle-ms N           discard notifications for N ms after the start
                            (default 400; pass 0 to see the run's origin)
    --frequency HZ          tone to look for in the result

WAVEFORM OPTIONS:
    --shape NAME            constant | sine | ramp | step | chirp |
                            hangboard | table | critical-force
    --amplitude KG          peak deviation from the offset
    --offset KG             baseline load
    --frequency HZ          waveform frequency
    --noise KG              noise amplitude
    --restart               restart the waveform from its beginning

The waveform commands need a test-mode build; opcode 0x7F does not exist in a
production build and is ignored there.
";

struct Args {
    address: Option<String>,
    scan_timeout: Duration,
    command: String,
    seconds: f64,
    settle: Duration,
    shape: Option<Waveform>,
    amplitude: Option<f32>,
    offset: Option<f32>,
    frequency: Option<f32>,
    noise: Option<f32>,
    restart: bool,
}

fn parse_args() -> Result<Args> {
    let mut args = Args {
        address: None,
        scan_timeout: Duration::from_secs(6),
        command: String::new(),
        seconds: 10.0,
        // Drops whatever `btleplug` buffered before the run, at the cost of
        // hiding the run's own opening. Pass `--settle-ms 0` to see where a
        // run's clock actually starts.
        settle: Duration::from_millis(400),
        shape: None,
        amplitude: None,
        offset: None,
        frequency: None,
        noise: None,
        restart: false,
    };

    let mut iter = std::env::args().skip(1);
    while let Some(argument) = iter.next() {
        let mut value = || {
            iter.next()
                .ok_or_else(|| format!("{argument} needs a value"))
        };
        match argument.as_str() {
            "-h" | "--help" => {
                print!("{USAGE}");
                std::process::exit(0);
            }
            "--address" => args.address = Some(value()?),
            "--scan-timeout" => args.scan_timeout = Duration::from_secs_f64(value()?.parse()?),
            "--seconds" => args.seconds = value()?.parse()?,
            "--settle-ms" => args.settle = Duration::from_millis(value()?.parse()?),
            "--amplitude" => args.amplitude = Some(value()?.parse()?),
            "--offset" => args.offset = Some(value()?.parse()?),
            "--frequency" => args.frequency = Some(value()?.parse()?),
            "--noise" => args.noise = Some(value()?.parse()?),
            "--restart" => args.restart = true,
            "--shape" => {
                let name = value()?;
                args.shape = Some(waveform_by_name(&name)?);
            }
            other if other.starts_with('-') => return Err(format!("unknown flag {other}").into()),
            other if args.command.is_empty() => args.command = other.to_string(),
            other => return Err(format!("unexpected argument {other}").into()),
        }
    }

    if args.command.is_empty() {
        print!("{USAGE}");
        std::process::exit(2);
    }
    Ok(args)
}

fn waveform_by_name(name: &str) -> Result<Waveform> {
    const ALL: [Waveform; 8] = [
        Waveform::Constant,
        Waveform::Sine,
        Waveform::Ramp,
        Waveform::Step,
        Waveform::Chirp,
        Waveform::Hangboard,
        Waveform::Table,
        Waveform::CriticalForce,
    ];
    ALL.iter()
        .find(|waveform| waveform.name() == name)
        .copied()
        .ok_or_else(|| {
            format!(
                "unknown waveform {name:?}; choose one of: {}",
                ALL.iter().map(|w| w.name()).collect::<Vec<_>>().join(", ")
            )
            .into()
        })
}

#[tokio::main]
async fn main() {
    if let Err(error) = run().await {
        eprintln!("error: {error}");
        std::process::exit(1);
    }
}

async fn run() -> Result<()> {
    let args = parse_args()?;
    match args.command.as_str() {
        "scan" => scan(&args).await,
        "info" => info(&args).await,
        "measure" => measure(&args).await,
        "waveform" => waveform(&args).await,
        "matrix" => matrix(&args).await,
        "rfd" => rfd(&args).await,
        other => Err(format!("unknown command {other:?}\n\n{USAGE}").into()),
    }
}

async fn connect(args: &Args) -> Result<Device> {
    let device = Device::connect(args.address.as_deref(), args.scan_timeout).await?;
    println!("Connected to {}", device.address());
    Ok(device)
}

async fn scan(args: &Args) -> Result<()> {
    println!("Scanning {:?} ...", args.scan_timeout);
    match Device::connect(args.address.as_deref(), args.scan_timeout).await {
        Ok(device) => {
            println!("  found {}", device.address());
            device.disconnect().await;
            Ok(())
        }
        Err(error) => {
            println!("  {error}");
            Ok(())
        }
    }
}

async fn info(args: &Args) -> Result<()> {
    let mut device = connect(args).await?;
    let timeout = Duration::from_secs(3);

    if let Some(version) = device.app_version(timeout).await? {
        println!("  app version        {version}");
    }
    if let Some(id) = device.progressor_id(timeout).await? {
        println!("  progressor id      {id}");
    }
    if let Some(millivolts) = device.battery_mv(timeout).await? {
        println!("  battery            {millivolts} mV");
    }
    if let Some(factor) = device.calibration_factor(timeout).await? {
        println!("  calibration factor {factor}");
    }
    match device.test_mode_config(timeout).await? {
        Some(config) => println!(
            "  TEST MODE          {} amplitude={}kg offset={}kg frequency={}Hz \
             noise={}kg | ADC {}Hz -> report {}Hz, {}/packet",
            config.waveform.name(),
            config.amplitude_kg,
            config.offset_kg,
            config.frequency_hz,
            config.noise_kg,
            config.adc_rate_hz,
            config.report_rate_hz,
            config.samples_per_packet,
        ),
        None => println!("  TEST MODE          no (production build)"),
    }

    device.disconnect().await;
    Ok(())
}

async fn measure(args: &Args) -> Result<()> {
    let mut device = connect(args).await?;
    let reported = device.test_mode_config(Duration::from_secs(2)).await?;
    let report_rate = reported.map(|config| config.report_rate_hz).unwrap_or(80);

    println!("Recording {}s ...", args.seconds);
    let capture = device.record(args.seconds, args.settle).await?;
    device.disconnect().await;

    let analysis = analyse(&capture, report_rate);
    println!();
    println!("  samples              {}", analysis.sample_count);
    println!(
        "  packets              {} ({:.1}/s, {:.1} samples each)",
        analysis.packet_count,
        analysis.packets_per_second,
        analysis.sample_count as f64 / analysis.packet_count.max(1) as f64
    );
    println!(
        "  observed report rate {:.2} Hz  (configured {} Hz, error {:+.2}%)",
        analysis.observed_rate_hz,
        report_rate,
        100.0 * (analysis.observed_rate_hz - report_rate as f64) / report_rate as f64
    );
    // The origin, not just the spacing. Spacing is blind to where a run's clock
    // started, which is how a run beginning seconds from zero passed every
    // timing assertion here for so long.
    // Only meaningful with no settle: the settle window deliberately discards
    // the opening of the run, so the reported origin would just be the settle.
    let half_period_us = 500_000.0 / report_rate as f64;
    if args.settle.is_zero() {
        println!(
            "  first timestamp      {} us  (expected {:.0} us, the centre of the first window)",
            analysis.first_timestamp_us, half_period_us
        );
    } else {
        println!(
            "  first timestamp      {} us  (after a {} ms settle, so not the run's origin)",
            analysis.first_timestamp_us,
            args.settle.as_millis()
        );
    }
    println!(
        "  timestamp spacing    {:.1} us mean, {}..{} us range",
        analysis.mean_spacing_us, analysis.min_spacing_us, analysis.max_spacing_us
    );
    println!("  timestamp jitter     {:.2} us stdev", analysis.jitter_us);
    println!(
        "  monotonicity         {} backwards, {} duplicate stamps",
        analysis.non_monotonic, analysis.duplicates
    );
    println!("  gaps (dropped)       {}", analysis.gaps);
    println!("  malformed packets    {}", analysis.malformed);
    println!(
        "  load                 {:.2} .. {:.2} kg (mean {:.2})",
        analysis.load_min_kg, analysis.load_max_kg, analysis.load_mean_kg
    );

    if let Some(frequency) = args.frequency {
        println!();
        println!("  expected tone        {frequency} Hz");
        println!(
            "  dominant frequency   {:.3} Hz",
            dominant_frequency(&capture.samples, report_rate)
        );
        println!(
            "  amplitude at tone    {:.3} kg",
            correlate_tone(&capture.samples, frequency as f64)
        );
    }
    Ok(())
}

async fn waveform(args: &Args) -> Result<()> {
    let mut device = connect(args).await?;

    if device
        .test_mode_config(Duration::from_secs(2))
        .await?
        .is_none()
    {
        device.disconnect().await;
        return Err("this is not a test-mode build; opcode 0x7F does not exist here".into());
    }

    if let Some(shape) = args.shape {
        device.set_waveform(shape).await?;
        println!("  shape      {}", shape.name());
    }
    for (label, sub, value) in [
        ("amplitude", proto::SUB_SET_AMPLITUDE, args.amplitude),
        ("offset", proto::SUB_SET_OFFSET, args.offset),
        ("frequency", proto::SUB_SET_FREQUENCY, args.frequency),
        ("noise", proto::SUB_SET_NOISE, args.noise),
    ] {
        if let Some(value) = value {
            device.set_parameter(sub, value).await?;
            println!("  {label:<10} {value}");
        }
    }
    if args.restart {
        device.restart_waveform().await?;
        println!("  restarted");
    }

    if let Some(config) = device.test_mode_config(Duration::from_secs(2)).await? {
        println!(
            "\nDevice now reports: {} amplitude={}kg offset={}kg frequency={}Hz noise={}kg",
            config.waveform.name(),
            config.amplitude_kg,
            config.offset_kg,
            config.frequency_hz,
            config.noise_kg,
        );
    }

    device.disconnect().await;
    Ok(())
}

async fn rfd(args: &Args) -> Result<()> {
    let mut device = connect(args).await?;

    if let Some(shape) = args.shape {
        device.set_waveform(shape).await?;
        if let Some(amplitude) = args.amplitude {
            device
                .set_parameter(proto::SUB_SET_AMPLITUDE, amplitude)
                .await?;
        }
        if let Some(noise) = args.noise {
            device.set_parameter(proto::SUB_SET_NOISE, noise).await?;
        }
        device.restart_waveform().await?;
        println!("  waveform   {}", shape.name());
    }

    println!("Measuring peak RFD (up to 10s) ...");
    let answer = device
        .request(
            proto::CMD_START_PEAK_RFD,
            |notification| matches!(notification, crimpdeq_hil::proto::Notification::RfdPeak(..)),
            Duration::from_secs(10),
        )
        .await?;
    device.command(proto::CMD_STOP_MEASUREMENT).await?;
    device.disconnect().await;

    match answer {
        Some(crimpdeq_hil::proto::Notification::RfdPeak(kg_per_second, timestamp_us)) => {
            println!();
            println!("  peak RFD             {kg_per_second:.1} kg/s");
            println!(
                "  at                   {:.3} s into the run",
                timestamp_us as f64 / 1e6
            );
            println!();
            println!("  Note: the 0x02 payload layout is inferred, not specified.");
            println!("  See docs/testing/tindeq-api-audit.md section 4.");
            Ok(())
        }
        _ => Err("no 0x02 notification arrived within 10 s".into()),
    }
}

async fn matrix(args: &Args) -> Result<()> {
    let mut device = connect(args).await?;
    let Some(reported) = device.test_mode_config(Duration::from_secs(2)).await? else {
        device.disconnect().await;
        return Err("this is not a test-mode build".into());
    };
    let rate = reported.report_rate_hz;

    println!(
        "\nADC {} Hz -> report {} Hz, {} samples/packet\n",
        reported.adc_rate_hz, rate, reported.samples_per_packet
    );
    println!("| waveform | samples | rate (Hz) | jitter (us) | gaps | load (kg) |");
    println!("| -------- | ------- | --------- | ----------- | ---- | --------- |");

    for shape in [
        Waveform::Constant,
        Waveform::Sine,
        Waveform::Ramp,
        Waveform::Step,
        Waveform::Chirp,
        Waveform::Hangboard,
        Waveform::Table,
        Waveform::CriticalForce,
    ] {
        device.set_waveform(shape).await?;
        device.restart_waveform().await?;
        let capture = device.record(3.0, Duration::from_millis(300)).await?;
        let analysis = analyse(&capture, rate);
        println!(
            "| {} | {} | {:.2} | {:.2} | {} | {:.1} .. {:.1} |",
            shape.name(),
            analysis.sample_count,
            analysis.observed_rate_hz,
            analysis.jitter_us,
            analysis.gaps,
            analysis.load_min_kg,
            analysis.load_max_kg,
        );
    }

    device.disconnect().await;
    Ok(())
}
