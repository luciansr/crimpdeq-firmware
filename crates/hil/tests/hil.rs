//! The hardware-in-the-loop suite.
//!
//! One test binary on purpose: separate `tests/*.rs` files compile to separate
//! processes, and each would reflash the board. Everything here shares
//! [`fixture::session`], which provisions once.
//!
//! Every test is `#[ignore]`d — they need a board — so `cargo test` at the repo
//! root stays hardware-free. Run them with:
//!
//! ```text
//! cargo test -p crimpdeq-hil -- --ignored --test-threads=1 --nocapture
//! ```

use std::time::Duration;

use crimpdeq_hil::{
    analysis::{analyse, correlate_tone, dominant_frequency},
    fixture::{session, with_device},
    proto::{self, Notification, Waveform},
};

// ---------------------------------------------------------------------------
// Boot: what the firmware says about itself before any BLE traffic.
// ---------------------------------------------------------------------------

#[test]
#[ignore = "requires a connected board"]
fn boot_completes_without_panicking() {
    let session = session();
    if session.boot_log.is_empty() {
        return; // flashing was skipped
    }
    assert!(
        !session.boot_log.to_lowercase().contains("panicked"),
        "{}",
        session.boot_log
    );
    assert!(
        session
            .boot_log
            .contains("Starting advertising and GATT service")
    );
}

/// Test mode must be impossible to mistake for a real build. The banner is
/// logged at `error` level so it survives any log filter a user has set.
#[test]
#[ignore = "requires a connected board"]
fn test_mode_banner_is_loud() {
    let session = session();
    if session.boot_log.is_empty() {
        return;
    }
    assert!(
        session
            .boot_log
            .contains("TEST MODE - the load cell is SIMULATED")
    );
    assert!(session.boot_log.contains("[ERROR]"));
}

/// The rates the firmware resolved must be the ones the configuration table
/// says that feature set means. A mismatch is a `rates.rs` regression, not a
/// misbehaving device.
#[test]
#[ignore = "requires a connected board"]
fn pipeline_line_matches_the_flashed_configuration() {
    let session = session();
    if session.boot_log.is_empty() {
        return;
    }
    let config = session.config;
    let expected = format!(
        "Pipeline: ADC {} Hz -> report {} Hz (ratio {}), {} samples/packet",
        config.adc_hz,
        config.report_hz,
        config.decimation(),
        config.samples_per_packet,
    );
    assert!(
        session.boot_log.contains(&expected),
        "expected the boot log to contain:\n  {expected}\ngot:\n{}",
        session.boot_log
    );
    assert!(
        session
            .boot_log
            .contains(&format!("queue {} packets", config.queue_depth)),
        "queue depth is not the rate-derived {} packets",
        config.queue_depth
    );
}

// ---------------------------------------------------------------------------
// The pacing regression. This is the test that would have caught the hang.
// ---------------------------------------------------------------------------

/// A mocked `read_raw` that never yields turns the measurement loop into a spin
/// and starves embassy's cooperative executor: the BLE link dies within seconds
/// of `StartMeasurement`, with no panic and no disconnect event to explain it.
///
/// A recording that completes with roughly the expected number of samples is
/// proof the loop is still yielding. `crimpdeq_core::sensor::paced` holds the
/// host test for the same invariant.
#[test]
#[ignore = "requires a connected board"]
fn a_long_measurement_does_not_starve_the_executor() {
    let session = session();
    let expected = session.config.report_hz as f64 * session.seconds;
    let got = session.analysis.sample_count as f64;

    assert!(
        got >= 0.8 * expected,
        "only {got:.0} of ~{expected:.0} expected samples arrived over {:.0}s. \
         The acquisition loop may have stalled, or the link dropped mid-run",
        session.seconds
    );
}

// ---------------------------------------------------------------------------
// Timing: everything measured from the device's own timestamps.
// ---------------------------------------------------------------------------

#[test]
#[ignore = "requires a connected board"]
fn report_rate_matches_the_configured_rate() {
    let session = session();
    let expected = session.config.report_hz as f64;
    let error = (session.analysis.observed_rate_hz - expected).abs() / expected;
    assert!(
        error < 0.01,
        "observed {:.2} Hz against a configured {expected} Hz ({:.2}% off)",
        session.analysis.observed_rate_hz,
        100.0 * error
    );
}

/// Timestamps are `(2n+1) x 1e6 / (2 x rate)` in u64, so at 80 Hz every step is
/// exactly 12500 us. Rates whose period is not a whole microsecond (90 Hz)
/// alternate between the two neighbouring integers, which is still drift-free —
/// hence a tolerance of one microsecond rather than zero.
#[test]
#[ignore = "requires a connected board"]
fn timestamps_are_evenly_spaced() {
    let session = session();
    let nominal = session.config.period_us();

    assert!(
        (session.analysis.mean_spacing_us - nominal).abs() < 1.0,
        "mean spacing {:.1} us against a nominal {nominal:.1} us",
        session.analysis.mean_spacing_us
    );

    let spread = session.analysis.max_spacing_us - session.analysis.min_spacing_us;
    assert!(
        spread <= 1,
        "spacing ranged over {spread} us; counter-derived stamps vary by at most \
         1 us, and only when the period is not a whole microsecond"
    );
}

/// Zero is the correct answer, not merely a good one: stamps come from the
/// resampler's output counter and are never read from a clock.
#[test]
#[ignore = "requires a connected board"]
fn there_is_no_timestamp_jitter() {
    let session = session();
    assert!(
        session.analysis.jitter_us < 0.5,
        "{:.2} us of jitter in counter-derived timestamps",
        session.analysis.jitter_us
    );
}

/// A run's timestamps must start at zero, not wherever a free-running counter
/// happened to be.
///
/// The API says "microseconds since the measurement was started", and an app
/// plotting against absolute time will place the whole run wherever the first
/// stamp lands. Every other timing assertion here measures *spacing*, which
/// cannot see this: a run beginning at 250 s is perfectly spaced, monotonic and
/// jitter-free, and passes all of them.
///
/// The first stamp marks the centre of the first averaging window, so the
/// correct value is half a report period, not zero.
#[test]
#[ignore = "requires a connected board"]
fn a_run_starts_its_clock_from_zero() {
    let config = session().config;

    // Self-contained on purpose. The shared session's capture discards a settle
    // window before it starts collecting, so its first timestamp says nothing
    // about where the device's clock began. This run stops any measurement in
    // flight, starts a fresh one, and keeps the very first packet.
    let capture = with_device(|device| {
        Box::pin(async move {
            device.command(proto::CMD_STOP_MEASUREMENT).await?;
            tokio::time::sleep(Duration::from_millis(300)).await;
            device.record(2.0, Duration::ZERO).await
        })
    });

    let analysis = analyse(&capture, config.report_hz);
    let half_period_us = config.period_us() / 2.0;
    let first = analysis.first_timestamp_us as f64;

    // One packet of slack, and not a microsecond more.
    //
    // The device's origin is exact: measured repeatedly at 1000 Hz, a run whose
    // opening packet arrives reports 500 us on the nose. What is not guaranteed
    // is *delivery* of that first notification — roughly one run in four instead
    // opens at index 22, exactly one packet late, with no drop counted on the
    // device and no gap anywhere in the capture. That race is in the
    // subscription path (peripheral stack, Windows, or btleplug) and cannot be
    // closed from this crate, so it is tolerated explicitly rather than papered
    // over with a fuzzy epsilon.
    //
    // The bound stays one packet because that is what still fails hard on the
    // defect this test exists for: a pacer replaying every tick it missed while
    // stopped, which opened runs *seconds* from zero — 6 439 062 us at 320 Hz,
    // some 2060 samples or a hundred packets late.
    let tolerance_us = config.samples_per_packet as f64 * config.period_us();

    assert!(
        first >= half_period_us - 1.0 && first - half_period_us <= tolerance_us,
        "the run's first timestamp was {first:.0} us; expected {half_period_us:.0} us \
         (the centre of the first averaging window), tolerating up to one dropped \
         opening packet, {tolerance_us:.0} us. A larger value means the resampler was \
         not restarted on StartMeasurement and the counter is still free-running"
    );
}

#[test]
#[ignore = "requires a connected board"]
fn timestamps_are_strictly_monotonic() {
    let session = session();
    assert_eq!(session.analysis.non_monotonic, 0, "backwards timestamps");
    assert_eq!(session.analysis.duplicates, 0, "duplicate timestamps");
}

#[test]
#[ignore = "requires a connected board"]
fn no_packets_are_malformed() {
    let session = session();
    assert_eq!(
        session.analysis.malformed, 0,
        "malformed notifications: {:?}",
        session.capture.malformed
    );
}

/// Drops are legitimate under backpressure — that is what the lossy send is for
/// — but a drop on an otherwise idle link means the queue is undersized or the
/// notification task is not keeping up.
#[test]
#[ignore = "requires a connected board"]
fn an_idle_link_drops_nothing() {
    let session = session();
    assert_eq!(
        session.analysis.gaps, 0,
        "{} timestamp gaps on an idle link; each is a whole packet of samples",
        session.analysis.gaps
    );
}

#[test]
#[ignore = "requires a connected board"]
fn packets_carry_the_configured_number_of_samples() {
    let session = session();
    let full = session.config.samples_per_packet;
    let sizes = &session.capture.packet_sizes;
    assert!(!sizes.is_empty(), "no packets arrived");

    // The last packet of a run can be short: the buffer is flushed on stop.
    let full_count = sizes.iter().filter(|&&size| size == full).count();
    assert!(
        full_count as f64 >= 0.9 * sizes.len() as f64,
        "expected {full} samples per packet; got sizes {:?}",
        {
            let mut seen: Vec<_> = sizes.clone();
            seen.sort_unstable();
            seen.dedup();
            seen
        }
    );
    assert!(
        sizes.iter().all(|&size| size <= full),
        "a packet carried more than the configured {full} samples"
    );
}

#[test]
#[ignore = "requires a connected board"]
fn notification_rate_is_close_to_target() {
    let session = session();
    let expected = session.config.packets_per_second();
    let error = (session.analysis.packets_per_second - expected).abs() / expected;
    assert!(
        error < 0.15,
        "{:.1} packets/s against an expected {expected:.1}",
        session.analysis.packets_per_second
    );
}

/// The `0x7F` report must agree with what the firmware logged at boot: two
/// independent paths to the same compile-time constants.
#[test]
#[ignore = "requires a connected board"]
fn the_device_reports_the_rates_it_was_built_with() {
    let session = session();
    let reported = session
        .reported
        .expect("device did not answer the test-mode query; is this a test-mode build?");

    assert_eq!(reported.adc_rate_hz, session.config.adc_hz);
    assert_eq!(reported.report_rate_hz, session.config.report_hz);
    assert_eq!(
        reported.samples_per_packet as usize,
        session.config.samples_per_packet
    );
}

// ---------------------------------------------------------------------------
// Waveforms: does the generated signal survive the chain?
// ---------------------------------------------------------------------------

/// A tone well inside the passband must come back at the right frequency and
/// the right amplitude. This is the end-to-end check on the resampler: naive
/// sample-dropping would still produce a plausible-looking line.
#[test]
#[ignore = "requires a connected board"]
fn a_sine_survives_the_resampler() {
    let config = session().config;
    // Stay an order of magnitude below Nyquist so the box filter's rolloff is
    // not what is being measured.
    let tone_hz = (config.report_hz as f64 / 20.0).clamp(1.0, 5.0);

    let capture = with_device(|device| {
        Box::pin(async move {
            device.set_waveform(Waveform::Sine).await?;
            device.set_parameter(proto::SUB_SET_AMPLITUDE, 20.0).await?;
            device.set_parameter(proto::SUB_SET_OFFSET, 0.0).await?;
            device
                .set_parameter(proto::SUB_SET_FREQUENCY, tone_hz as f32)
                .await?;
            device.set_parameter(proto::SUB_SET_NOISE, 0.0).await?;
            device.restart_waveform().await?;
            device.record(10.0, Duration::from_millis(400)).await
        })
    });

    let analysis = analyse(&capture, config.report_hz);
    assert!(analysis.sample_count > 100, "too few samples to judge");

    let found = dominant_frequency(&capture.samples, config.report_hz);
    assert!(
        (found - tone_hz).abs() / tone_hz < 0.1,
        "asked for {tone_hz} Hz, strongest component was {found:.3} Hz"
    );

    let amplitude = correlate_tone(&capture.samples, tone_hz);
    assert!(
        (amplitude - 20.0).abs() < 4.0,
        "asked for a 20 kg amplitude, recovered {amplitude:.2} kg"
    );
}

/// A constant load must be flat. Averaging N samples divides white noise by
/// sqrt(N), so a decimating build should be *quieter* than a ratio-1 one — but
/// the assertion only needs it to be quiet.
#[test]
#[ignore = "requires a connected board"]
fn a_constant_load_is_flat() {
    let config = session().config;

    let capture = with_device(|device| {
        Box::pin(async move {
            device.set_waveform(Waveform::Constant).await?;
            device.set_parameter(proto::SUB_SET_OFFSET, 25.0).await?;
            device.set_parameter(proto::SUB_SET_NOISE, 0.0).await?;
            device.restart_waveform().await?;
            device.record(5.0, Duration::from_millis(400)).await
        })
    });

    let analysis = analyse(&capture, config.report_hz);
    let span = analysis.load_max_kg - analysis.load_min_kg;
    assert!(
        span < 1.0,
        "a noiseless constant load spanned {span:.3} kg ({:.2} .. {:.2})",
        analysis.load_min_kg,
        analysis.load_max_kg
    );
}

/// Every waveform must at least generate a stream: a selector the firmware
/// rejects, or a generator that panics, shows up as silence.
#[test]
#[ignore = "requires a connected board"]
fn every_waveform_produces_samples() {
    let config = session().config;

    for waveform in [
        Waveform::Constant,
        Waveform::Sine,
        Waveform::Ramp,
        Waveform::Step,
        Waveform::Chirp,
        Waveform::Hangboard,
        Waveform::Table,
        Waveform::CriticalForce,
    ] {
        let capture = with_device(move |device| {
            Box::pin(async move {
                device.set_waveform(waveform).await?;
                device.restart_waveform().await?;
                device.record(2.0, Duration::from_millis(300)).await
            })
        });

        let analysis = analyse(&capture, config.report_hz);
        assert!(
            analysis.sample_count > 50,
            "{}: only {} samples in 2 s",
            waveform.name(),
            analysis.sample_count
        );
        assert_eq!(
            analysis.malformed,
            0,
            "{}: malformed packets",
            waveform.name()
        );
        assert!(
            analysis.load_min_kg.is_finite() && analysis.load_max_kg.is_finite(),
            "{}: produced a non-finite load",
            waveform.name()
        );
    }
}

/// The critical-force protocol is 7 s of pull and 3 s of rest. Over 22 s the
/// load must both rise well above rest and return to it at least once, which
/// catches a generator stuck at one level.
#[test]
#[ignore = "requires a connected board"]
fn critical_force_alternates_between_pull_and_rest() {
    let config = session().config;

    let capture = with_device(|device| {
        Box::pin(async move {
            device.set_waveform(Waveform::CriticalForce).await?;
            device.set_parameter(proto::SUB_SET_AMPLITUDE, 45.0).await?;
            device.set_parameter(proto::SUB_SET_NOISE, 0.1).await?;
            device.restart_waveform().await?;
            device.record(22.0, Duration::from_millis(400)).await
        })
    });

    let analysis = analyse(&capture, config.report_hz);
    assert!(
        analysis.load_max_kg - analysis.load_min_kg > 20.0,
        "critical force spanned only {:.1} kg; expected a pull well above rest",
        analysis.load_max_kg - analysis.load_min_kg
    );

    // Rest periods are 3 of every 10 seconds, so a healthy capture spends a
    // meaningful fraction of its samples near the low end.
    let threshold = analysis.load_min_kg + 0.2 * (analysis.load_max_kg - analysis.load_min_kg);
    let resting = capture
        .samples
        .iter()
        .filter(|sample| sample.weight_kg < threshold)
        .count();
    let fraction = resting as f64 / capture.samples.len() as f64;
    assert!(
        (0.1..0.6).contains(&fraction),
        "{:.0}% of samples were at rest; expected roughly 30% for a 7s/3s protocol",
        fraction * 100.0
    );
}

// ---------------------------------------------------------------------------
// The split queue: control responses must not be evicted by measurements.
// ---------------------------------------------------------------------------

/// A battery poll *during* a measurement must be answered.
///
/// This is the case that used to be broken: one shared queue meant the lossy
/// measurement send could evict a queued control response, and the Tindeq app
/// polls battery while measuring. The queues are now separate and the
/// notification task prefers control, so the reply must arrive promptly even
/// with measurement traffic in flight.
#[test]
#[ignore = "requires a connected board"]
fn a_control_response_arrives_during_a_measurement() {
    let answered = with_device(|device| {
        Box::pin(async move {
            device.command(proto::CMD_START_MEASUREMENT).await?;
            tokio::time::sleep(Duration::from_millis(500)).await;

            let mut answers = 0;
            for _ in 0..5 {
                let reply = device
                    .request(
                        proto::CMD_SAMPLE_BATTERY,
                        |notification| {
                            matches!(notification, Notification::Command(body) if body.len() == 4)
                        },
                        Duration::from_secs(3),
                    )
                    .await?;
                if reply.is_some() {
                    answers += 1;
                }
                tokio::time::sleep(Duration::from_millis(300)).await;
            }
            device.command(proto::CMD_STOP_MEASUREMENT).await?;
            Ok(answers)
        })
    });

    assert_eq!(
        answered, 5,
        "only {answered}/5 battery polls were answered while measuring; a control \
         response is being dropped or starved behind measurement traffic"
    );
}

/// Measurement must survive a control command rather than being disturbed by
/// it: the streams share a notification task, and a reply must not cost samples.
#[test]
#[ignore = "requires a connected board"]
fn measurements_continue_across_a_control_command() {
    let config = session().config;

    let capture = with_device(|device| {
        Box::pin(async move {
            device.set_waveform(Waveform::Sine).await?;
            device.restart_waveform().await?;
            device.command(proto::CMD_START_MEASUREMENT).await?;
            tokio::time::sleep(Duration::from_millis(300)).await;

            // Poll battery repeatedly while recording.
            for _ in 0..4 {
                device.command(proto::CMD_SAMPLE_BATTERY).await?;
                tokio::time::sleep(Duration::from_millis(200)).await;
            }
            let capture = device.record(6.0, Duration::from_millis(200)).await?;
            Ok(capture)
        })
    });

    let analysis = analyse(&capture, config.report_hz);
    assert_eq!(
        analysis.non_monotonic, 0,
        "control traffic disturbed the measurement timeline"
    );
    assert!(
        analysis.sample_count as f64 >= 0.8 * config.report_hz as f64 * 6.0,
        "only {} samples while polling battery; measurements are being starved",
        analysis.sample_count
    );
}

// ---------------------------------------------------------------------------
// Peak RFD. Previously accepted and silently dropped.
// ---------------------------------------------------------------------------

/// `0x67` must produce a `0x02` notification.
///
/// The regression this guards is silence: the opcode used to be decoded,
/// acknowledged at the ATT layer and then discarded, so an app waiting on `0x02`
/// waited forever with no error to display. Any well-formed answer is the fix;
/// the assertion on its *value* is the next test.
#[test]
#[ignore = "requires a connected board"]
fn a_peak_rfd_request_is_answered() {
    let answer = with_device(|device| {
        Box::pin(async move {
            // A steep, known rise to measure.
            device.set_waveform(Waveform::CriticalForce).await?;
            device.set_parameter(proto::SUB_SET_AMPLITUDE, 45.0).await?;
            device.set_parameter(proto::SUB_SET_NOISE, 0.0).await?;
            device.restart_waveform().await?;

            device
                .request(
                    proto::CMD_START_PEAK_RFD,
                    |notification| matches!(notification, Notification::RfdPeak(..)),
                    Duration::from_secs(10),
                )
                .await
        })
    });

    let Some(Notification::RfdPeak(kg_per_second, _)) = answer else {
        panic!("0x67 produced no 0x02 notification within 10 s");
    };
    assert!(
        kg_per_second.is_finite() && kg_per_second > 0.0,
        "peak RFD came back as {kg_per_second}"
    );
}

/// The number has to be right, not merely present.
///
/// Critical force rises from rest to `amplitude` in ~0.4 s through a raised
/// cosine, which peaks at `amplitude x pi / (2 x 0.4)` — about 177 kg/s at 45 kg.
/// A generous band, because the device measures a decimated, noisy version of
/// that curve, but tight enough to catch a slope computed over the wrong
/// baseline: differencing adjacent samples instead would read in the thousands.
#[test]
#[ignore = "requires a connected board"]
fn peak_rfd_matches_the_generated_slope() {
    let answer = with_device(|device| {
        Box::pin(async move {
            device.set_waveform(Waveform::CriticalForce).await?;
            device.set_parameter(proto::SUB_SET_AMPLITUDE, 45.0).await?;
            device.set_parameter(proto::SUB_SET_NOISE, 0.0).await?;
            device.restart_waveform().await?;

            device
                .request(
                    proto::CMD_START_PEAK_RFD,
                    |notification| matches!(notification, Notification::RfdPeak(..)),
                    Duration::from_secs(10),
                )
                .await
        })
    });

    let Some(Notification::RfdPeak(kg_per_second, _)) = answer else {
        panic!("no peak RFD notification");
    };
    assert!(
        (60.0..=400.0).contains(&kg_per_second),
        "a ~177 kg/s generated rise measured as {kg_per_second:.0} kg/s"
    );
}

/// A steady load develops no force, so the peak must not be some large number
/// invented out of noise — the failure mode a too-short slope baseline produces.
#[test]
#[ignore = "requires a connected board"]
fn a_constant_load_produces_almost_no_rfd() {
    let answer = with_device(|device| {
        Box::pin(async move {
            device.set_waveform(Waveform::Constant).await?;
            device.set_parameter(proto::SUB_SET_OFFSET, 25.0).await?;
            device.set_parameter(proto::SUB_SET_NOISE, 0.05).await?;
            device.restart_waveform().await?;

            device
                .request(
                    proto::CMD_START_PEAK_RFD,
                    |notification| matches!(notification, Notification::RfdPeak(..)),
                    Duration::from_secs(10),
                )
                .await
        })
    });

    let Some(Notification::RfdPeak(kg_per_second, _)) = answer else {
        panic!("no peak RFD notification");
    };
    assert!(
        kg_per_second < 40.0,
        "a constant load reported {kg_per_second:.0} kg/s of force development;          the slope is being computed over too short a baseline"
    );
}

// ---------------------------------------------------------------------------
// Device information.
// ---------------------------------------------------------------------------

#[test]
#[ignore = "requires a connected board"]
fn device_answers_the_standard_information_commands() {
    let (version, id, battery, factor) = with_device(|device| {
        Box::pin(async move {
            let version = device.app_version(Duration::from_secs(3)).await?;
            let id = device.progressor_id(Duration::from_secs(3)).await?;
            let battery = device.battery_mv(Duration::from_secs(3)).await?;
            let factor = device.calibration_factor(Duration::from_secs(3)).await?;
            Ok((version, id, battery, factor))
        })
    });

    assert!(version.is_some_and(|v| !v.is_empty()), "no app version");

    // The placeholder was twelve identical nibbles, shared by every unconfigured
    // board, and it contradicted the advertised name. A real ID is unique and the
    // name is formatted from it, so the two now agree by construction.
    let id = id.expect("no Progressor ID");
    assert_eq!(id.len(), 12, "expected six bytes of ID, got {id:?}");
    assert_ne!(
        id, "aaaaaaaaaaaa",
        "still reporting the placeholder device ID"
    );
    assert!(
        id.as_bytes().windows(2).any(|pair| pair[0] != pair[1]),
        "device ID {id} is a repeated byte, which is not a real serial"
    );
    assert!(
        battery.is_some_and(|mv| mv <= 6000),
        "no plausible battery reading"
    );
    assert!(
        factor.is_some_and(|f| f.is_finite() && f != 0.0),
        "no usable calibration factor"
    );
}

/// The reported battery must look like a working pack to an app.
///
/// A bench board has no battery, so the divider input floats — this one reported
/// 1492 mV. Apps read that as flat: they show a dead-battery indicator, and at
/// least one declines to start a measurement at all, so the device appears broken
/// for a reason that has nothing to do with the firmware under test. A test-mode
/// build substitutes a nominal pack.
///
/// The bound is deliberately the *app's* question — "is this battery usable?" —
/// not "did the substitution happen", so a real pack on a test-mode board passes
/// this test on its own merits.
#[test]
#[ignore = "requires a connected board"]
fn the_reported_battery_does_not_look_flat_to_an_app() {
    let battery = with_device(|device| {
        Box::pin(async move { device.battery_mv(Duration::from_secs(3)).await })
    })
    .expect("no battery reading");

    // Spelled out rather than imported from `crimpdeq_core`: this crate decodes
    // the wire format independently on purpose, and that extends to the numbers
    // it judges the device by. This is an app's threshold, not the firmware's.
    const FLAT_MV: u32 = 3300;

    assert!(
        battery >= FLAT_MV,
        "reported {battery} mV, at or below the {FLAT_MV} mV an app treats as \
         empty. A floating divider on a board with no pack must not be reported \
         verbatim"
    );
    assert!(
        battery <= 4500,
        "reported {battery} mV, above anything a single-cell LiPo reaches"
    );
}
