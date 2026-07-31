# Crimpdeq BLE test client

A host-side client that connects to the firmware over BLE, drives the Tindeq
Control Point, decodes the Data Point notification stream, and reports on what
actually arrived rather than what was supposed to.

It exists because the interesting failures — a report rate that is not what you
configured, timestamps that drift, packets silently dropped under BLE
backpressure, a waveform that aliases through the resampler — are all invisible
in a phone app. The app just draws a line.

## Install

```bash
pip install -r requirements.txt
```

Only `bleak` is needed. The spectral checks are a direct one-bin correlation, so
there is no numpy/scipy dependency.

## Use

```bash
# Is it advertising?
python crimpdeq_client.py scan

# Version, ID, battery, calibration factor, and whether it is a test-mode build
python crimpdeq_client.py info

# Record 10 s and analyse
python crimpdeq_client.py measure --seconds 10

# Feed a 3 Hz sine and confirm the frequency survives the resampler
python crimpdeq_client.py waveform --shape sine --frequency 3 --amplitude 20 --offset 0
python crimpdeq_client.py measure --seconds 20 --frequency 3 --csv sine.csv

# Simulate a critical-force test: 7 s pulls, 3 s rests, decaying force
python crimpdeq_client.py waveform --shape critical-force --amplitude 45 --noise 0.3

# Sweep every waveform at this build's rates, as a markdown table
python crimpdeq_client.py matrix
```

Add `--address AA:BB:CC:DD:EE:FF` to skip scanning, or `--name` to change the
advertised-name prefix it matches (default `Progressor`).

## What `measure` reports

```
  samples              800
  packets              160 (16.0/s, 5.0 samples each)
  observed report rate 80.00 Hz  (configured 80 Hz, error +0.00%)
  timestamp spacing    12500.0 us mean, 12500..12500 us range
  timestamp jitter     0.00 us stdev
  monotonicity         0 backwards, 0 duplicate stamps
  gaps (dropped)       0
  malformed packets    0
  load                 -19.98 .. 19.99 kg (mean 0.01)
```

- **observed report rate** is computed from the device's own timestamps, not from
  arrival times, so it measures the firmware's clock rather than the BLE link.
- **jitter** is the spread of the *regular* steps only. A genuinely dropped packet
  is counted as a gap, not as jitter — lumping them together hides both.
- **gaps** counts timestamp steps larger than 1.5× the nominal period. The
  firmware drops packets rather than stalling acquisition when BLE cannot keep up,
  precisely so that loss shows here instead of silently compressing time. A gap is
  always a whole packet — the queue holds packets, not samples — so one drop costs
  `samples/packet` samples, 22–62.5 ms depending on the rate. The queue absorbs
  ~500 ms of stall before any of that happens, and gaps are never a BLE
  transmission failure: the link layer retries those invisibly.
- Zero jitter is expected and correct: timestamps are derived from the resampler's
  output-sample counter, not read from a clock.

## The rate matrix

The ADC and report rates are compile-time features, so one flashed build is one
row. Flash, run `matrix`, record the row, reflash with the next pair:

| ADC | Report | Ratio | Build features |
| --- | ------ | ----- | -------------- |
| 80 | 80 | 1 | `test-mode` |
| 320 | 80 | 4 | `test-mode,mock-rate-320,report-rate-80` |
| 320 | 160 | 2 | `test-mode,mock-rate-320,report-rate-160` |
| 320 | 320 | 1 | `test-mode,mock-rate-320` |
| 250 | 125 | 2 | `test-mode,mock-rate-250,report-rate-125` |
| 1000 | 250 | 4 | `test-mode,mock-rate-1000,report-rate-250` |
| 1000 | 500 | 2 | `test-mode,mock-rate-1000,report-rate-500` |
| 1000 | 40 | 25 | `test-mode,mock-rate-1000,report-rate-40` |
| 1000 | 80 | 12.5 | **rejected at build time** |

Each prefixed with `--no-default-features --features board-xiao-esp32c3,`.

The 1000 → 80 row is not buildable on purpose: the report rate must divide the ADC
rate exactly, and the compiler says so with a message naming the rates that do
work.

## Waveforms

| Shape | What it is for |
| ----- | -------------- |
| `constant` | Baseline; the quietest signal, best for taring |
| `sine` | Frequency response, amplitude accuracy |
| `ramp` | Linearity, sawtooth discontinuity handling |
| `step` | Settling, edge response |
| `chirp` | Frequency sweep — confirms nothing aliases across the band |
| `hangboard` | Rise, plateau with tremor, release, rest |
| `critical-force` | 7 s pulls / 3 s rests, force decaying across 24 reps |
| `table` | Replay of an embedded captured curve |

All parameters are settable live over the vendor opcode `0x7F`, which exists only
in `test-mode` builds — in any other build it is an unknown opcode and is ignored.
