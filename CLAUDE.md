# Crimpdeq Firmware — Contributor & Agent Guide

Firmware for **Crimpdeq**, a portable digital force sensor for climbers, running
on an **ESP32-C3** and written in Rust (`no_std`, `embassy` async runtime). It
reads a load cell through a 24-bit ADC and streams calibrated weight
measurements over BLE using the [Tindeq Progressor API].

> `AGENTS.md` is a symlink to this file — keep guidance here.

[Tindeq Progressor API]: https://tindeq.com/progressor_api/

## Toolchain & environment

- Target: `riscv32imc-unknown-none-elf`.
- The build uses `build-std` (see `.cargo/config.toml`). CI builds and lints with
  **nightly**; formatting requires **nightly** `rustfmt` (unstable options in
  `rustfmt.toml`). Release binaries build on stable.
- Logging is via `defmt`/RTT. Enable it through `DEFMT_LOG` in
  `.cargo/config.toml` (e.g. `crimpdeq=debug`).

## Load-cell ADC backends (multi-sensor support)

The firmware supports three interchangeable load-cell ADCs. **Exactly one is
selected at compile time** via a Cargo feature, because each uses a different
peripheral and pin set and they cannot coexist:

| Feature (default `sensor-hx711`) | ADC     | Interface         | Driver                  |
|----------------------------------|---------|-------------------|-------------------------|
| `sensor-hx711`                   | HX711   | bit-banged 2-wire | `src/sensor/hx711.rs`   |
| `sensor-nau7802`                 | NAU7802 | I2C               | `src/sensor/nau7802.rs` |
| `sensor-ads1220`                 | ADS1220 | SPI               | `src/sensor/ads1220.rs` |

Selecting two, or none, fails the build with an explanatory `compile_error!`.

### Default pin assignments (ESP32-C3)

Set in `src/main.rs` where the active sensor is constructed — **adjust to match
your board wiring**.

- **HX711**: clock `GPIO5` (out), data `GPIO4` (in).
- **NAU7802**: `I2C0` — SDA `GPIO4`, SCL `GPIO5` (address `0x2A`).
- **ADS1220**: `SPI2` — SCLK `GPIO6`, MOSI `GPIO7`, MISO `GPIO10`; CS `GPIO5`,
  DRDY `GPIO4`.
- Battery voltage (all backends): `GPIO1` / `ADC1`.

## Build, flash, debug

Replace `<sensor>` with `sensor-hx711` (default), `sensor-nau7802`, or
`sensor-ads1220`.

```bash
# Build (default = HX711)
cargo build --release
# Build a specific sensor backend
cargo build --release --no-default-features --features <sensor>

# Flash + run with RTT logs over a probe (probe-rs runner, see .cargo/config.toml)
cargo run --release --no-default-features --features <sensor>

# Flash over USB serial (espflash aliases in .cargo/config.toml)
cargo flash --release            # esp-hal/espflash
cargo bin                        # save-image -> crimpdeq.bin
cargo bin-merged                 # merged image (bootloader + app)
```

Debugging uses `probe-rs` (backtraces are enabled via `force-frame-pointers`).
Releases publish one image per sensor: `crimpdeq-<sensor>.bin` and
`crimpdeq-<sensor>-merged.bin`.

## Architecture

- `src/main.rs` — startup, peripheral init, compile-time sensor construction, and
  the async tasks: `measurement_task` (drives the load cell), `battery_voltage_task`,
  `deep_sleep_task`, plus BLE advertising/GATT handling.
- `src/sensor/mod.rs` — the [`LoadCell`] trait plus `ActiveLoadCell`, the concrete
  type of the selected backend, and `SensorError`.
- `src/sensor/{hx711,nau7802,ads1220}.rs` — the per-ADC drivers.
- `src/calibration.rs` — sensor-agnostic calibration: least-squares fit of the
  calibration factor and its persistence to flash.
- `src/progressor.rs` — Tindeq Progressor protocol (`ControlOpCode`,
  `ResponseCode`, `DataPoint`) and `DeviceState`.
- `src/ble.rs` — BLE advertising and the GATT server.

### The `LoadCell` abstraction

`measurement_task` is written against `ActiveLoadCell` and never mentions a
specific ADC. A backend only implements the sensor-specific pieces — access to
its `CalibrationStore`, tare-offset accessors, a single `read_raw_sample`, and
`power_up`/`power_down`. Taring, calibrated reads, calibration-point capture and
unit conversion are provided as default methods on the trait.

**Calibration model:** every backend reports a tared raw integer; weight is
`raw_tared * calibration_factor / 1000.0` (kg), so the factor maps raw counts to
grams. The persisted blob is byte-compatible with the original HX711-only
firmware (HX711 devices keep their calibration across upgrades); each backend
tags its blob with a distinct magic so a factor written by one ADC is ignored
after flashing a different backend onto the same board.

### Adding a new sensor

1. Add a `src/sensor/<name>.rs` driver struct that implements `LoadCell`
   (implement the required methods; reuse the default calibration/taring logic).
2. Add a `sensor-<name>` Cargo feature and wire it into the feature guards,
   module declarations and `ActiveLoadCell` alias in `src/sensor/mod.rs`.
3. Add a distinct storage magic in `src/calibration.rs`.
4. Construct it in `src/main.rs` under `#[cfg(feature = "sensor-<name>")]`.
5. Add the feature to the CI and release workflow matrices.

## Conventions & checks

Before committing, run the same checks CI runs — for **each** sensor feature:

```bash
cargo +nightly fmt --all -- --check
for f in sensor-hx711 sensor-nau7802 sensor-ads1220; do
  cargo +nightly build   --release --no-default-features --features "$f" || break
  cargo +nightly clippy  --release --no-default-features --features "$f" -- -D warnings || break
done
```

- Keep imports grouped Std/External/Crate (`rustfmt.toml`); `taplo` formats TOML.
- Clippy runs with `-D warnings` — keep it clean.
- Do not commit build artifacts (`crimpdeq*.bin`, `target/`).
