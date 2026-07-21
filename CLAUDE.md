# Crimpdeq Firmware — Contributor & Agent Guide

Firmware for **Crimpdeq**, a portable digital force sensor for climbers, running on
an **ESP32-C3** and written in Rust (`no_std`, `embassy` async runtime). It reads a
load cell through a 24-bit ADC and streams calibrated weight measurements over BLE
using the [Tindeq Progressor API].

> `AGENTS.md` is a symlink to this file — keep guidance here.

[Tindeq Progressor API]: https://tindeq.com/progressor_api/

## Workspace layout

This is a two-crate Cargo workspace. The **repo root defaults to the host target**,
so `cargo test` from the root "just works" with no flags:

- **`crates/firmware`** — the firmware binary (`package = crimpdeq`). `no_std`/`no_main`,
  built for `riscv32imc-unknown-none-elf`. Depends on `esp-hal`, `trouble-host`,
  `embassy`, and on `crimpdeq-core`. Its own `crates/firmware/.cargo/config.toml` sets
  the chip target, linker flags and the `probe-rs` runner, so building and flashing are
  natural from that directory.
- **`crates/core`** (`package = crimpdeq-core`) — hardware-agnostic logic, unit-tested
  on the host. It is `no_std` in normal builds (`#![cfg_attr(not(test), no_std)]`) but
  compiles and tests on the host, so it carries no `esp-hal`/`trouble-host`/`embassy`/
  `defmt` dependency. The firmware plugs concrete hardware types in; tests plug mocks in.
  Logic is extracted here **as the firmware adopts it** — nothing is mirrored that the
  firmware doesn't use.

Build profiles (`[profile.*]`) live in the **root** `Cargo.toml`: Cargo ignores profiles
declared in a non-root workspace member, so keeping them at the root is what actually
applies the firmware's release optimization settings.

## Why `no_std` / `no_main`

The firmware runs bare-metal on the ESP32-C3 — there is no operating system, so there is
no `std` (no files, threads, or OS allocator) and no OS-provided `main` entry point.
`#![no_std]` opts out of the standard library; `#![no_main]` lets `esp-rtos`/`embassy`
provide the real entry point. These are **required** for embedded and must stay. Because
`std` is unavailable, host unit tests can't live in the firmware crate — that is exactly
why host-testable logic lives in `crates/core`, which is `std` under `cfg(test)`.

## Toolchain, build, test

- CI builds/lints the firmware with **nightly** (`.cargo/config.toml` uses build-std);
  formatting needs **nightly** `rustfmt` (unstable options in `rustfmt.toml`). Release
  binaries build on **stable** (the `[unstable]` config is ignored there, so the firmware
  links the precompiled riscv `rust-std`).
- The firmware target and embedded link flags live in `crates/firmware/.cargo/config.toml`,
  scoped to that directory so they don't leak into host builds at the root.
- Logging is `defmt`/RTT; enable via `DEFMT_LOG` in `crates/firmware/.cargo/config.toml`.

```bash
# Host unit tests for the core logic (from the repo root — no flags)
cargo test

# Firmware: build / flash from the firmware crate
cd crates/firmware
cargo +nightly build --release
cargo +nightly run --release            # flash + RTT logs via probe-rs

# Format check (as CI runs it), from the repo root
cargo +nightly fmt --all -- --check
```

## Boards

The target board is selected at compile time by a mutually-exclusive `board-*` feature; the
default is the ESP32-C3 DevKit (the original Crimpdeq wiring). `crates/firmware/src/board.rs`
is the single place GPIOs are named.

| Board                  | Feature                | HX711 clock / data | Battery ADC pin |
| ---------------------- | ---------------------- | ------------------ | --------------- |
| ESP32-C3 DevKit        | `board-esp32c3-devkit` | GPIO5 / GPIO4      | GPIO1           |
| Seeed XIAO ESP32-C3    | `board-xiao-esp32c3`   | GPIO5 / GPIO4      | A1 (GPIO3)      |

Both boards expect the same battery voltage divider (`R1 = 33 kΩ`, `R2 = 10 kΩ`); GPIO1 is not
broken out on the XIAO, so its divider feeds A1 instead.

```bash
cargo +nightly build --release                                             # DevKit (default)
cargo +nightly build --release --no-default-features --features board-xiao-esp32c3
```

## Sensors

The load-cell ADC is selected at compile time by a mutually-exclusive `sensor-*` feature; the
default is the bit-banged HX711 (upstream behavior). `crates/firmware/src/sensor.rs` resolves
the concrete driver and the BLE packet size; register-based drivers live in
`crates/core::sensor` (host-tested with a mock bus).

| Sensor  | Feature          | Bus  | Firmware pins                          | Rate feature(s)                          | Samples/packet |
| ------- | ---------------- | ---- | -------------------------------------- | ---------------------------------------- | -------------- |
| HX711   | `sensor-hx711`   | GPIO | clk GPIO5, data GPIO4                   | fixed (~80 Hz)                           | 5              |
| NAU7802 | `sensor-nau7802` | I2C  | SDA GPIO6, SCL GPIO7                    | `nau-rate-80` (default) / `nau-rate-320` | 5 / 20         |
| ADS1220 | `sensor-ads1220` | SPI  | SCK 8, MISO 9, MOSI 10, CS 4, DRDY 5   | `ads-rate-90` (default) / `ads-rate-1000` | 5 / 22        |

The ADS1220 is wired ratiometrically (reference = bridge excitation on REFP0/REFN0). Faster rates
pack more samples per BLE packet so the radio wakes less often, while each packet still fits inside
a single ATT notification (no L2CAP fragmentation).

```bash
# NAU7802 at 320 SPS on the XIAO
cargo +nightly build --release --no-default-features \
  --features board-xiao-esp32c3,sensor-nau7802,nau-rate-320
# ADS1220 at 1000 SPS on the XIAO
cargo +nightly build --release --no-default-features \
  --features board-xiao-esp32c3,sensor-ads1220,ads-rate-1000
```

## Hardware / wiring

Connection manuals (LiPo + switch + ESP32-C3 + ADC + load cell + battery divider) live
in [`docs/hardware/`](docs/hardware/README.md).

## Roadmap (multi-sensor support)

Delivered as a stack of small branches off `main`, **restructure first**:

1. **`feat/workspace`** (this branch) — move the firmware into `crates/firmware`, add the
   host-testable `crates/core` crate, and bootstrap it with the smallest real extraction
   (`battery::battery_mv_from_adc`, which the firmware's battery task now calls). CI splits
   into a host `core` job (flag-free `cargo test`) and a chip `firmware` job. Firmware
   behavior is unchanged.
2. **`feat/core-calibration`** — extract the load-cell `calibration` logic (least-squares
   fit, raw→kg conversion, and the persisted blob over `embedded-storage`) into
   `crates/core` with host tests; the firmware's HX711 driver delegates to it. Behavior
   identical.
3. **`feat/board-features`** — board selection via features: `board-esp32c3-devkit`
   (default, original wiring) and `board-xiao-esp32c3`. A `board` module is the single
   place GPIOs are named.
4. **`feat/sensor-nau7802`** — introduce a `LoadCell` trait and a NAU7802 (I2C) driver in
   core with mock-I2C tests; the firmware dispatches on the selected sensor. Compile-time
   sample rate (`nau-rate-80`/`nau-rate-320`).
5. **`feat/sensor-ads1220`** — ADS1220 (SPI) driver with a ratiometric reference + mock-SPI
   tests; compile-time sample rate (`ads-rate-90`/`ads-rate-1000`).

Each sensor is selected at compile time by a mutually-exclusive `sensor-*` feature and each
board by a `board-*` feature; the default build stays DevKit + HX711 (upstream behavior).
The bit-banged HX711 stays a firmware-native driver (its microsecond timing, critical
sections and readiness timeout are device-specific); only its calibration lives in core.

## Conventions

- Keep imports grouped Std/External/Crate (`rustfmt.toml`); `taplo` formats TOML.
- Clippy runs with `-D warnings`.
- Do not commit build artifacts (`crimpdeq*.bin`, `target/`).
