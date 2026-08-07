# Building and flashing the XIAO nRF52840

This branch targets the Seeed Studio XIAO nRF52840 and XIAO nRF52840 Sense.

## Prerequisites

- Stable Rust with the `thumbv7em-none-eabihf` target
- LLVM/Clang, including libclang and its C resource headers (required by Nordic's generated bindings)
- `probe-rs` and an SWD probe for the verified flashing route

```bash
rustup target add thumbv7em-none-eabihf
cargo install probe-rs-tools --locked
```

On Windows, install the full LLVM package. If libclang is not found automatically, set `LIBCLANG_PATH` to the directory containing `libclang.dll`. A DLL-only Python package is insufficient unless Clang can also find standard C headers.

## Build

The default image uses the HX711 and drives both RGB indicators:

```bash
cd crates/firmware
cargo build --release
```

Other useful builds:

```bash
cargo build --release --no-default-features --features board-xiao-nrf52840,sensor-nau7802,nau-rate-320
cargo build --release --no-default-features --features board-xiao-nrf52840,sensor-ads1220,ads-rate-1000
cargo build --release --no-default-features --features board-xiao-nrf52840,test-mode,status-led
```

The ELF is written to `target/thumbv7em-none-eabihf/release/crimpdeq` at the repository root.

## Flash with SWD

Connect an external J-Link, CMSIS-DAP, or other probe supported by `probe-rs`:

| Probe | XIAO |
| --- | --- |
| SWDIO | SWDIO pad |
| SWCLK | SWCLK pad |
| GND | GND |
| VTref | 3V3 |

Power the XIAO from USB-C or the probe as appropriate for the probe; do not connect two conflicting power sources.

From `crates/firmware`:

```bash
cargo run --release
```

Or flash an existing ELF:

```bash
probe-rs run --chip nRF52840_xxAA ../../target/thumbv7em-none-eabihf/release/crimpdeq
```

RTT logging is controlled by `DEFMT_LOG` in `.cargo/config.toml`, or for one invocation:

```bash
DEFMT_LOG=info cargo run --release
```

## Factory bootloader layout

The linker deliberately preserves the XIAO's factory MBR, S140 image, and UF2 bootloader:

| Region | Use |
| --- | --- |
| `0x00000..0x26FFF` | Factory MBR and S140 image |
| `0x27000..0xF2FFF` | Crimpdeq application |
| `0xF3000..0xF3FFF` | Calibration storage |
| `0xF4000..0xFFFFF` | Factory bootloader and settings |

Do not mass-erase the chip unless you intend to reinstall the factory bootloader. Normal ELF downloads only program the application sections and leave the other regions intact.

The release workflow emits ELF, Intel HEX, and raw binary images. The SWD route above is the tested path for this initial port; bench-test BLE, battery readings, sleep, and the selected ADC before treating an image as production-ready.
