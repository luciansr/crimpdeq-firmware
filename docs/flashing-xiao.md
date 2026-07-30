# Flashing and monitoring a Seeed XIAO ESP32-C3

Two routes. **Use `espflash` on a bare XIAO over USB-C** — it needs no extra
hardware and it gives you `defmt` logs over the same cable. `probe-rs` is worth
setting up only if you want breakpoints and single-stepping.

---

## Recommendation, briefly

| | `espflash` | `probe-rs` |
| --- | --- | --- |
| Extra hardware | none | none (uses built-in USB Serial/JTAG) |
| `defmt` logs | yes, `--log-format defmt` | yes, over RTT |
| Debugging | no | yes — breakpoints, halt, memory |
| Reliability on a bare XIAO | high | occasionally needs a manual reset |
| Setup | one crate | one crate + USB driver on Windows |

The C3's built-in USB Serial/JTAG **does** expose a debug interface, so `probe-rs`
can work over plain USB-C without an external probe. It is just fussier: it likes
to be attached while the chip is in a known state, and on Windows it needs the
WinUSB driver bound to the JTAG interface.

---

## Route 1 — `espflash` (recommended)

### Install

```bash
cargo install espflash
```

### Flash and monitor

The repo already defines a `cargo flash` alias in
[`crates/firmware/.cargo/config.toml`](../crates/firmware/.cargo/config.toml):

```bash
cd crates/firmware
cargo +nightly build --release --no-default-features --features board-xiao-esp32c3,test-mode,status-led
cargo flash --release --monitor
```

Or in one step, being explicit:

```bash
espflash flash --chip esp32c3 --monitor --log-format defmt \
  ../../target/riscv32imc-unknown-none-elf/release/crimpdeq
```

`--log-format defmt` is what makes the RTT log readable — without it you get raw
defmt frames.

### Turning logs on

Logging is compiled out by default. Edit `DEFMT_LOG` in
`crates/firmware/.cargo/config.toml`:

```toml
DEFMT_LOG = "info,crimpdeq=debug"
```

You must **rebuild** after changing it — `defmt` filters at compile time, not at
runtime. This is also what makes the test-mode banner appear:

```
ERROR ================================================
ERROR   TEST MODE - the load cell is SIMULATED.
ERROR   Readings are synthetic. Do NOT trust them.
ERROR ================================================
INFO  Pipeline: ADC 320 Hz -> report 80 Hz (ratio 4), 5 samples/packet, 16 packets/s
```

### Just a binary

```bash
cargo bin --release            # writes crimpdeq.bin
cargo bin-merged --release     # bootloader + partitions + app in one image
```

### If it will not connect

The XIAO has no BOOT/RESET buttons broken out on all revisions. To force the
bootloader manually: hold **BOOT**, tap **RESET**, release **BOOT**. If your board
has no buttons, `espflash` can usually reset it over USB by itself — try
`espflash flash --chip esp32c3 --before default-reset --after hard-reset`.

---

## Route 2 — `probe-rs` (for actual debugging)

The repo's `.cargo/config.toml` already sets `probe-rs` as the `cargo run` runner:

```toml
[target.riscv32imc-unknown-none-elf]
runner = "probe-rs run --chip esp32c3 --no-location --preverify --restore-unwritten --always-print-stacktrace"
```

So once it works:

```bash
cd crates/firmware
cargo +nightly run --release --no-default-features --features board-xiao-esp32c3,test-mode,status-led
```

flashes and streams `defmt` over RTT in one command.

### Install

```bash
cargo install probe-rs-tools --locked
```

### Windows driver — the step that trips people up

The C3 enumerates one USB device with two interfaces: a CDC serial port and a
JTAG interface. Windows binds a driver to the serial port automatically but leaves
the JTAG interface unclaimed, and `probe-rs` cannot open it.

1. Install [Zadig](https://zadig.akeo.ie/).
2. **Options → List All Devices.**
3. In the dropdown pick **USB JTAG/serial debug unit (Interface 2)** — note
   *Interface 2*, not Interface 0, which is the serial port. Rebinding Interface 0
   will break `espflash`.
4. Choose **WinUSB** and click **Replace Driver**.

Then check it is visible:

```bash
probe-rs list
```

### If `probe-rs` cannot attach

- `--connect-under-reset` helps when the firmware immediately enters deep sleep
  (this one sleeps after 4 minutes idle, so it is usually not the issue).
- After a deep sleep the JTAG interface may be gone until the next reset — tap
  RESET and re-run.
- Getting `Error: Connecting to the chip was unsuccessful` right after a flash is
  normal if the app reset the USB peripheral; re-run the command.

---

## Watching it work without any app

With `--features status-led` the LED tells you the state at a glance:

| Colour | Meaning |
| ------ | ------- |
| White, fast blink | booting |
| **Magenta** | **test mode — the sensor is mocked** |
| Blue, slow breathing | advertising |
| Green, steady | connected, idle |
| Green → yellow → red | measuring; hue and brightness track the load |
| Amber, double blink | low battery |
| Red, double blink | fault |

A mocked 1 Hz sine makes the LED sweep green→red once a second, which is the
fastest way to confirm the whole acquisition chain is running with no phone and no
serial console.

Wiring is in [`hardware/status-led.md`](hardware/status-led.md).

---

## Quick reference

```bash
# Default build (DevKit + HX711), flash and monitor
cd crates/firmware
cargo flash --release --monitor

# Test mode on the XIAO with the status LED, via probe-rs
cargo +nightly run --release --no-default-features \
  --features board-xiao-esp32c3,test-mode,status-led

# Test mode at 1000 Hz acquisition reporting at 250 Hz, via espflash
cargo +nightly build --release --no-default-features \
  --features board-xiao-esp32c3,test-mode,mock-rate-1000,report-rate-250,status-led
cargo flash --release --monitor
```
