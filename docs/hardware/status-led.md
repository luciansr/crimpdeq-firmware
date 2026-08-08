# RGB status LEDs

The `status-led` feature drives both indicators from the same status colour model:

| Indicator | Connection | Peripheral |
| --- | --- | --- |
| External WS2812-family RGB LED | data to XIAO D6 / P1.11; power to 3V3 and GND | PWM0 + EasyDMA, 800 kHz |
| XIAO built-in RGB LED | red P0.26, green P0.30, blue P0.06 | PWM1, three channels |

The external LED uses GRB wire order. The built-in LED channels are active-low. Both display the same boot, advertising, connection, measurement, battery, fault, and test-mode colours.

Power the external LED from **3V3, not 5 V**. The XIAO drives 3.3 V logic, and a WS2812 running at 5 V wants data above 0.7 × VDD = 3.5 V to read a `1` — so a 5 V part sees no valid bits at all and sits in whatever state it powered up in.

## PWM polarity — read this before changing either driver

nRF PWM carries the waveform polarity in the **most significant bit** of each sample, and `embassy_nrf::pwm::DutyCycle` names the two cases from the *counter's* point of view rather than the waveform's:

| Constructor | MSB | Output is high while… | Low for |
| --- | --- | --- | --- |
| `DutyCycle::normal(v)` | `0` | the counter is **at or above** `v` | `v` of the period's ticks |
| `DutyCycle::inverted(v)` | `1` | the counter is **below** `v` | the remainder |

Both drivers had this backwards, and it shipped, because a sample is legal either way — nothing errors, nothing warns, and no host test can reach what the peripheral does with the value. See [`ISSUES.md`](../../ISSUES.md) §6.

- **External LED:** every frame word needs the polarity bit (`ws2812::INVERTED`). Without it a "375 ns high pulse" is 375 ns *low*, and the 80 µs latch window is held *high*, so the part never decodes a frame. `ws2812.rs` has `const` assertions enforcing the bit and the tick counts.
- **Built-in LED:** the channels are active-low and `normal(v)` is low for `v` ticks, so the duty value **is** the brightness. Pre-inverting it (`255 - v`) inverts twice and shows every colour's complement.

## Checking an LED

Use the bench diagnostic rather than the firmware. It needs no BLE, no sensor and no console, and returns itself to the bootloader when done:

```bash
cargo run -p crimpdeq-hil --bin flash -- --bin led-self-test
```

Three passes of: built-in RGB (red/green/blue/white, no wiring needed), a dark gap, then the external LED through the same PWM0/EasyDMA path and the same encoder the firmware uses. `src/bin/led_self_test.rs`'s module docs carry the diagnosis order for the external LED, each step written so it rules out the next.

```bash
cargo build --release --no-default-features --features board-xiao-nrf52840,sensor-hx711,status-led
```

The status colour and animation policy lives in `crates/core/src/status.rs`; the wire format is `crates/boards/nrf52840-xiao/src/ws2812.rs`, and the Nordic-specific dual-output driver is `crates/boards/nrf52840-xiao/src/status_led.rs`.
