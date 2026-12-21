# RGB status LEDs

Two indicators, **one cargo feature each**, because each is its own peripheral, its own pins and its own brightness:

| Indicator | Feature | Connection | Peripheral | Brightness |
| --- | --- | --- | --- | --- |
| XIAO built-in RGB LED | `status-led-onboard` | red P0.26, green P0.30, blue P0.06 | PWM1, three channels | 255/255 flashing, 64/255 steady |
| External WS2812-family RGB LED | `status-led-external` | data to XIAO D6 / P1.11; power to 3V3 and GND | PWM0 + EasyDMA, 800 kHz | 24/255 |

`status-led` enables both, and is the historical name. Enabling neither is also valid: `crimpdeq_core::status` is unconditional, so the application uses `platform::NoIndicator` rather than a `#[cfg]` at every call site.

The external LED uses GRB wire order. The built-in LED channels are active-low. Both display the same boot, advertising, connection, measurement, battery, fault, and test-mode colours.

## What it shows

| State | Light |
| --- | --- |
| Waiting for a connection | blue, 100 ms flash every second |
| Connected, not measuring | green, 100 ms flash every second |
| Measuring | stays lit, green → yellow → red with load |
| Low battery | amber, double blink |

Waiting states flash because the light would otherwise be one of the larger draws on the battery. Being dark nine tenths of the time is the saving, so the built-in LED flashes at full brightness, and its PWM is switched off in between. The timing is `FLASH_PERIOD_FRAMES` and `FLASH_ON_FRAMES` in `crates/core/src/status.rs`; the brightness is `FLASH_BRIGHTNESS` and `STEADY_BRIGHTNESS` in `onboard_light.rs`.

## Which to build

**A production board that fits only the built-in LED should build `status-led-onboard`, not `status-led`.** Nothing breaks if the external feature is on with no LED attached — PWM0 disables itself between frames and the pin idles low — but the image still carries the WS2812 encoder, holds PWM0, and drives an 800 kHz waveform into open air thirty times a second.

The brightness numbers above are why the split matters most. The external LED is capped at 24/255 because an addressable part at full white draws more than the rest of the board put together; the built-in channels are resistor-limited and have no such problem. They shared one cap until the lights became separate types, which meant that on a board with **no external LED fitted**, the only indicator present was dimmed to under a tenth of its range for the sake of a part that was not there.

Each light applies its own brightness inside its own `RgbTarget::show`, so this cannot regress by someone adding a third light.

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
# Both lights
cargo build --release --no-default-features --features board-xiao-nrf52840,sensor-hx711,status-led
# Production: the built-in LED only
cargo build --release --no-default-features --features board-xiao-nrf52840,sensor-hx711,status-led-onboard
```

## Where the code is

| Layer | File | Host-tested |
| --- | --- | --- |
| Colours and animation | `crates/core/src/status.rs` | yes |
| Status → colour, the test-mode overlay, driving one or two lights | `crates/core/src/platform/light.rs` | yes |
| WS2812 wire format and its polarity assertions | `crates/boards/nrf52840-xiao/src/ws2812.rs` | no — `const` assertions only |
| The external light | `crates/boards/nrf52840-xiao/src/ws2812_light.rs` | no |
| The built-in light | `crates/boards/nrf52840-xiao/src/onboard_light.rs` | no |

The dividing line is what a laptop can run. The phase animation and the test-mode overlay used to live in the board's PWM driver, three layers below anything a host test could reach — which is the exact shape of [`ISSUES.md`](../../ISSUES.md) §6, where the heavily tested colour model was innocent and the untested code below it was at fault. They are in `light.rs` now.
