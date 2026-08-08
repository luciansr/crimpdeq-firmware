# RGB status LEDs

The `status-led` feature drives both indicators from the same status colour model:

| Indicator | Connection | Peripheral |
| --- | --- | --- |
| External WS2812-family RGB LED | data to XIAO D6 / P1.11; power to 3V3 and GND | PWM0 + EasyDMA, 800 kHz |
| XIAO built-in RGB LED | red P0.26, green P0.30, blue P0.06 | PWM1, three channels |

The external LED uses GRB wire order. The built-in LED channels are active-low, so their PWM duties are inverted. Both display the same boot, advertising, connection, measurement, battery, fault, and test-mode colours.

```bash
cargo build --release --no-default-features --features board-xiao-nrf52840,sensor-hx711,status-led
```

The status colour and animation policy lives in `crates/core/src/status.rs`; the Nordic-specific dual-output driver is `crates/boards/nrf52840-xiao/src/status_led.rs`.
