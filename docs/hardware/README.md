# Crimpdeq hardware / connection manuals

Crimpdeq is an ESP32-C3 reading a strain-gauge load cell through a 24-bit ADC and streaming
calibrated weight over BLE. This directory documents how to wire it.

- **Boards:** [ESP32-C3 DevKit](#board-esp32-c3-devkit) · [Seeed XIAO ESP32-C3](#board-seeed-xiao-esp32-c3)
- **Sensors:** [HX711](hx711.md) · [NAU7802](nau7802.md) · [ADS1220](ads1220.md)
- **Power:** [LiPo + switch + battery sensing](#power)

The firmware selects one board and one sensor at compile time
(`--features <board>,<sensor>`); see the [firmware guide](../../CLAUDE.md) for the feature list.

## Power

Crimpdeq runs from a single-cell **LiPo (3.7 V nominal, up to 4.2 V)**.

```
LiPo (+) ──[ slide switch ]──► board 5V / VBAT input
LiPo (−) ─────────────────────► board GND
```

- Put the **slide switch in series with the LiPo positive lead** so it fully disconnects the
  battery. The ESP32-C3's on-board regulator supplies 3.3 V to the logic and the ADC.
- Charge the LiPo with the board's USB charger (both the DevKit variants with a charger and the
  XIAO expose this) or an external TP4056-style charger — never charge through the switched-off
  rail.

### Battery voltage sensing

The firmware reads battery voltage through a resistor divider into an ADC1 pin and scales it in
[`crimpdeq_core::battery`](../../crates/core/src/battery.rs):

```
VBAT ──[ R1 = 33 kΩ ]──┬── ADC pin
                       │
                    [ R2 = 10 kΩ ]
                       │
                      GND
```

`V_battery = V_adc × (R1 + R2) / R2 = V_adc × 4.3`. Keep this exact ratio on both boards so the
conversion stays correct. A 100 nF cap from the ADC pin to GND steadies the reading.

## Board: ESP32-C3 DevKit

The original Crimpdeq wiring (feature `board-esp32c3-devkit`, the default).

| Signal              | GPIO   |
| ------------------- | ------ |
| Battery divider     | GPIO1  |
| HX711 SCK (clock)   | GPIO5  |
| HX711 DOUT (data)   | GPIO4  |
| I2C SDA (NAU7802)   | GPIO6  |
| I2C SCL (NAU7802)   | GPIO7  |
| SPI SCK (ADS1220)   | GPIO8  |
| SPI MISO (ADS1220)  | GPIO9  |
| SPI MOSI (ADS1220)  | GPIO10 |
| SPI CS (ADS1220)    | GPIO4  |
| DRDY (ADS1220)      | GPIO5  |

The HX711 and ADS1220 pins overlap (only one sensor is compiled at a time).

## Board: Seeed XIAO ESP32-C3

Feature `board-xiao-esp32c3`. GPIO1 is **not** broken out on the XIAO, so the battery divider
moves to **A1 (GPIO3)**; every other pin matches the DevKit.

| Signal             | XIAO pad | GPIO   |
| ------------------ | -------- | ------ |
| Battery divider    | A1       | GPIO3  |
| HX711 SCK (clock)  | D3       | GPIO5  |
| HX711 DOUT (data)  | D2       | GPIO4  |
| I2C SDA (NAU7802)  | D4       | GPIO6  |
| I2C SCL (NAU7802)  | D5       | GPIO7  |
| SPI SCK (ADS1220)  | D8       | GPIO8  |
| SPI MISO (ADS1220) | D9       | GPIO9  |
| SPI MOSI (ADS1220) | D10      | GPIO10 |
| SPI CS (ADS1220)   | D2       | GPIO4  |
| DRDY (ADS1220)     | D3       | GPIO5  |

> Using a different ESP32-C3 board? Pick free ADC1-capable and I/O pins, then add a `board-*`
> feature in [`crates/firmware/src/board.rs`](../../crates/firmware/src/board.rs) — the single
> place GPIOs are named.
