# XIAO nRF52840 wiring

This firmware target uses a Seeed Studio XIAO nRF52840 or XIAO nRF52840 Sense and one load-cell ADC. Select exactly one sensor feature at build time.

## Board signals

| Signal | XIAO pad | nRF52840 pin |
| --- | --- | --- |
| HX711 SCK | D3 | P0.29 |
| HX711 DOUT | D2 | P0.28 |
| NAU7802 SDA | D4 | P0.04 |
| NAU7802 SCL | D5 | P0.05 |
| ADS1220 SCK | D8 | P1.13 |
| ADS1220 MISO | D9 | P1.14 |
| ADS1220 MOSI | D10 | P1.15 |
| ADS1220 CS | D2 | P0.28 |
| ADS1220 DRDY | D3 | P0.29 |
| External RGB LED data | D6 | P1.11 |
| Battery ADC | internal | P0.31 / AIN7_BAT |
| Battery read enable | internal | P0.14, active low |
| Charge current | internal | P0.13, low = 100 mA, floating = 50 mA |

The HX711 and ADS1220 intentionally share D2/D3 because only one sensor is compiled into an image.

**This table is the digital side only.** Every converter here also needs its analog side wired — excitation, the differential signal pair, and for the ADS1220 a reference tied to the excitation rails. The ADS1220 in particular will answer on SPI and return meaningless numbers if REFP0/REFN0 are left unconnected, with nothing in the firmware able to tell. See [ADS1220](ads1220.md).

The external addressable RGB LED is powered from 3.3 V and GND and takes its data from D6, behind `status-led-external`. The XIAO's built-in RGB LED is a separate feature, `status-led-onboard`; `status-led` enables both. A production board that fits only the built-in LED should build the onboard feature alone — see [status LED](status-led.md).

## Power and battery measurement

Connect a protected single-cell LiPo to the battery pads with the polarity marked on the board. The XIAO provides charging over USB-C, and the firmware sets it to 100 mA, so use a pack of at least 100 mAh. 50 mA is the only other rate the board offers, and it is what applies whenever the firmware is not running, such as in the bootloader. Power load-cell ADC modules from 3.3 V so their logic levels remain safe for the nRF52840.

Battery measurement uses the XIAO's built-in divider. The firmware holds P0.14 low while sampling P0.31; no external divider is needed. Seeed warns that P0.14 must be low when reading this input.

## Sensor guides

- [HX711](hx711.md)
- [NAU7802](nau7802.md)
- [ADS1220](ads1220.md)
- [Built-in RGB status LED](status-led.md)

The definitive pin assignments live in [`crates/boards/nrf52840-xiao/src/pins.rs`](../../crates/boards/nrf52840-xiao/src/pins.rs).
