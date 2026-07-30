# Status LED wiring

One addressable (WS2812-family) LED, driven from the RMT peripheral behind the
optional `status-led` feature. It exists so the board's state is readable with no
serial console and no phone attached — which is the only way to tell what a
sensorless test-mode build is doing.

## Wiring

Default pin is **GPIO21**, the XIAO's **D6**:

```
XIAO 3V3  ───────────  LED VCC
XIAO GND  ───────────  LED GND
GPIO21/D6 ───────────  LED DIN
```

Nothing else is needed. GPIO21 is free in every sensor combination and has no
strapping role.

### Pin audit

| Consumer | Pins used |
| -------- | --------- |
| HX711 | GPIO4 (data), GPIO5 (clock) |
| NAU7802 (I2C) | GPIO6 (SDA), GPIO7 (SCL) |
| ADS1220 (SPI) | GPIO8 (SCK), GPIO9 (MISO), GPIO10 (MOSI), GPIO4 (CS), GPIO5 (DRDY) |
| Battery divider | GPIO1 (DevKit) / GPIO3 = A1 (XIAO) |
| USB Serial/JTAG | GPIO18, GPIO19 |
| **Status LED** | **GPIO21 (default) or GPIO2** |

GPIO20/21 are UART0, which this firmware never claims — logging goes over RTT
through the built-in USB Serial/JTAG, not UART0. So both are genuinely spare.

## Using GPIO2 (D0) instead

`--features status-led,status-led-gpio2` moves the data line to GPIO2. It works
electrically and collides with nothing, **but GPIO2 is an ESP32-C3 strapping
pin**: it is sampled at reset and must read **high** for both SPI boot and
download boot. Unlike GPIO9 it has **no internal pull-up**, and a WS2812 data
input is high-impedance — so left as-is, GPIO2 floats at reset and the boot mode
is undefined. In practice it usually boots; occasionally it will not.

Fit a **10 kΩ pull-up to 3V3** if you use this pin:

```
XIAO 3V3  ──┬────────  LED VCC
            │
          [10 kΩ]
            │
GPIO2/D0  ──┴────────  LED DIN
XIAO GND  ───────────  LED GND
```

This is safe for the LED. While the pin is undriven the pull-up holds the strap
high; once RMT owns it the pin is a push-pull output and sinks straight through
10 kΩ (0.33 mA), so the >50 µs low pulse the LED needs to latch a frame still
works. **Do not use a pull-down** — it would satisfy nothing and break boot.

## Supply voltage

The LED runs from **3V3, not 5 V**, and that makes the data-line logic threshold a
non-issue: WS2812 V_IH is 0.7 × V_DD, so at V_DD = 3.3 V the threshold is 2.31 V
and the C3 drives a full 3.3 V. Comfortable margin. (The classic 5 V level-shifter
problem is the opposite case: V_DD = 5 V puts V_IH at 3.5 V, above what a 3.3 V
MCU can drive.)

The real caveat runs the other way: **the original WS2812B is specified for
3.5–5.3 V**, so 3.3 V is marginally below spec. It generally still lights, but
dimmer and colour-shifted — blue and green tend to be weak, so the green→red load
ramp may not look like the described hues. **SK6812 and WS2812C are specified down
to 3.3 V** and are the better choice here. If your colours look wrong at 3V3, that
is the part, not the firmware.

## Power

This is a LiPo-powered device, so brightness is capped low by default
(`DEFAULT_BRIGHTNESS = 24`, i.e. 24/255 ≈ 9%).

| State | Approximate draw |
| ----- | ---------------- |
| LED controller quiescent (any colour, including black) | ~0.7–1 mA |
| Default brightness, single channel lit | ~2 mA total |
| Default brightness, white | ~3 mA total |
| Full brightness, white (not used) | ~50–60 mA |

**The quiescent current is the one that matters.** A WS2812's controller IC draws
its ~1 mA whenever V_CC is connected, whether or not the LED is emitting. The
firmware blanks the LED before deep sleep, so nothing is emitted — but that ~1 mA
persists, because the part is still powered. On a 400 mAh cell that alone is about
two weeks of standby.

If standby life matters, gate the LED's V_CC with a P-channel MOSFET from a spare
GPIO and turn it off alongside the sensor in `deep_sleep_task`. Otherwise, build
without `status-led` for anything that has to sit on a battery for months — the
default build does not include it.

## Refresh rate

The LED updates at 30 Hz. The RMT transfer is 24 bits at roughly 1.25 µs each, so
about 30 µs of peripheral time per refresh — under 0.1% duty. It is not a
meaningful load on either the CPU or the battery; the LED's own current is the
entire cost.
