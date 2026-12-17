# PreludeExtraGuages

Secondary dashboard controller for the **Honda Prelude IV** (4th gen, 1992–1996).

The factory dashboard of the Prelude IV has a VFD (vacuum fluorescent) panel with
two bar gauges driven by a μPD6232C shift-register driver. This project takes over
that VFD and pairs it with a small OLED screen. Together they show extra engine and
chassis data: oil pressure and temperature, air-fuel ratio, exhaust gas temperature,
brake rotor temperature and battery voltage. An alarm system flashes the screen
and drives an output when a value leaves its safe range.

[![PreludeExtraGuages demo](https://img.youtube.com/vi/6HGEkpkcAlo/0.jpg)](https://www.youtube.com/watch?v=6HGEkpkcAlo)

---

## Contents

- [Features](#features)
- [Display modes](#display-modes)
- [Alarm system](#alarm-system)
- [Hardware](#hardware)
- [Wiring](#wiring)
- [Building and flashing](#building-and-flashing)
- [Configuration and calibration](#configuration-and-calibration)
- [Serial data logging](#serial-data-logging)
- [Emulator](#emulator)
- [Project layout](#project-layout)
- [Known limitations](#known-limitations)
- [License](#license)

---

## Features

- Arduino Nano (ATmega328P) controller, built with PlatformIO
- Drives the original Prelude VFD gauges: a 20-segment left gauge and a 7-segment
  right gauge with "C/H" labels, in bar or needle style and with smooth
  segment-by-segment movement
- 128×64 SSD1306 OLED that shows the values as numbers and a logo for each mode
- Four display modes, switched with one button
- Night dimming of the OLED from the car's illumination (dimmer) line
- Alarm system with priorities: it switches to the mode that has the problem,
  inverts and flashes the OLED and drives an alarm output
- Sensors:
  - Battery voltage (resistor divider)
  - Oil pressure: VDO resistive sender, 10–180 Ω
  - Oil temperature: NTC thermistor
  - Air-fuel ratio: narrowband lambda sensor (optional: wideband controller
    0–5 V output) through an ADS1115 16-bit ADC
  - Exhaust gas temperature: K-type thermocouple through a MAX6675
  - Brake rotor temperature: MLX90614 contactless IR thermometer
- CSV data logging over USB serial

## Display modes

Press the button to cycle through the modes. After a mode change the OLED shows
the mode logo for 2 seconds, then switches to live values.

Temperatures (oil, EGT, brakes) and oil pressure are shown with **inertia**. At
most every 250 ms (in practice every second pass of the main loop, about every
0.4 s) the displayed value covers 30% of the remaining gap to the measured
value. A sudden change therefore glides smoothly: the display reaches about 75%
of a jump in about 1.5 seconds and about 95% in about 3.5 seconds. The VFD gauges move one segment
at a time, so a needle sweeps to a new position instead of jumping there. A
gauge moves at most one segment per 40 ms and per pass of the main loop. The
loop runs about 5 times per second, because one OLED frame takes about 150 ms
on the 100 kHz I²C bus, so a full 20-segment sweep takes about 4 seconds. This
also applies when you switch modes. Battery voltage and AFR are shown without the
250 ms smoothing.

In **needle** mode (AFR and battery) the left gauge leaves a **trail**. It lights
the sector between the lowest and the highest recent value instead of a single
jumping segment. A value at an edge or beyond it moves that edge out at once and
holds it for 1 second; then the edge closes in on the needle by one segment
every 150 ms. A narrowband lambda sensor that swings in closed loop therefore
shows a steady sector of its range, and a steady value shows a plain needle.

| | Mode | Left VFD gauge | Right VFD gauge | OLED |
|---|---|---|---|---|
| <img src="docs/img/oil.png" width="128"> | **Oil** | Bar: oil pressure, 0–10 bar (2 segments per bar) | Bar: oil temperature, stepped (see below) | `x.xxbar` / `xx°C` |
| <img src="docs/img/exhaust.png" width="128"> | **Exhaust** | Needle: lambda sensor voltage, 0–1 V (wideband: AFR 10–20) | Bar: EGT, 100 °C per segment (0–700 °C) | `AFR:x.xx` (wideband: `AFR:xx.x`) / `xxx°C` |
| <img src="docs/img/brake.png" width="128"> | **Brakes** | off | Bar: rotor temperature, ~54 °C per segment (0–380 °C) | `Brakes` / `xxx°C` |
| <img src="docs/img/battery.png" width="128"> | **Battery** | Needle: voltage, 8–18 V (2 segments per volt) | off | `Battery` / `xx.xxV` |

Oil temperature on the right gauge, from the "C" end to the "H" end:

| Oil temp | < 40 °C | 40–80 | 80–110 | 110–120 | 120–130 | 130–140 | ≥ 140 °C |
|---|---|---|---|---|---|---|---|
| Segments lit | 1 | 2 | 3 (middle) | 4 | 5 | 6 | 7 (orange) |

The short segment at "C" is always lit. The segments have different widths, and
three lit segments reach the middle of the arc.

At power-up the OLED shows a Prelude splash screen for 1.5 seconds:

<img src="docs/img/prelude.png" width="256">

## Alarm system

Every sensor cycle checks all alarm conditions. When an alarm is active:

- the display switches to the mode that has the problem, and the button is
  ignored while the alarm lasts;
- the OLED inverts and flashes;
- `ALARM_PIN` (D5) goes HIGH in sync with the flashing. Use it to drive a buzzer,
  an LED or a relay.

The conditions below are listed from **lowest to highest priority**. When several
are active at once, the last one decides which mode is shown.

| # | Condition | Threshold | Mode shown |
|---|---|---|---|
| 1 | Exhaust gas temperature too high | EGT > 1000 °C | Exhaust |
| 2 | Brake rotor temperature too high | > 351 °C | Brakes |
| 3 | Over-charge | > 15.0 V for more than 2 s | Battery |
| 4 | No charge while the engine runs | < 12.5 V, oil pressure > 1 bar, for more than 2 s | Battery |
| 5 | Oil temperature too high | > 120 °C | Oil |
| 6 | Oil pressure out of range | < 1 bar or > 7 bar, voltage > 12.5 V **and** oil temp > 40 °C | Oil |

The 2-second delay on the battery alarms covers engine cranking. The oil pressure
alarm is only active once the oil is warm, so a cold start does not trigger it.

Alarms always check the measured values, not the smoothed display values. An
alarm starts right away, even while the number on the screen is still gliding
toward the new value.

## Hardware

| Part | Purpose | Interface |
|---|---|---|
| Arduino Nano (ATmega328P, 5 V, 16 MHz) | Controller | — |
| LM2596HV buck converter | 12 V car supply → 5 V | — |
| SSD1306 128×64 OLED | Values and mode logos | I²C |
| ADS1115 | 16-bit ADC for the lambda sensor (or wideband controller) | I²C (0x48) |
| MLX90614 | Contactless IR brake rotor temperature | I²C (0x5A) |
| MAX6675 + K-type thermocouple | Exhaust gas temperature | Software SPI |
| VDO oil pressure sender (10–180 Ω, 0–10 bar) | Oil pressure | Analog A1 |
| NTC thermistor (~1.4 kΩ @ 25 °C, β≈3500) | Oil temperature | Analog A0 |
| Resistors: 47 kΩ + 10 kΩ, 10 kΩ, ~200 Ω | Voltage dividers | — |
| Momentary push button | Mode switch | D12 (to GND) |
| Original Prelude IV VFD gauge panel (μPD6232C) | Bar gauges | D6–D8 |

## Wiring

### Arduino Nano pinout

```
               +-----------+
               • TX    Vin •
               • RX  A Gnd •  <- GND
               • RST R RST •
        GND -> • GND D  +5 •  <- +5V from LM2596HV
     MAX DO -> • 2   U  A7 •
     MAX CS <- • 3   I  A6 •
    MAX CLK <- • 4   N  A5 • -> OLED / ADS1115 / MLX90614 SCL
      Alarm <- • 5   O  A4 • -> OLED / ADS1115 / MLX90614 SDA
     VFD LH <- • 6      A3 •
    VFD SCK <- • 7   N  A2 • <- Battery, R1/R2 divider
     VFD SI <- • 8   A  A1 • <- Oil pressure, R4 divider
               • 9   N  A0 • <- Oil temperature, R3 divider
               • 10  O Arf •
               • 11    3V3 •
     Button -> • 12 ||| 13 • <- Dimmer
               +-----------+
```

### Pin summary

| Nano pin | Signal | Notes |
|---|---|---|
| A0 | Oil temperature | NTC thermistor with R3 = 10 kΩ |
| A1 | Oil pressure | VDO sender with R4 ≈ 200 Ω from +5 V |
| A2 | Battery voltage | R1 = 47 kΩ / R2 = 10 kΩ divider (max ≈ 28 V input) |
| A4 / A5 | I²C SDA / SCL | Shared by OLED, ADS1115 and MLX90614 |
| D2 / D3 / D4 | MAX6675 DO / CS / CLK | Thermocouple amplifier |
| D5 | Alarm output | Active HIGH, use a transistor for loads |
| D6 / D7 / D8 | VFD LH / SCK / SI | μPD6232C latch, clock and data |
| D12 | Mode button | To GND, internal pull-up |
| D13 | Dimmer input | Active HIGH = dim (see the note below) |

ADS1115 channel **A0** reads the narrowband lambda sensor (0–1 V, ADC gain
±2.048 V). `AFR` then shows the sensor voltage.

### Optional: wideband AFR

To use a wideband controller instead, uncomment `#define AFR_WIDEBAND` in
`src/Gauges.cpp` and connect the controller's 0–5 V analog output to A0. Power the
ADS1115 from **5 V**: in wideband mode it reads up to 5 V, and an input must never
be above its supply voltage. The firmware converts the voltage to a gasoline
air-fuel ratio with a linear two-point calibration. Pick your controller:

```cpp
#define WIDEBAND_CONTROLLER WB_AEM_X
```

| Preset | Controllers | Calibration |
|---|---|---|
| `WB_AEM_X` (default) | AEM X-Series, 30-0300, 30-4110 | 0.5 V = 8.5, 4.5 V = 18.0 |
| `WB_INNOVATE` | Innovate LC-1, LC-2, MTX-L (default output) | 0 V = 7.35, 5 V = 22.39 |
| `WB_14POINT7` | 14Point7 Spartan 2 / 3 (default output) | 0 V = 10.0, 5 V = 20.0 |
| `WB_PLX` | PLX SM-AFR, DM-6 | 0 V = 10.0, 5 V = 20.0 |
| `WB_CUSTOM` | Anything else | Set `AFR_V_LOW`, `AFR_LOW`, `AFR_V_HIGH`, `AFR_HIGH` |

If you reprogrammed the controller's analog output, use `WB_CUSTOM` with the two
points from its software. The left VFD needle covers `AFR_GAUGE_MIN` to
`AFR_GAUGE_MAX` (10–20 by default, 14.7 near the middle, rich at the bottom).

> **Dimmer input warning.** The car's illumination line carries **+12 V**. Never
> connect it to D13 directly. Use a voltage divider or an optocoupler that gives
> 5 V. D13 also drives the Nano's onboard LED, which makes the internal pull-up
> unreliable, so add an external pull-up resistor.

### Sensor harness

The wire colors used in the original build are listed in
[`PinOuts.docx`](PinOuts.docx). The harness has separate connectors for the IR
(brake) sensor, EGT, oxygen sensor, oil pressure, oil temperature and the button.

### VFD protocol

The VFD driver is a 44-bit serial-in shift register. On each refresh the
controller does the following:

1. sets LH low;
2. clocks out 44 bits on SI, on the rising edge of SCK;
3. pulses LH to latch the bits.

| Bit index | Element |
|---|---|
| 5–25 | Left gauge segments |
| 26–28 | Left gauge labels |
| 31–37 | Right gauge segments |
| 38, 41 | Right gauge frame |
| 39, 40, 42, 43 | Right gauge "C" / "H" letters |

## Building and flashing

The project uses [PlatformIO](https://platformio.org/). PlatformIO installs the
libraries listed in `platformio.ini` automatically:

- `olikraus/U8glib`
- `adafruit/Adafruit ADS1X15`
- `siruli/MAX6675`
- `adafruit/Adafruit MLX90614 Library`

```bash
# build
pio run

# build and upload (PlatformIO detects the port automatically)
pio run -t upload

# open the serial monitor at 115200 baud
pio device monitor
```

If PlatformIO picks the wrong port, uncomment `upload_port` in `platformio.ini`
and set your port there, for example `COM7` or `/dev/ttyUSB0`.

> The firmware uses about **73%** of the Nano's flash (about 22.5 KB of 30 KB).
> Disabling `DATALOG_ENABLE` frees another ~1.5 KB.

## Configuration and calibration

All settings are `#define`s at the top of [`src/Gauges.cpp`](src/Gauges.cpp).

### Sensors

| Define | Default | Meaning |
|---|---|---|
| `R1`, `R2` | 47000, 9950 | Battery divider resistors in Ω. Measure them and enter the real values. |
| `R3` | 9920 | Resistor in the oil temperature divider, Ω |
| `THERMISTOR_NOMINAL` | 1400 | NTC resistance at `TEMPERATURE_NOMINAL`, Ω |
| `TEMPERATURE_NOMINAL` | 25 | Reference temperature for the NTC, °C |
| `B_COEFFICIENT` | 3500 | NTC β coefficient |
| `R4` | 199 | Resistor in the oil pressure divider, Ω |
| `VDO_OHMS` | 10, 31 … 184 | Sender resistance at 0, 1 … 10 bar (VDO 0–10 bar) |
| `VDO_STEP_BAR` | 1.0 | Pressure step between `VDO_OHMS` entries, bar |

Oil temperature is calculated with the β-parameter equation. For oil pressure
the firmware first calculates the sender resistance from the divider, then
interpolates the pressure in the `VDO_OHMS` table. The VDO sender is close to
linear in resistance, not in voltage. For another sender, enter its
resistance table. All three analog channels go through an
exponential low-pass filter (α = 0.1) on every pass of the main loop. The
loop runs about 5 times per second, so the filter time constant is about
2 s (95 % of a step in about 5 s).

### Alarms

| Define | Default | Meaning |
|---|---|---|
| `ALARM_EGT` | 1000 | EGT limit, °C |
| `ALARM_OIL` / `ALARM_OIL_HIGH` | 1 / 7 | Oil pressure window, bar |
| `ALARM_TEMP` | 120 | Oil temperature limit, °C |
| `WORK_TEMP` | 40 | Oil pressure is checked only above this oil temperature, °C |
| `ALARM_BRAKES` | 351 | Brake rotor temperature limit, °C |
| `ALARM_BATTERY_LOW` / `ALARM_BATTERY_HIGH` | 12.5 / 15.0 | Charging voltage window, V |
| `ALARM_BETTERY_DELAY` | 2000 | Delay before a battery alarm, ms |

### Timing

| Define | Default | Meaning |
|---|---|---|
| `OLED_DELAY` | 100 | OLED refresh period, ms (also the alarm flash rate) |
| `LOGO_DELAY` | 2000 | How long the mode logo stays on screen, ms |
| `DISPLAY_DELAY` | 250 | Update period of the smoothed temperature and pressure values, ms |
| `DISPLAY_INERTIA` | 0.3 | Part of the gap closed per update (0–1). A smaller value is smoother and slower. |
| `GAUGE_STEP_DELAY` | 40 | Time for a VFD gauge to move one segment, ms |
| `TRAIL_HOLD` | 1000 | Needle trail: how long an edge stays after the value last reached it, ms |
| `TRAIL_STEP_DELAY` | 150 | Needle trail: time for an edge to close in by one segment, ms |
| `BUTTON_STABLE` | 30 | Mode button debounce: a press counts only after the button was released this long, ms |
| `EGT_DELAY` | 250 | MAX6675 polling period, ms (one conversion takes ≤ 220 ms) |
| `LOG_DELAY` | 1000 | Serial log period, ms |

### Mode logos

The logos are monochrome XBM images stored in PROGMEM in
[`lib/img/img.h`](lib/img/img.h). The full-size 128×64 sources are in
[`icons/`](icons/), as BMP and XBM files.

To save flash, each logo in `img.h` is cropped to its content. Four defines give
its position and size on the 128×64 screen: `<name>_X`, `<name>_Y`, `<name>_W` and
`<name>_H`. `DRAW_LOGO(name)` draws the logo at that position.

To change a logo:

1. Draw a new 128×64 1-bit image.
2. Crop it to the content and note the offset of the crop.
3. Export the cropped image as XBM.
4. In `img.h`, replace the array and update the four defines.

## Serial data logging

When `DATALOG_ENABLE` is defined (the default), the controller prints one CSV line
per second at **115200 baud**:

```
Ab0VE-TECH Honda Prelude Gauges contoller v1.0.0
TIME, OIL_T, OIL_P, VOLT, AFR ,EGT, BRAKES, AMBIENT
15023, 87.41, 3.52, 14.12, 0.45, 512.25, 64.33,
```

| Column | Unit |
|---|---|
| `TIME` | ms since power-up |
| `OIL_T` | °C |
| `OIL_P` | bar |
| `VOLT` | V |
| `AFR` | Lambda sensor voltage, V (wideband: air-fuel ratio) |
| `EGT` | °C |
| `BRAKES` | °C |
| `AMBIENT` | Not logged at the moment. The column stays empty. |

You can capture the log with `pio device monitor` or any serial terminal and open
it in a spreadsheet.

## Emulator

`sim/` holds an emulator for debugging away from the car. It runs the **same
`firmware.elf`** that you flash, without any changes or `#ifdef`, on a simulated
ATmega328P ([simavr](https://github.com/buserror/simavr)). Virtual parts are
attached to the same pins as in the car: the SSD1306 OLED, the VFD driver, the
ADS1115, the MLX90614, the MAX6675 and the analog inputs. A window shows the
OLED and both VFD gauges and lets you set every sensor with a slider.

<img src="docs/img/emulator.png" width="720">

*Warm engine in Oil mode: OLED, both VFD gauges drawn after the real panel,
sensor sliders with the value the firmware printed under each, serial log.*

| Needle trail (Exhaust mode, lambda swing on) | Oil overheat alarm (inverted OLED, alarm output on) |
|---|---|
| <img src="docs/img/emulator-trail.png" width="420"> | <img src="docs/img/emulator-alarm.png" width="420"> |

### Requirements

Linux with `gcc`, `make`, `simavr` and `libsimavr-dev` (Debian/Ubuntu packages),
Python 3 with `pygame` (window) and `pytest` (tests), and PlatformIO to build the
firmware.

### Running

```sh
pio run -e nanoatmega328      # build the firmware as usual
make -C sim                   # build the emulator core
python3 sim/gui.py            # open the window
```

- Sliders set oil temperature and pressure, battery voltage, lambda sensor
  voltage, EGT and brake temperature. Under each slider is the value the
  firmware printed in its last CSV line.
- **Space** presses the mode button, **D** toggles the dimmer line, **R**
  restarts the firmware, **1/2/3** sets the speed to ×1, ×4 or as fast as
  possible, **P** saves a screenshot into `sim/`.
- "Scenarios" buttons set typical states: ignition on, warm engine, oil
  overheat, no charge, hot brakes, EGT overheat.
- "Lambda swing" makes the narrowband input swing 0.1–0.9 V at 1 Hz, like a
  sensor in closed loop, to see the needle trail in Exhaust mode.
- For a firmware built with `AFR_WIDEBAND`, start the window with
  `--wideband aem` (or `innovate`, `14point7`, `plx`).

### Tests

```sh
sim/check.sh                  # build the firmware and the core, run all tests
sim/check.sh --gui            # the same, then open the window
sim/check.sh --gui --no-tests # build and open the window at once
make -C sim test              # tests only: cd sim && python3 -m pytest -q tests
```

The tests run scripted sessions of the firmware (boot, readings, oil pressure
across the sender range, every level of the oil temperature gauge, mode button,
dimmer, every alarm, open thermocouple, short voltage dip) in parallel, in
under a minute. They need the firmware to be built first.

### Core and debugging

`sim/prelude_sim [-s speed] [-g port] firmware.elf` is the emulator core. It
reads commands on stdin (`adc`, `ads`, `mlx`, `tc`, `btn`, `dim`, `wait`,
`speed`; see `prelude_sim -h`) and prints one JSON object per line: serial
output, VFD bits, OLED frames, the alarm output.

`-g 1234` starts the MCU stopped and waits for `avr-gdb`:

```sh
sim/prelude_sim -g 1234 .pio/build/nanoatmega328/firmware.elf &
avr-gdb .pio/build/nanoatmega328/firmware.elf -ex "target remote :1234"
(gdb) break readFilteredAnalog(unsigned char, float&)
(gdb) continue
(gdb) print *(float*)&VOLTAGE
```

The release build has no debug info and LTO inlines most functions, so break on
the functions that are left (`avr-nm -C firmware.elf`) and cast globals to their
type. `PRELUDE_SIM_TWI_TRACE=1` prints every I²C bus message to stderr.

### Limits

- The emulator is exact for the MCU (code, timing, `millis()`, I²C traffic) but
  not for the analog side: there is no noise, and resistor tolerances are
  ideal.
- simavr 1.6 has two TWI bugs that break U8glib's polled I²C. The core works
  around them (see `prelude_sim.c`); Arduino `Wire` is not affected.
- simavr does not model the I²C bus speed (9 µs per byte). The core holds
  polled transfers (U8glib, the OLED) to the real 100 kHz timing, so the main
  loop runs at the car's speed. Interrupt-driven `Wire` transfers (ADS1115,
  MLX90614, a few bytes per loop) stay faster than on the car.
- Which of the always-lit VFD bits drives which decoration (underline arcs,
  dots, C/H letters) is a guess: the firmware lights them all together.

## Project layout

```
.
├── platformio.ini      PlatformIO project (board, libraries, flags)
├── src/
│   └── Gauges.cpp      Firmware: sensors, alarms, OLED and VFD output
├── lib/img/img.h       Mode logos (XBM in PROGMEM)
├── icons/              Logo sources (BMP / XBM)
├── sim/                Emulator: simavr core, virtual parts, window, tests
├── docs/img/           Images used in this README
└── PinOuts.docx        Sensor harness wire colors
```

## Known limitations

- With the default narrowband sensor, `AFR` is the raw sensor voltage (0–1 V),
  not an air-fuel ratio.
- The wideband conversion is linear and assumes gasoline (stoichiometric 14.7).
  Controller error states are not detected: whatever voltage the controller
  outputs during warm-up or a sensor fault is shown as an AFR.
- Readings of the MAX6675 below 0 °C, and readings with an open thermocouple, are
  shown as 0.
- Brake temperatures above 380 °C are treated as invalid and shown as 0.
- The OLED font (`u8g_font_fub20r`) is ASCII-only, so the degree sign is drawn
  as a small ring by `printDegreesC()`.
- Oil temperature resolution is coarse when hot: with the 1.4 kΩ thermistor and
  R3 = 10 kΩ, one ADC step is about 2 °C at 90 °C, 4 °C at 110 °C and 7 °C at
  130 °C. A smaller R3 would spread the working range over more ADC codes.
- An open wire to the oil pressure sender reads as full scale (10 bar) and
  raises the high-pressure alarm.
- The MAX6675 driver waits with `delayMicroseconds()` while it clocks in a
  reading, about 34 ms every 250 ms; the rest of the loop stops meanwhile.

## License

**PreludeExtraGuages** is distributed under the
[GNU General Public License v3.0](LICENSE).
