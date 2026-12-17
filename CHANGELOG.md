# Changelog

## Unreleased

The firmware version (`FW_VERSION` in `platformio.ini`, now 1.0.0) is printed
in the serial banner.

### Fixed

- Oil pressure is now read with the VDO 0–10 bar sender table. The sender is
  linear in resistance, but the old formula was linear in divider voltage and
  read too high: 2.0 bar instead of 1.0, 7.0 bar instead of 5.0. Because of
  this the high-pressure alarm (> 7 bar) fired at about 5 bar real, and the
  low-pressure alarm (< 1 bar) only at about 0.5 bar real.
- Oil temperature gauge: "< 40 °C" and "40–80 °C" looked the same, because
  the short segment at "C" is always lit. The scale is shifted by one step:
  80–110 °C now lights 3 segments, the middle of the arc, like the stock
  gauge. The orange segment lights from 140 °C (was 150 °C).
- ADS1115 ran at its slowest rate (8 samples/s), so every AFR reading blocked
  the main loop for 125 ms. It now runs at 860 samples/s: the loop runs about
  5 times per second instead of about 3, and a full VFD gauge sweep takes
  about 4 s instead of about 6.5 s. The OLED redraw (about 150 ms per frame
  on the 100 kHz I²C bus) is now the main cost of a loop pass.
- Battery alarm: the display switched to Battery mode as soon as the voltage
  was out of range, before the 2 s alarm delay. A short dip left the OLED in
  Battery mode while the VFD gauges kept the old layout. The mode now changes
  together with the alarm.
- Mode button debounce (`BUTTON_STABLE`). While the mode logo is shown the
  OLED is not redrawn and the loop runs very fast; the release bounce of a
  press could count as the next press and skip a mode.

### Added

- Needle trail: in needle mode (AFR, battery) the left gauge lights the sector
  of recent values instead of a single jumping segment (`TRAIL_HOLD`,
  `TRAIL_STEP_DELAY`).
- Emulator in `sim/` for debugging away from the car. It runs the same
  `firmware.elf` on a simulated ATmega328P (simavr) with virtual SSD1306 OLED,
  μPD6232C VFD driver, ADS1115, MLX90614, MAX6675 and analog inputs.
  - `sim/gui.py`: window with the OLED, both VFD gauges drawn after the real
    panel, sensor sliders, lambda swing, mode button, dimmer, alarm lamp and
    serial log.
  - `sim/tests/`: scenario tests, `sim/check.sh` builds everything and runs
    them.
  - `prelude_sim -g <port>`: debugging with `avr-gdb`.

### Changed

- The analog inputs are filtered per loop (α = 0.1). With the faster loop the
  filter time constant is about 2 s instead of about 3.3 s: readings react
  faster, and electrical noise is filtered a little less.
- Calibration defines `MIN_OHM_PRESS`, `MAX_OHM_PRESS`, `OIL_SENSOR_TYPE`
  are replaced by the resistance table `VDO_OHMS` and `VDO_STEP_BAR`.
- Wiring is unchanged.
