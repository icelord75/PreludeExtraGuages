"""Sensor models: physical value -> electrical input of the emulator.

The constants mirror src/Gauges.cpp. Two kinds of functions live here:

* ``*_input()`` turn a physical value (deg C, bar, V) into the command the
  emulator core understands (millivolts on a pin, etc.).
* ``fw_*()`` repeat the firmware's own arithmetic for a given ADC code, so a
  test can say what the firmware *should* print for an input.

ADC codes are produced the way a real ATmega328P does it
(``code = floor(V * 1024 / 5 V)``) and then converted to the millivolts that
make simavr (which scales by 1023) return exactly that code.
"""

import math

VCC = 5.0

# --- oil temperature: NTC thermistor, R3 to GND ---------------------------
R3 = 9920.0
THERMISTOR_NOMINAL = 1400.0
TEMPERATURE_NOMINAL = 25.0
B_COEFFICIENT = 3500.0

# --- oil pressure: VDO 0-10 bar sender to GND, R4 from +5 V --------------
R4 = 199.0
# sender resistance at 0, 1, ... 10 bar (same table as VDO_OHMS in the firmware)
VDO_OHMS = [10, 31, 52, 71, 88, 106, 124, 140, 155, 170, 184]

# --- battery: R1/R2 divider -------------------------------------------------
R1 = 47000.0
R2 = 9950.0

# --- wideband controller presets (AFR = low + (V - v_low) * slope) ---------
WIDEBAND = {
    "aem": (0.5, 8.5, 4.5, 18.0),
    "innovate": (0.0, 7.35, 5.0, 22.39),
    "14point7": (0.0, 10.0, 5.0, 20.0),
    "plx": (0.0, 10.0, 5.0, 20.0),
}


# --- ADC helpers ------------------------------------------------------------

def adc_code(volts):
    """10-bit code a real ATmega328P returns for ``volts`` (AVCC = 5 V)."""
    return max(0, min(1023, int(volts * 1024.0 / VCC)))


def mv_for_code(code):
    """Millivolts that make simavr's ADC return ``code`` (it scales by 1023)."""
    return (code + 0.5) * 5000.0 / 1023.0


def adc_command(channel, volts):
    return "adc %d %.2f" % (channel, mv_for_code(adc_code(volts)))


# --- oil temperature -------------------------------------------------------

def ntc_resistance(temp_c):
    t = temp_c + 273.15
    t0 = TEMPERATURE_NOMINAL + 273.15
    return THERMISTOR_NOMINAL * math.exp(B_COEFFICIENT * (1.0 / t - 1.0 / t0))


def oil_temp_volts(temp_c):
    # The firmware computes R = R3 * (1024 / adc - 1), i.e. adc = 1024 * R3 / (R + R3):
    # the thermistor is on the +5 V side and R3 goes to GND.
    r = ntc_resistance(temp_c)
    return VCC * R3 / (r + R3)


def oil_temp_input(temp_c):
    return adc_command(0, oil_temp_volts(temp_c))


def fw_oil_temp(code):
    if code <= 0:
        return 200.0  # log() of a huge ratio, clamped by the firmware
    r = R3 * (1024.0 / code - 1.0)
    if r <= 0:
        return 200.0
    t = math.log(r / THERMISTOR_NOMINAL) / B_COEFFICIENT
    t += 1.0 / (TEMPERATURE_NOMINAL + 273.15)
    t = 1.0 / t - 273.15
    return min(200.0, max(0.0, t))


def oil_temp_step(temp_c):
    """Size of one ADC step in deg C around ``temp_c`` (display resolution)."""
    code = adc_code(oil_temp_volts(temp_c))
    return abs(fw_oil_temp(code) - fw_oil_temp(min(1023, code + 1)))


# --- oil pressure ----------------------------------------------------------

def vdo_resistance(bar):
    """Sender resistance at ``bar`` (linear between the table points)."""
    bar = min(10.0, max(0.0, bar))
    i = min(9, int(bar))
    return VDO_OHMS[i] + (VDO_OHMS[i + 1] - VDO_OHMS[i]) * (bar - i)


def oil_pressure_volts(bar):
    r = vdo_resistance(bar)
    return VCC * r / (r + R4)


def oil_pressure_input(bar):
    return adc_command(1, oil_pressure_volts(bar))


def vdo_pressure(ohms):
    """Same as vdoPressure() in the firmware."""
    if ohms <= VDO_OHMS[0]:
        return 0.0
    for i in range(1, len(VDO_OHMS)):
        if ohms < VDO_OHMS[i]:
            return (i - 1) + (ohms - VDO_OHMS[i - 1]) / (VDO_OHMS[i] - VDO_OHMS[i - 1])
    return float(len(VDO_OHMS) - 1)


def fw_oil_pressure(code):
    if code >= 1023:
        return vdo_pressure(1000.0)
    return vdo_pressure(R4 * code / (1024.0 - code))


# --- battery ---------------------------------------------------------------

def battery_volts_at_pin(volts):
    return volts * R2 / (R1 + R2)


def battery_input(volts):
    return adc_command(2, battery_volts_at_pin(volts))


def fw_voltage(code):
    return (code * 5.0 / 1023.0) / (R2 / (R1 + R2))


# --- AFR (ADS1115 AIN0) ----------------------------------------------------

def lambda_input(volts):
    """Narrowband sensor voltage, 0..1 V."""
    return "ads 0 %.3f" % (max(0.0, volts) * 1000.0)


def wideband_volts(afr, preset="aem"):
    v_low, afr_low, v_high, afr_high = WIDEBAND[preset]
    v = v_low + (afr - afr_low) * (v_high - v_low) / (afr_high - afr_low)
    return min(5.0, max(0.0, v))


def wideband_input(afr, preset="aem"):
    return "ads 0 %.3f" % (wideband_volts(afr, preset) * 1000.0)


# --- temperatures read digitally --------------------------------------------

def egt_input(temp_c, open_circuit=False):
    return "tc open" if open_circuit else "tc %.2f" % temp_c


def brakes_input(temp_c, ambient_c=25.0):
    return "mlx %.2f %.2f" % (temp_c, ambient_c)


def all_inputs(oil_temp=90.0, oil_pressure=3.0, battery=14.0, lambda_v=0.45,
               egt=400.0, brakes=60.0, tc_open=False, wideband=None, afr=14.7):
    """Commands that set every sensor at once."""
    cmds = [
        oil_temp_input(oil_temp),
        oil_pressure_input(oil_pressure),
        battery_input(battery),
        wideband_input(afr, wideband) if wideband else lambda_input(lambda_v),
        egt_input(egt, tc_open),
        brakes_input(brakes),
    ]
    return cmds
