"""Scripted emulator sessions used by the tests.

Times are sim milliseconds. The firmware filters analog inputs per loop
(about 4 loops per second), so readings need ~20 s to settle after power-up.
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import sensors as s  # noqa: E402

WARM = dict(oil_temp=95, oil_pressure=3.5, battery=14.1, lambda_v=0.45, egt=450, brakes=60)
SETTLE = 20000          # warm-up before the scenario starts
PRESS = ["btn 1", "wait 300", "btn 0"]
# Contact bounce: 30 ms of 2 ms flips on press and on release.
def bounce(end_level):
    cmds = []
    for k in range(15):
        cmds += ["btn %d" % (k % 2 == 0), "wait 2"]
    return cmds + ["btn %d" % end_level]


# press moments (ms after warm-up) where the firmware without debounce
# counted one bouncing press as two
BOUNCE_OFFSETS = [10, 40, 140, 170]

# oil temperature set -> segments lit on the right gauge (C -> H)
OIL_GAUGE = {20: 1, 60: 2, 95: 3, 115: 4, 125: 5, 138: 6, 150: 7}


def warm(**changes):
    values = dict(WARM)
    values.update(changes)
    return s.all_inputs(**values)


def at_settle(*cmds):
    return warm() + ["wait %d" % SETTLE] + list(cmds)


SCENARIOS = {
    "boot": warm() + ["wait 1000", "oled", "wait 1500", "oled", "wait 500"],

    "readings": warm() + ["wait 25000"],

    # oil pressure across the VDO sender range
    "pressure_1": warm(oil_pressure=1.0) + ["wait 22000"],
    "pressure_5": warm(oil_pressure=5.0) + ["wait 22000"],
    "pressure_8": warm(oil_pressure=8.0) + ["wait 22000"],

    # right gauge in OIL mode (the mode after power-up; alarm temperatures
    # force OIL anyway); temperatures are picked so that the ADC-quantized
    # reading falls inside the intended range
    **{"oil_gauge_%d" % t: warm(oil_temp=t) + ["wait 30000", "vfd"] for t in OIL_GAUGE},

    # one press with contact bounce must step OIL -> EXHAUST only once
    **{"button_bounce_%d" % off: at_settle("wait %d" % off, *bounce(1), "wait 300",
                                            *bounce(0), "wait 3000", "vfd")
       for off in BOUNCE_OFFSETS},

    "modes": at_settle(
        *sum([PRESS + ["wait 2700", "vfd"] for _ in range(4)], []),
        "dim 1", "wait 500", "oled", "dim 0", "wait 500", "oled"),

    "oil_hot": at_settle(
        s.oil_temp_input(128), "wait 12000", "vfd",
        s.oil_temp_input(95), "wait 10000", "vfd"),

    "oil_low_pressure": at_settle(s.oil_pressure_input(0.5), "wait 6000", "vfd"),

    "battery_low": at_settle(s.battery_input(11.8), "wait 8000", "vfd"),

    "brakes_hot": at_settle(
        s.brakes_input(370), "wait 5000", "vfd",
        s.brakes_input(420), "wait 3000"),

    "egt_hot": at_settle(
        s.egt_input(1050), "wait 5000", "vfd",
        s.egt_input(0, open_circuit=True), "wait 3000"),

    # A short voltage dip on a running engine (EXHAUST after one press).
    "battery_dip": at_settle(
        *PRESS, "wait 3000", "vfd",
        s.battery_input(10.5), "wait 1500", s.battery_input(14.1), "wait 4000", "vfd"),

    # Narrowband lambda swinging 0.2 <-> 0.8 V every 400 ms in EXHAUST mode
    # (one press after warm-up: OIL -> EXHAUST), then steady.
    "needle_trail": at_settle(
        *PRESS, "wait 3000",
        *sum([[s.lambda_input(0.8 if k % 2 == 0 else 0.2), "wait 400", "vfd"]
              for k in range(15)], []),
        s.lambda_input(0.5), "wait 5000", "vfd"),
}

# sim time at which each scenario's "event" starts (after warm-up)
T0 = SETTLE
TRAIL_START = SETTLE + 3300              # needle_trail: swing starts
TRAIL_END = TRAIL_START + 15 * 400       # needle_trail: swing ends
