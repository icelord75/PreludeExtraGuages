"""Scenario tests: the real firmware.elf running in the emulator."""

import pytest

import scenarios
import sensors as s
import simcore

T0 = scenarios.T0


# --- helpers ------------------------------------------------------------------

def mode_of(bits):
    """Display mode as seen on the VFD (see LogoSetup() in Gauges.cpp)."""
    d = simcore.vfd_decode(bits)
    lit = sum(d["left"])
    right = d["right_on"] and d["label_c"]
    if not d["left_on"] and right:
        return "BRAKES"
    if d["left_on"] and not d["right_on"]:
        return "VOLT"
    if d["left_on"] and right:
        # a bar always lights the E end; a needle (or its trail) does not
        # unless the value is at the very bottom
        return "OIL" if d["left"][0] and lit > 1 else "EXHAUST"
    return "?"


def mode_at(events, t):
    e = simcore.last(events, "vfd", before=t)
    return mode_of(e["vfd"]) if e else "?"


def alarm_on_times(events, t_from=0, t_to=1e12):
    return [e["t"] for e in events if e.get("alarm") == 1 and t_from <= e["t"] <= t_to]


def alarm_level_at(events, t):
    e = simcore.last(events, "alarm", before=t)
    return e["alarm"] if e else 0


def inverted_frames(events, t_from):
    return [e for e in events if "oled" in e and e["t"] >= t_from
            and simcore.oled_lit_count(e) > 128 * 64 // 2]


# --- boot -----------------------------------------------------------------------

def test_boot_banner_and_csv_header(runs):
    lines = [e["uart"] for e in runs["boot"] if "uart" in e]
    assert lines[0].startswith("Ab0VE-TECH Honda Prelude Gauges contoller v")
    assert lines[1].startswith("TIME, OIL_T, OIL_P, VOLT")


def test_boot_splash_then_logo(runs):
    ev = runs["boot"]
    splash = simcore.last(ev, "oled", before=1000)
    logo = simcore.last(ev, "oled", before=2500)
    assert splash["on"] == 1 and simcore.oled_lit_count(splash) > 100
    assert simcore.oled_lit_count(logo) > 100
    assert splash["oled"] != logo["oled"]


# --- readings -------------------------------------------------------------------

def test_readings_match_sensors(runs):
    row = simcore.csv_rows(runs["readings"])[-1]
    w = scenarios.WARM
    p_code = s.adc_code(s.oil_pressure_volts(w["oil_pressure"]))
    v_code = s.adc_code(s.battery_volts_at_pin(w["battery"]))
    t_code = s.adc_code(s.oil_temp_volts(w["oil_temp"]))
    assert row["OIL_P"] == pytest.approx(s.fw_oil_pressure(p_code), abs=0.02)
    assert row["VOLT"] == pytest.approx(s.fw_voltage(v_code), abs=0.02)
    # one ADC step is ~2.5 C here; allow the filter's last fraction of a step
    assert row["OIL_T"] == pytest.approx(s.fw_oil_temp(t_code), abs=1.0)
    assert abs(row["OIL_T"] - w["oil_temp"]) <= s.oil_temp_step(w["oil_temp"]) + 1.0
    assert row["AFR"] == pytest.approx(w["lambda_v"], abs=0.005)
    assert row["EGT"] == pytest.approx(w["egt"], abs=0.25)
    assert row["BRAKES"] == pytest.approx(w["brakes"], abs=0.05)


@pytest.mark.parametrize("name,bar", [("readings", 3.5), ("pressure_1", 1.0),
                                      ("pressure_5", 5.0), ("pressure_8", 8.0)])
def test_oil_pressure_follows_vdo_sender(runs, name, bar):
    row = simcore.csv_rows(runs[name])[-1]
    assert row["OIL_P"] == pytest.approx(bar, abs=0.1)


@pytest.mark.parametrize("temp,segments", sorted(scenarios.OIL_GAUGE.items()))
def test_oil_temperature_gauge_segments(runs, temp, segments):
    ev = runs["oil_gauge_%d" % temp]
    bits = simcore.last(ev, "vfd")["vfd"]
    assert mode_of(bits) == "OIL"
    assert sum(simcore.vfd_decode(bits)["right"]) == segments


def test_ads1115_runs_at_860_sps(runs):
    """At the default 8 SPS every AFR reading blocked the loop for 125 ms."""
    stats = simcore.last(runs["readings"], "stats")["stats"]
    assert stats["ads_sps"] == 860


def test_no_alarm_in_normal_operation(runs):
    ev = runs["readings"]
    assert alarm_on_times(ev, T0, 1e12) == []
    assert alarm_level_at(ev, 1e12) == 0


# --- button and dimmer ----------------------------------------------------------

def test_button_cycles_all_modes_in_order(runs):
    ev = runs["modes"]
    # press k ends at T0 + 300 + k * 3000; the mode is read 2.7 s later
    modes = [mode_at(ev, T0 + 3000 * (k + 1)) for k in range(4)]
    assert sorted(modes) == ["BRAKES", "EXHAUST", "OIL", "VOLT"], modes
    order = ["OIL", "EXHAUST", "BRAKES", "VOLT"]
    i = order.index(modes[0])
    assert modes == [order[(i + k) % 4] for k in range(4)]


@pytest.mark.parametrize("offset", scenarios.BOUNCE_OFFSETS)
def test_button_bounce_counts_once(runs, offset):
    ev = runs["button_bounce_%d" % offset]
    assert mode_at(ev, T0) == "OIL"
    assert mode_at(ev, 1e12) == "EXHAUST"


def test_dimmer_changes_contrast(runs):
    ev = runs["modes"]
    t_dim = T0 + 4 * 3000            # "dim 1" comes right after the presses
    assert simcore.last(ev, "oled", before=t_dim)["contrast"] == 255
    assert simcore.last(ev, "oled", before=t_dim + 500)["contrast"] == 25
    assert simcore.last(ev, "oled", before=t_dim + 1000)["contrast"] == 255


# --- alarms ---------------------------------------------------------------------

def test_oil_overheat_alarm(runs):
    ev = runs["oil_hot"]
    on = alarm_on_times(ev, T0, T0 + 12000)
    assert on, "no alarm for 128 C oil"
    edges = [e for e in ev if "alarm" in e and T0 <= e["t"] <= T0 + 12000]
    assert len(edges) >= 4, "alarm output should blink"
    assert inverted_frames(ev, T0), "OLED should flash inverted"
    assert mode_at(ev, T0 + 12000) == "OIL"


def test_oil_overheat_alarm_clears(runs):
    ev = runs["oil_hot"]
    t_end = T0 + 22000
    assert alarm_on_times(ev, t_end - 3000, t_end) == []
    assert alarm_level_at(ev, t_end) == 0


def test_low_oil_pressure_alarm(runs):
    ev = runs["oil_low_pressure"]
    assert alarm_on_times(ev, T0, T0 + 6000)
    assert mode_at(ev, T0 + 6000) == "OIL"


def test_battery_alarm_waits_two_seconds(runs):
    ev = runs["battery_low"]
    on = alarm_on_times(ev, T0)
    assert on, "no alarm for 11.8 V with the engine running"
    assert on[0] - T0 >= 2000
    assert mode_at(ev, T0 + 8000) == "VOLT"


def test_brakes_alarm_and_invalid_reading(runs):
    ev = runs["brakes_hot"]
    assert alarm_on_times(ev, T0, T0 + 5000)
    assert mode_at(ev, T0 + 5000) == "BRAKES"
    # readings above 380 C are treated as invalid and shown as 0 (known limitation)
    assert simcore.csv_rows(ev)[-1]["BRAKES"] == 0


def test_egt_alarm_and_open_thermocouple(runs):
    ev = runs["egt_hot"]
    assert alarm_on_times(ev, T0, T0 + 5000)
    assert mode_at(ev, T0 + 5000) == "EXHAUST"
    assert simcore.csv_rows(ev)[-1]["EGT"] == 0


def oled_top(events, t):
    """Top text line of the OLED (driver view) at time t."""
    return simcore.oled_pixels(simcore.last(events, "oled", before=t))[:30]


def test_short_voltage_dip_is_ignored(runs):
    """1.5 s at 10.5 V is shorter than the 2 s alarm delay: no alarm, and
    neither the VFD nor the OLED may switch to Battery mode."""
    ev = runs["battery_dip"]
    t_dip = T0 + 3300                   # press ends at T0 + 300, then 3 s
    before = mode_at(ev, t_dip)
    assert before != "VOLT"
    assert alarm_on_times(ev, T0) == []
    assert mode_at(ev, 1e12) == before
    # the AFR input is steady, so the OLED top line ("AFR:x.xx") must not change
    assert oled_top(ev, 1e12) == oled_top(ev, t_dip)


# --- needle trail -----------------------------------------------------------------

def left_pattern(bits):
    return simcore.vfd_decode(bits)["left"]


def contiguous(seg):
    on = [i for i, x in enumerate(seg) if x]
    return bool(on) and on == list(range(on[0], on[-1] + 1))


def test_needle_trail_shows_steady_sector(runs):
    ev = runs["needle_trail"]
    t_osc = scenarios.TRAIL_START
    assert mode_at(ev, t_osc) == "EXHAUST"
    # last 3 s of the swing: one steady, contiguous sector, wider than a needle
    window = [left_pattern(e["vfd"]) for e in ev
              if "vfd" in e and t_osc + 3000 <= e["t"] <= scenarios.TRAIL_END]
    assert window
    assert all(contiguous(p) for p in window)
    assert all(p == window[0] for p in window), "sector edges flicker"
    assert sum(window[0]) >= 8


def test_needle_trail_closes_to_needle(runs):
    ev = runs["needle_trail"]
    final = left_pattern(simcore.last(ev, "vfd")["vfd"])
    assert sum(final) == 1
