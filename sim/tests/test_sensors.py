"""Sensor models alone (no emulator)."""

import pytest

import sensors as s


@pytest.mark.parametrize("bar", [0.0, 1.0, 3.5, 5.0, 7.0, 10.0])
def test_pressure_vdo_round_trip(bar):
    code = s.adc_code(s.oil_pressure_volts(bar))
    assert s.fw_oil_pressure(code) == pytest.approx(bar, abs=0.1)


@pytest.mark.parametrize("volts", [8.0, 12.5, 14.1, 18.0])
def test_battery_model(volts):
    code = s.adc_code(s.battery_volts_at_pin(volts))
    assert s.fw_voltage(code) == pytest.approx(volts, abs=0.03)


@pytest.mark.parametrize("temp", [20, 60, 95, 120, 140])
def test_oil_temp_model_within_one_adc_step(temp):
    code = s.adc_code(s.oil_temp_volts(temp))
    assert abs(s.fw_oil_temp(code) - temp) <= s.oil_temp_step(temp) + 0.01


def test_simavr_code_round_trip():
    # mv_for_code() must give simavr's floor(mv * 1023 / 5000) == code
    for code in (0, 1, 500, 1010, 1022):
        assert int(s.mv_for_code(code) * 1023 / 5000) == code


def test_vdo_curve_endpoints():
    assert s.vdo_resistance(0) == 10.0
    assert s.vdo_resistance(10) == 184.0
    assert s.vdo_pressure(s.vdo_resistance(4.5)) == pytest.approx(4.5)
