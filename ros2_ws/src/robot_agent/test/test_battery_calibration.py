"""Pi-side A3 battery millivolt scale; no ROS or device access."""

import json

import pytest

from robot_agent.adapters.environment import EnvironmentSample
from robot_agent.battery_calibration import (
    BatteryCalibration,
    apply_battery_calibration,
    apply_battery_scale,
    load_battery_calibration,
    load_battery_mv_scale,
    scale_battery_millivolts,
)
from robot_agent.environment_monitor import ConvertingEnvironmentAdapter


def test_scale_battery_millivolts_rounds_and_clamps_to_full():
    assert scale_battery_millivolts(None, 2.935) is None
    assert scale_battery_millivolts(5650, 1.0) == 5650
    assert scale_battery_millivolts(5724, 2.935, max_millivolts=16800) == 16800
    assert scale_battery_millivolts(5800, 2.935, max_millivolts=16800) == 16800
    assert scale_battery_millivolts(10000, 3.0) == 25000


def test_apply_battery_scale_preserves_other_fields():
    sample = EnvironmentSample(213, 198, 27.4, 61.0, 2000, battery_millivolts=5724)
    scaled = apply_battery_scale(sample, 2.935, max_millivolts=16800)
    assert scaled.battery_millivolts == 16800
    assert (scaled.mq2_raw, scaled.temperature_c, scaled.uptime_ms) == (213, 27.4, 2000)
    assert apply_battery_scale(sample, 1.0) is sample


def test_load_battery_calibration_from_env_and_file(monkeypatch, tmp_path):
    monkeypatch.setenv('HSMIBOT_BATTERY_MV_SCALE', '2.935')
    monkeypatch.setenv('HSMIBOT_BATTERY_MAX_MILLIVOLTS', '16800')
    loaded = load_battery_calibration()
    assert loaded == BatteryCalibration(mv_scale=2.935, max_millivolts=16800)
    assert load_battery_mv_scale() == 2.935
    monkeypatch.delenv('HSMIBOT_BATTERY_MV_SCALE')
    monkeypatch.delenv('HSMIBOT_BATTERY_MAX_MILLIVOLTS')
    config = tmp_path / 'battery_calibration.json'
    config.write_text(json.dumps({'mvScale': 2.5, 'assumedFullMillivolts': 16800}), encoding='utf-8')
    assert load_battery_calibration(config) == BatteryCalibration(2.5, 16800)
    assert load_battery_calibration(tmp_path / 'missing.json') == BatteryCalibration()


def test_load_battery_mv_scale_rejects_non_positive_env(monkeypatch):
    monkeypatch.setenv('HSMIBOT_BATTERY_MV_SCALE', '0')
    with pytest.raises(ValueError):
        load_battery_mv_scale()


def test_converting_adapter_applies_battery_calibration():
    class FakeInner:
        def read_sample(self):
            return EnvironmentSample(1, 2, 3.0, 4.0, 5, battery_millivolts=5800)

        def close(self):
            pass

    calibration = BatteryCalibration(mv_scale=2.935, max_millivolts=16800)
    adapter = ConvertingEnvironmentAdapter(
        FakeInner(), converter=None, battery_calibration=calibration)
    assert adapter.read_sample().battery_millivolts == 16800
    assert apply_battery_calibration(
        EnvironmentSample(1, 2, 3.0, 4.0, 5, battery_millivolts=5000),
        calibration,
    ).battery_millivolts == 14675
