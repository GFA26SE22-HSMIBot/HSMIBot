import pytest

from robot_agent.adapters.serial_environment import (
    SerialEnvironmentAdapter,
)


def test_parse_valid_environment_payload():
    sample = SerialEnvironmentAdapter.parse_payload({
        "mq2_raw": 261,
        "mq135_raw": 66,
        "temperature_c": 29.4,
        "humidity_pct": 61.0,
        "uptime_ms": 5000,
    })

    assert sample.mq2_raw == 261
    assert sample.mq135_raw == 66
    assert sample.temperature_c == 29.4
    assert sample.humidity_pct == 61.0
    assert sample.uptime_ms == 5000


def test_parse_battery_voltage_from_a3():
    sample = SerialEnvironmentAdapter.parse_payload({
        "mq2_raw": 261,
        "mq135_raw": 66,
        "temperature_c": 29.4,
        "humidity_pct": 61.0,
        "battery_millivolts": 14800,
        "uptime_ms": 5000,
    })
    assert sample.battery_millivolts == 14800


def test_parse_accepts_null_dht_values():
    sample = SerialEnvironmentAdapter.parse_payload({
        "mq2_raw": 261,
        "mq135_raw": 66,
        "temperature_c": None,
        "humidity_pct": None,
        "uptime_ms": 5000,
    })

    assert sample.temperature_c is None
    assert sample.humidity_pct is None


def test_parse_accepts_null_adc_values_without_coercion():
    sample = SerialEnvironmentAdapter.parse_payload({
        "mq2_raw": None,
        "mq135_raw": None,
        "temperature_c": 29.4,
        "humidity_pct": 61.0,
        "uptime_ms": 5000,
    })
    assert sample.mq2_raw is None
    assert sample.mq135_raw is None


def test_parse_rejects_missing_mq2():
    with pytest.raises(ValueError):
        SerialEnvironmentAdapter.parse_payload({
            "mq135_raw": 66,
            "temperature_c": 29.4,
            "humidity_pct": 61.0,
            "uptime_ms": 5000,
        })
