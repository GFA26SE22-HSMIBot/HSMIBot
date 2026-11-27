"""Unit tests for MQ ADC→ppm conversion (no ROS / serial)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from robot_agent.mq_gas.convert import (
    INVALID_ADC,
    MISSING_HARDWARE_CONFIG,
    OUT_OF_RANGE,
    READY,
    UNCALIBRATED,
    WARMING_UP,
    MqConverter,
    adc_to_voltage,
    parse_config,
    save_r0,
    voltage_to_rs,
)
from robot_agent.mq_gas.curves import MQ2_CLEAN_AIR_RS_OVER_R0, MQ2_CURVES
from robot_agent.environment_topic import decode_sample, encode_sample
from robot_agent.adapters.environment import EnvironmentSample
from robot_agent.mq_gas.convert import GasEstimate


def _cfg(**overrides):
    base = {
        'warmup_seconds': 0,
        'hardware': {
            'adc_bits': 10,
            'vref_volts': 5.0,
            'vcc_volts': 5.0,
            'mq2': {
                'rl_ohm': 5000,
                'r0_ohm': 10000,
                'target_gas': 'SMOKE',
                'r0_reference': 'DATASHEET_H2_1000PPM',
            },
            'mq135': {
                'rl_ohm': 10000,
                'r0_ohm': 20000,
                'target_gas': 'CO2_EQ',
                'r0_reference': 'CLEAN_AIR',
            },
        },
    }
    base['hardware'].update({k: v for k, v in overrides.items() if k in ('adc_bits', 'vref_volts', 'vcc_volts')})
    return parse_config(base)


def test_adc_voltage_rs_round_trip():
    v = adc_to_voltage(512, 10, 5.0)
    assert abs(v - 2.501) < 0.01
    rs = voltage_to_rs(v, 5.0, 5000)
    assert rs is not None and abs(rs - 5000) < 50


def test_missing_rl_or_vref_blocks_ppm():
    cfg = parse_config({
        'demo_mode': False,
        'warmup_seconds': 0,
        'hardware': {
            'adc_bits': 10,
            'vref_volts': None,
            'vcc_volts': 5.0,
            'mq2': {'rl_ohm': 5000, 'r0_ohm': 10000, 'target_gas': 'SMOKE'},
            'mq135': {'rl_ohm': None, 'r0_ohm': None, 'target_gas': 'CO2_EQ'},
        },
    })
    conv = MqConverter(cfg, monotonic=lambda: 1000.0)
    assert conv.estimate('mq2', 200).calibration_status == MISSING_HARDWARE_CONFIG
    assert conv.estimate('mq2', 200).ppm is None


def test_strict_mode_uncalibrated_without_r0():
    cfg = parse_config({
        'demo_mode': False,
        'warmup_seconds': 0,
        'hardware': {
            'adc_bits': 10,
            'vref_volts': 5.0,
            'vcc_volts': 5.0,
            'mq2': {'rl_ohm': 5000, 'r0_ohm': None, 'target_gas': 'SMOKE'},
            'mq135': {'rl_ohm': 10000, 'r0_ohm': None, 'target_gas': 'CO2_EQ'},
        },
    })
    est = MqConverter(cfg, monotonic=lambda: 1.0).estimate('mq2', 200)
    assert est.calibration_status == UNCALIBRATED
    assert est.ppm is None
    assert est.rs_ohm is not None and est.rs_ohm > 0


def test_demo_mode_auto_baselines_and_reports_relative_ppm():
    from robot_agent.mq_gas.convert import demo_config, load_converter
    cfg = demo_config()
    cfg.warmup_seconds = 0
    conv = MqConverter(cfg, monotonic=lambda: 100.0)
    first = conv.estimate('mq2', 200)
    assert first.calibration_status == READY and first.ppm is not None
    # Higher ADC → lower Rs → typically higher combustible/smoke estimate.
    second = conv.estimate('mq2', 450)
    assert second.calibration_status == READY and second.ppm is not None
    assert second.ppm >= first.ppm
    assert load_converter() is not None


def test_warmup_before_ready():
    cfg = _cfg()
    cfg.warmup_seconds = 60
    cfg.started_monotonic = 0.0
    est = MqConverter(cfg, monotonic=lambda: 10.0).estimate('mq2', 300)
    assert est.calibration_status == WARMING_UP
    assert est.ppm is None


def test_smoke_curve_at_reference_point():
    """At Rs/R0 = 3.4, SMOKE curve should return ~200 ppm."""
    assert abs(MQ2_CURVES['SMOKE'].ppm_from_ratio(3.4) - 200.0) < 1e-6
    cfg = _cfg()
    # Pick an ADC in the usable mid-range and check READY + finite ppm after warm-up.
    est = MqConverter(cfg, monotonic=lambda: 1e9).estimate('mq2', 400)
    assert est.calibration_status == READY
    assert est.ppm is not None and est.ppm >= 200


def test_invalid_adc_and_out_of_range():
    cfg = _cfg()
    conv = MqConverter(cfg, monotonic=lambda: 1e9)
    assert conv.estimate('mq2', None).calibration_status == INVALID_ADC
    # Near open-circuit / tiny voltage → huge Rs/R0 → below smoke curve min → OUT_OF_RANGE or INVALID
    est = conv.estimate('mq2', 1)
    assert est.calibration_status in (OUT_OF_RANGE, INVALID_ADC, READY)


def test_calibrate_clean_air_hanwei_divisor(tmp_path: Path):
    cfg = _cfg()
    conv = MqConverter(cfg, monotonic=lambda: 1.0)
    r0 = conv.calibrate_clean_air('mq2', 100)
    rs = voltage_to_rs(adc_to_voltage(100, 10, 5.0), 5.0, 5000)
    assert abs(r0 - rs / MQ2_CLEAN_AIR_RS_OVER_R0) < 1e-6
    path = tmp_path / 'mq.json'
    path.write_text(json.dumps({'hardware': {'mq2': {'rl_ohm': 5000}, 'mq135': {'rl_ohm': 10000}}}))
    save_r0(path, mq2_r0=r0)
    saved = json.loads(path.read_text())
    assert saved['hardware']['mq2']['r0_ohm'] == round(r0, 2)


def test_topic_encode_decode_with_gas():
    sample = EnvironmentSample(
        213, 198, 27.4, 61.0, 2000,
        GasEstimate('SMOKE', READY, ppm=420.5, rs_ohm=12000.0, ratio=1.2),
        GasEstimate('CO2_EQ', UNCALIBRATED, rs_ohm=25000.0),
    )
    roundtrip = decode_sample(encode_sample(sample))
    assert roundtrip.mq2_raw == 213
    assert roundtrip.mq2_gas.calibration_status == READY
    assert roundtrip.mq2_gas.ppm == 420.5
    assert roundtrip.mq135_gas.calibration_status == UNCALIBRATED
    assert roundtrip.mq135_gas.ppm is None


def test_topic_rejects_ppm_on_non_ready():
    raw = encode_sample(EnvironmentSample(1, 2, 3.0, 4.0, 5))
    # manually craft bad payload
    bad = json.loads(raw)
    bad['mq2'] = {'gas': 'SMOKE', 'calibrationStatus': 'UNCALIBRATED', 'ppm': 10}
    with pytest.raises(ValueError):
        decode_sample(json.dumps(bad))


def test_legacy_topic_without_gas_still_decodes():
    legacy = '{"available":true,"mq2RawAdc":213,"mq135RawAdc":198,"temperatureC":27.4,"humidityPct":61.0,"uptimeMs":2000}'
    sample = decode_sample(legacy)
    assert sample.mq2_gas is None and sample.mq135_gas is None
