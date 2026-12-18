"""Unit tests for MQ ADC→ppm conversion (no ROS / serial)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from robot_agent.mq_gas.calibrate_cli import main as calibrate

from robot_agent.mq_gas.convert import (
    BELOW_RANGE,
    CALIBRATED,
    INVALID,
    MEASUREMENT_READY,
    MEASUREMENT_UNAVAILABLE,
    OUT_OF_RANGE,
    READY,
    UNCALIBRATED,
    WARMING_UP,
    GasEstimate,
    MqConverter,
    adc_to_voltage,
    classify_ppm,
    default_config,
    load_converter,
    parse_config,
    production_config,
    save_r0,
    voltage_to_rs,
)
from robot_agent.mq_gas.curves import MQ2_CLEAN_AIR_RS_OVER_R0, MQ2_CURVES, ScaleExponentCurve
from robot_agent.environment_topic import decode_sample, encode_sample
from robot_agent.adapters.environment import EnvironmentSample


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


def test_propane_estimate_only_qualifies_for_alerts_with_verified_model_and_range():
    cfg = default_config()
    cfg.warmup_seconds = 0
    cfg.mq2.r0_ohm = 5000
    cfg.mq2.ppm_curve = ScaleExponentCurve('PROPANE_EQ', 650, -2, 300, 10_000, 'test curve')
    converter = MqConverter(cfg)

    unverified = converter.estimate('mq2', 512, telemetry=True)
    assert unverified.as_wire()['calibrationStatus'] == READY
    assert not unverified.verified_for_alerts
    cfg.mq2.verified_ppm_model = 'PROPANE_EQ'
    in_range = converter.estimate('mq2', 512, telemetry=True)
    assert in_range.gas == 'PROPANE_EQ'
    assert in_range.measurement_status == MEASUREMENT_READY
    assert in_range.as_wire()['calibrationStatus'] == CALIBRATED
    assert in_range.ppm == pytest.approx(650 * in_range.ratio ** -2)
    for adc, status in [(100, BELOW_RANGE), (1022, OUT_OF_RANGE)]:
        estimate = converter.estimate('mq2', adc, telemetry=True)
        assert estimate.measurement_status == status
        assert not estimate.verified_for_alerts
        assert estimate.ppm is None


def test_default_propane_curve_uses_clean_air_r0_for_a_display_estimate():
    cfg = default_config()
    cfg.warmup_seconds = 0
    cfg.mq2.r0_ohm = 50000
    value = MqConverter(cfg).estimate('mq2', 512, telemetry=True)
    assert value.gas == 'PROPANE_EQ'
    assert value.ratio == pytest.approx(0.1, abs=0.001)
    assert 800 < value.ppm < 900
    assert value.as_wire()['calibrationStatus'] == READY


def test_legacy_smoke_curve_never_converts_telemetry():
    cfg = _cfg()
    cfg.warmup_seconds = 0
    value = MqConverter(cfg).estimate('mq2', 512, telemetry=True)
    assert (value.gas, value.measurement_status) == ('PROPANE_EQ', MEASUREMENT_UNAVAILABLE)
    assert value.ppm is None
    assert value.ratio is not None
    assert not value.verified_for_alerts


def test_co2_requires_verified_experimental_fit_with_clean_air_r0(tmp_path):
    path = tmp_path / 'mq.json'
    save_r0(path, mq135_r0=10000)
    raw = json.loads(path.read_text())
    raw['warmup_seconds'] = 0
    sensor = raw['hardware']['mq135']
    sensor['ppm_curve'] = {'a': 650, 'b': -2, 'min_ppm': 300, 'max_ppm': 2000, 'source': 'test fit'}
    path.write_text(json.dumps(raw))
    assert load_converter(path).estimate('mq135', 512, telemetry=True).ppm is None

    sensor['verified_ppm_model'] = 'CO2_EQ'
    path.write_text(json.dumps(raw))
    estimate = load_converter(path).estimate('mq135', 512, telemetry=True)
    assert estimate.gas == 'CO2_EQ'
    assert estimate.as_wire()['ppm'] == round(650 * estimate.ratio ** -2, 1)
    assert estimate.verified_for_alerts
    assert estimate.as_wire()['calibrationStatus'] == CALIBRATED

    assert calibrate(['--config', str(path), '--mq135-adc', '512']) == 0
    assert load_converter(path).estimate('mq135', 512, telemetry=True).ppm is None


def test_saturated_adc_is_invalid_during_warmup_without_r0():
    converter = MqConverter(default_config(), monotonic=lambda: 0.0)
    for adc in (0, 1023, None):
        estimate = converter.estimate('mq2', adc, telemetry=True)
        assert estimate.calibration_status == INVALID
        assert estimate.ppm is None
    assert converter.estimate('mq2', 512, telemetry=True).calibration_status == WARMING_UP


def test_adc_voltage_rs_round_trip():
    v = adc_to_voltage(512, 10, 5.0)
    assert abs(v - 2.501) < 0.01
    rs = voltage_to_rs(v, 5.0, 5000)
    assert rs is not None and abs(rs - 5000) < 50


def test_default_config_has_no_demo_mode():
    cfg = production_config()
    assert not hasattr(cfg, 'demo_mode') or getattr(cfg, 'demo_mode', None) is None
    assert parse_config({'hardware': {'adc_bits': 10}}).mq2.r0_ohm is None


def test_legacy_demo_mode_key_in_file_is_ignored():
    cfg = parse_config({
        'demo_mode': True,
        'warmup_seconds': 0,
        'hardware': {
            'adc_bits': 10,
            'vref_volts': 5.0,
            'vcc_volts': 5.0,
            'mq2': {'rl_ohm': 5000, 'r0_ohm': None, 'target_gas': 'SMOKE'},
            'mq135': {'rl_ohm': 10000, 'r0_ohm': None, 'target_gas': 'CO2_EQ'},
        },
    })
    est = MqConverter(cfg, monotonic=lambda: 1.0).estimate('mq2', 243)
    assert est.calibration_status == UNCALIBRATED
    assert est.ppm is None


def test_missing_rl_or_vref_blocks_ppm():
    cfg = parse_config({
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
    est = conv.estimate('mq2', 200)
    assert est.calibration_status == INVALID
    assert est.ppm is None


def test_uncalibrated_without_r0():
    cfg = parse_config({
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
    assert est.measurement_status == MEASUREMENT_UNAVAILABLE
    assert est.ppm is None
    assert est.rs_ohm is not None and est.rs_ohm > 0


def test_never_auto_baselines_on_restart(tmp_path: Path):
    path = tmp_path / 'mq.json'
    path.write_text(json.dumps({
        'warmup_seconds': 0,
        'hardware': {
            'adc_bits': 10,
            'vref_volts': 5.0,
            'vcc_volts': 5.0,
            'mq2': {'rl_ohm': 5000, 'r0_ohm': None, 'target_gas': 'SMOKE',
                    'r0_reference': 'DATASHEET_H2_1000PPM'},
            'mq135': {'rl_ohm': 10000, 'r0_ohm': None, 'target_gas': 'CO2_EQ',
                      'r0_reference': 'CLEAN_AIR'},
        },
    }))
    first = MqConverter(parse_config(json.loads(path.read_text())), monotonic=lambda: 1.0)
    assert first.estimate('mq2', 243).calibration_status == UNCALIBRATED
    second = MqConverter(parse_config(json.loads(path.read_text())), monotonic=lambda: 1.0)
    assert second.estimate('mq2', 243).ppm is None
    assert second.estimate('mq2', 243).calibration_status == UNCALIBRATED


def test_persisted_r0_survives_restart(tmp_path: Path):
    path = tmp_path / 'mq.json'
    path.write_text(json.dumps({
        'warmup_seconds': 0,
        'hardware': {
            'adc_bits': 10,
            'vref_volts': 5.0,
            'vcc_volts': 5.0,
            'mq2': {'rl_ohm': 5000, 'target_gas': 'SMOKE', 'r0_reference': 'DATASHEET_H2_1000PPM'},
            'mq135': {'rl_ohm': 10000, 'target_gas': 'CO2_EQ', 'r0_reference': 'CLEAN_AIR'},
        },
    }))
    conv = MqConverter(parse_config(json.loads(path.read_text())), monotonic=lambda: 1.0)
    r0 = conv.calibrate_clean_air('mq2', 100)
    save_r0(path, mq2_r0=r0)
    saved = json.loads(path.read_text())
    assert 'demo_mode' not in saved
    assert saved['hardware']['mq2']['r0_ohm'] == round(r0, 2)
    assert 'calibrated_at' in saved['hardware']['mq2']
    reloaded = MqConverter(parse_config(saved), monotonic=lambda: 1.0)
    est = reloaded.estimate('mq2', 400)
    assert est.calibration_status == CALIBRATED
    assert est.measurement_status in (MEASUREMENT_READY, BELOW_RANGE, OUT_OF_RANGE)


def test_save_r0_strips_legacy_demo_mode(tmp_path: Path):
    path = tmp_path / 'mq.json'
    path.write_text(json.dumps({
        'demo_mode': True,
        'hardware': {'mq2': {'rl_ohm': 5000}, 'mq135': {'rl_ohm': 10000}},
    }))
    save_r0(path, mq2_r0=1234.5)
    saved = json.loads(path.read_text())
    assert 'demo_mode' not in saved
    assert saved['hardware']['mq2']['r0_ohm'] == 1234.5


def test_calibrated_ppm_rises_with_adc_when_in_band():
    cfg = _cfg()
    conv = MqConverter(cfg, monotonic=lambda: 100.0)
    # With fixed R0=10000, higher ADC → lower Rs → lower ratio → higher SMOKE ppm
    mid = conv.estimate('mq2', 422)
    higher = conv.estimate('mq2', 600)
    if mid.ppm is not None and higher.ppm is not None:
        assert higher.ppm >= mid.ppm
    else:
        assert mid.measurement_status in (MEASUREMENT_READY, BELOW_RANGE, OUT_OF_RANGE)
        assert higher.measurement_status in (MEASUREMENT_READY, BELOW_RANGE, OUT_OF_RANGE)


def test_warmup_before_ready():
    cfg = _cfg()
    cfg.warmup_seconds = 60
    cfg.started_monotonic = 0.0
    est = MqConverter(cfg, monotonic=lambda: 10.0).estimate('mq2', 300)
    assert est.calibration_status == WARMING_UP
    assert est.ppm is None


def test_relative_mq_telemetry_preserves_adc_and_resistance_without_ppm():
    converter = MqConverter(_cfg(), monotonic=lambda: 1.0)
    sample = EnvironmentSample(199, 178, 26.0, 61.0, 1).with_gas(
        converter.estimate('mq2', 199, relative_only=True),
        converter.estimate('mq135', 178, relative_only=True),
    )
    message = encode_sample(sample)
    payload = json.loads(message)
    assert (payload['mq2RawAdc'], payload['mq135RawAdc']) == (199, 178)
    for sensor, expected_ratio in (('mq2', 2.0704), ('mq135', 2.3736)):
        gas = payload[sensor]
        assert gas['gas'] == 'RELATIVE_RESPONSE'
        assert gas['calibrationStatus'] == CALIBRATED
        assert gas['measurementStatus'] == 'UNAVAILABLE'
        assert gas['ppm'] is None
        assert gas['rsOverR0'] == expected_ratio
    assert decode_sample(message) is not None


def test_smoke_curve_at_reference_point():
    assert abs(MQ2_CURVES['SMOKE'].ppm_from_ratio(3.4) - 200.0) < 1e-6
    status, ppm = classify_ppm(MQ2_CURVES['SMOKE'], 9.8)
    assert status == BELOW_RANGE and ppm is not None and ppm < 200
    cfg = _cfg()
    est = MqConverter(cfg, monotonic=lambda: 1e9).estimate('mq2', 400)
    assert est.calibration_status == CALIBRATED
    assert est.ppm is not None and est.ppm >= 200


def test_invalid_adc_and_out_of_range():
    cfg = _cfg()
    conv = MqConverter(cfg, monotonic=lambda: 1e9)
    assert conv.estimate('mq2', None).calibration_status == INVALID
    est = conv.estimate('mq2', 1)
    assert est.calibration_status == CALIBRATED
    assert est.measurement_status in (OUT_OF_RANGE, BELOW_RANGE)
    assert est.ppm is not None and est.ppm >= 0


def test_extrapolated_ppm_for_low_mid_high_adc():
    """Continuous ppm whenever math works — low/mid/high ADC, no clamp, no null for range."""
    cfg = _cfg()
    conv = MqConverter(cfg, monotonic=lambda: 1e9)
    low = conv.estimate('mq2', 80)
    mid = conv.estimate('mq2', 400)
    high = conv.estimate('mq2', 700)
    assert low.ppm is not None and mid.ppm is not None and high.ppm is not None
    assert low.measurement_status in (BELOW_RANGE, MEASUREMENT_READY, OUT_OF_RANGE)
    assert high.ppm >= mid.ppm >= low.ppm  # higher ADC → lower Rs → higher SMOKE ppm
    # Clean-air-like high Rs/R0 must still yield a number (extrapolated below band)
    clean = classify_ppm(MQ2_CURVES['SMOKE'], 9.8)
    assert clean[0] == BELOW_RANGE and clean[1] is not None
    wire = GasEstimate('SMOKE', CALIBRATED, BELOW_RANGE, ppm=clean[1]).as_wire()
    assert wire['ppm'] == round(clean[1], 1)
    assert wire['calibrationStatus'] == CALIBRATED
    assert wire['measurementStatus'] == BELOW_RANGE


def test_adc_243_uncalibrated_not_200():
    """Audit regression: without R0, ADC 243 must not yield fake 200 ppm."""
    cfg = default_config()
    cfg.warmup_seconds = 0
    est = MqConverter(cfg, monotonic=lambda: 1.0).estimate('mq2', 243)
    assert est.calibration_status == UNCALIBRATED
    assert est.ppm is None


def test_wire_maps_calibrated_ready_to_legacy_ready():
    est = GasEstimate('SMOKE', CALIBRATED, MEASUREMENT_READY, ppm=420.5)
    wire = est.as_wire()
    assert wire['calibrationStatus'] == READY
    assert wire['measurementStatus'] == MEASUREMENT_READY
    assert wire['ppm'] == 420.5
    assert 'demoMode' not in wire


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
        GasEstimate('SMOKE', CALIBRATED, MEASUREMENT_READY, ppm=420.5, rs_ohm=12000.0, ratio=1.2),
        GasEstimate('CO2_EQ', UNCALIBRATED, MEASUREMENT_UNAVAILABLE, rs_ohm=25000.0),
    )
    roundtrip = decode_sample(encode_sample(sample))
    assert roundtrip.mq2_raw == 213
    assert roundtrip.mq2_gas.calibration_status == CALIBRATED
    assert roundtrip.mq2_gas.measurement_status == MEASUREMENT_READY
    assert roundtrip.mq2_gas.ppm == 420.5
    assert roundtrip.mq135_gas.calibration_status == UNCALIBRATED
    assert roundtrip.mq135_gas.ppm is None


def test_topic_rejects_ppm_on_non_ready():
    raw = encode_sample(EnvironmentSample(1, 2, 3.0, 4.0, 5))
    bad = json.loads(raw)
    bad['mq2'] = {'gas': 'SMOKE', 'calibrationStatus': 'UNCALIBRATED', 'ppm': 10}
    with pytest.raises(ValueError):
        decode_sample(json.dumps(bad))


def test_topic_rejects_demo_mode():
    raw = encode_sample(EnvironmentSample(1, 2, 3.0, 4.0, 5))
    bad = json.loads(raw)
    bad['mq2'] = {
        'gas': 'SMOKE', 'calibrationStatus': 'READY', 'ppm': 220,
        'measurementStatus': 'READY', 'demoMode': False,
    }
    with pytest.raises(ValueError):
        decode_sample(json.dumps(bad))


def test_legacy_topic_without_gas_still_decodes():
    legacy = '{"available":true,"mq2RawAdc":213,"mq135RawAdc":198,"temperatureC":27.4,"humidityPct":61.0,"uptimeMs":2000}'
    sample = decode_sample(legacy)
    assert sample.mq2_gas is None and sample.mq135_gas is None


def test_load_converter_respects_disable(monkeypatch):
    monkeypatch.setenv('HSMIBOT_MQ_DISABLE', '1')
    assert load_converter() is None
    monkeypatch.delenv('HSMIBOT_MQ_DISABLE', raising=False)
