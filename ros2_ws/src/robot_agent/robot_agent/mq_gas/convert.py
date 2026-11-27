"""ADC raw → voltage → Rs → Rs/R0 → estimated ppm for MQ modules.

Demo mode (default for coursework): typical Mega 5 V + common RL, short warm-up,
and auto R0 from the first sample after warm-up so ppm moves relatively with gas
exposure. Numbers are approximate — not lab-grade.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
import time
from pathlib import Path
from typing import Any

from robot_agent.mq_gas.curves import (
    MQ135_CURVES,
    MQ2_CLEAN_AIR_RS_OVER_R0,
    MQ2_CURVES,
)


READY = 'READY'
UNCALIBRATED = 'UNCALIBRATED'
WARMING_UP = 'WARMING_UP'
MISSING_HARDWARE_CONFIG = 'MISSING_HARDWARE_CONFIG'
INVALID_ADC = 'INVALID_ADC'
OUT_OF_RANGE = 'OUT_OF_RANGE'


@dataclass(frozen=True)
class GasEstimate:
    """One sensor's conversion outcome. ``ppm`` is null unless status is READY."""

    gas: str
    calibration_status: str
    ppm: float | None = None
    rs_ohm: float | None = None
    ratio: float | None = None
    voltage: float | None = None

    def as_wire(self) -> dict[str, Any]:
        value = {
            'gas': self.gas,
            'calibrationStatus': self.calibration_status,
            'ppm': None if self.ppm is None else round(self.ppm, 1),
        }
        if self.rs_ohm is not None and math.isfinite(self.rs_ohm):
            value['rsOhm'] = round(self.rs_ohm, 1)
        if self.ratio is not None and math.isfinite(self.ratio):
            value['rsOverR0'] = round(self.ratio, 4)
        return value


@dataclass
class SensorHardware:
    rl_ohm: float | None
    r0_ohm: float | None
    target_gas: str
    r0_reference: str = 'CLEAN_AIR'


@dataclass
class MqHardwareConfig:
    adc_bits: int = 10
    vref_volts: float | None = None
    vcc_volts: float | None = None
    warmup_seconds: float = 30.0
    demo_mode: bool = True
    mq2: SensorHardware = field(default_factory=lambda: SensorHardware(5000.0, None, 'SMOKE', 'DATASHEET_H2_1000PPM'))
    mq135: SensorHardware = field(default_factory=lambda: SensorHardware(10000.0, None, 'CO2_EQ', 'CLEAN_AIR'))
    started_monotonic: float | None = None


def _positive(value: Any) -> float | None:
    if value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) and number > 0 else None


def demo_config() -> MqHardwareConfig:
    """Coursework defaults: Mega 5 V, common breakout RL, short warm-up, auto R0."""
    return MqHardwareConfig(
        adc_bits=10,
        vref_volts=5.0,
        vcc_volts=5.0,
        warmup_seconds=30.0,
        demo_mode=True,
        mq2=SensorHardware(5000.0, None, 'SMOKE', 'DATASHEET_H2_1000PPM'),
        mq135=SensorHardware(10000.0, None, 'CO2_EQ', 'CLEAN_AIR'),
    )


def parse_config(raw: dict[str, Any]) -> MqHardwareConfig:
    hw = raw.get('hardware') if isinstance(raw.get('hardware'), dict) else raw
    adc_bits = int(hw.get('adc_bits', 10))
    if adc_bits < 8 or adc_bits > 16:
        raise ValueError('adc_bits out of range')
    mq2 = hw.get('mq2') if isinstance(hw.get('mq2'), dict) else {}
    mq135 = hw.get('mq135') if isinstance(hw.get('mq135'), dict) else {}
    demo = bool(raw.get('demo_mode', hw.get('demo_mode', True)))
    # Demo fills typical Mega/module numbers when the operator left fields blank.
    vref = _positive(hw.get('vref_volts'))
    vcc = _positive(hw.get('vcc_volts'))
    mq2_rl = _positive(mq2.get('rl_ohm'))
    mq135_rl = _positive(mq135.get('rl_ohm'))
    if demo:
        vref = vref if vref is not None else 5.0
        vcc = vcc if vcc is not None else 5.0
        mq2_rl = mq2_rl if mq2_rl is not None else 5000.0
        mq135_rl = mq135_rl if mq135_rl is not None else 10000.0
    return MqHardwareConfig(
        adc_bits=adc_bits,
        vref_volts=vref,
        vcc_volts=vcc,
        warmup_seconds=float(raw.get('warmup_seconds', hw.get('warmup_seconds', 30.0 if demo else 180.0))),
        demo_mode=demo,
        mq2=SensorHardware(
            rl_ohm=mq2_rl,
            r0_ohm=_positive(mq2.get('r0_ohm')),
            target_gas=str(mq2.get('target_gas', 'SMOKE')).upper(),
            r0_reference=str(mq2.get('r0_reference', 'DATASHEET_H2_1000PPM')).upper(),
        ),
        mq135=SensorHardware(
            rl_ohm=mq135_rl,
            r0_ohm=_positive(mq135.get('r0_ohm')),
            target_gas=str(mq135.get('target_gas', 'CO2_EQ')).upper(),
            r0_reference=str(mq135.get('r0_reference', 'CLEAN_AIR')).upper(),
        ),
    )


def load_config_file(path: str | Path) -> MqHardwareConfig:
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError('mq config must be a JSON object')
    return parse_config(data)


def save_r0(path: str | Path, mq2_r0: float | None = None, mq135_r0: float | None = None) -> None:
    target = Path(path)
    data = json.loads(target.read_text(encoding='utf-8')) if target.is_file() else {'hardware': {}, 'demo_mode': True}
    hardware = data.setdefault('hardware', {})
    if mq2_r0 is not None:
        hardware.setdefault('mq2', {})['r0_ohm'] = round(float(mq2_r0), 2)
    if mq135_r0 is not None:
        hardware.setdefault('mq135', {})['r0_ohm'] = round(float(mq135_r0), 2)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(data, indent=2, sort_keys=True) + '\n', encoding='utf-8')


def adc_to_voltage(adc: int, adc_bits: int, vref_volts: float) -> float:
    full_scale = (1 << adc_bits) - 1
    return (adc / full_scale) * vref_volts


def voltage_to_rs(voltage: float, vcc_volts: float, rl_ohm: float) -> float | None:
    if voltage <= 0 or voltage >= vcc_volts:
        return None
    return rl_ohm * (vcc_volts - voltage) / voltage


def _ppm_clamped(curve, ratio: float, demo: bool) -> float | None:
    ppm = curve.ppm_from_ratio(ratio)
    if ppm is not None:
        return ppm
    if not demo or ratio <= 0:
        return None
    if hasattr(curve, 'ratio_at_ref'):
        raw = curve.ref_ppm * (ratio / curve.ratio_at_ref) ** (1.0 / curve.slope)
    else:
        raw = curve.scale * (ratio ** curve.exponent)
    if not math.isfinite(raw):
        return None
    return min(curve.ppm_max, max(curve.ppm_min, raw))


class MqConverter:
    """Warm-up + optional demo auto-baseline R0 so relative ppm appears without lab cal."""

    def __init__(self, config: MqHardwareConfig, monotonic=time.monotonic):
        self.config = config
        self._monotonic = monotonic
        if config.started_monotonic is None:
            config.started_monotonic = monotonic()
        self._session_r0: dict[str, float] = {}

    def _sensor_cfg(self, sensor: str) -> SensorHardware:
        return self.config.mq2 if sensor == 'mq2' else self.config.mq135

    def _effective_r0(self, sensor: str) -> float | None:
        cfg = self._sensor_cfg(sensor)
        if cfg.r0_ohm is not None:
            return cfg.r0_ohm
        return self._session_r0.get(sensor)

    def _baseline_r0(self, sensor: str, rs: float) -> float:
        cfg = self._sensor_cfg(sensor)
        if sensor == 'mq2' and cfg.r0_reference == 'DATASHEET_H2_1000PPM':
            return rs / MQ2_CLEAN_AIR_RS_OVER_R0
        return rs

    def estimate(self, sensor: str, adc: int | None) -> GasEstimate:
        cfg = self._sensor_cfg(sensor)
        gas = cfg.target_gas
        if adc is None or type(adc) is not int:
            return GasEstimate(gas, INVALID_ADC)
        full_scale = (1 << self.config.adc_bits) - 1
        if not 0 <= adc <= full_scale:
            return GasEstimate(gas, INVALID_ADC)

        if self.config.vref_volts is None or self.config.vcc_volts is None or cfg.rl_ohm is None:
            return GasEstimate(gas, MISSING_HARDWARE_CONFIG)

        elapsed = self._monotonic() - (self.config.started_monotonic or self._monotonic())
        voltage = adc_to_voltage(adc, self.config.adc_bits, self.config.vref_volts)
        rs = voltage_to_rs(voltage, self.config.vcc_volts, cfg.rl_ohm)

        if elapsed < self.config.warmup_seconds:
            return GasEstimate(gas, WARMING_UP, rs_ohm=rs, voltage=voltage)

        r0 = self._effective_r0(sensor)
        if r0 is None:
            if self.config.demo_mode and rs is not None:
                # First post-warm-up sample ≈ baseline air for relative demo ppm.
                r0 = self._baseline_r0(sensor, rs)
                self._session_r0[sensor] = r0
            else:
                return GasEstimate(gas, UNCALIBRATED, rs_ohm=rs, voltage=voltage)

        if rs is None:
            return GasEstimate(gas, INVALID_ADC, voltage=voltage)

        ratio = rs / r0
        curve = (MQ2_CURVES if sensor == 'mq2' else MQ135_CURVES).get(gas)
        if curve is None:
            return GasEstimate(gas, MISSING_HARDWARE_CONFIG, rs_ohm=rs, ratio=ratio, voltage=voltage)
        ppm = _ppm_clamped(curve, ratio, self.config.demo_mode)
        if ppm is None:
            return GasEstimate(gas, OUT_OF_RANGE, rs_ohm=rs, ratio=ratio, voltage=voltage)
        return GasEstimate(gas, READY, ppm=ppm, rs_ohm=rs, ratio=ratio, voltage=voltage)

    def calibrate_clean_air(self, sensor: str, adc: int) -> float:
        cfg = self._sensor_cfg(sensor)
        if self.config.vref_volts is None or self.config.vcc_volts is None or cfg.rl_ohm is None:
            raise RuntimeError('hardware vref/vcc/rl required before calibration')
        voltage = adc_to_voltage(adc, self.config.adc_bits, self.config.vref_volts)
        rs = voltage_to_rs(voltage, self.config.vcc_volts, cfg.rl_ohm)
        if rs is None:
            raise RuntimeError('ADC out of divider range for calibration')
        return self._baseline_r0(sensor, rs)


def default_config_paths() -> list[Path]:
    env = os.environ.get('HSMIBOT_MQ_CONFIG')
    paths = []
    if env:
        paths.append(Path(env))
    paths.extend([
        Path('/etc/hsmibot/mq_calibration.json'),
        Path.home() / '.config' / 'hsmibot' / 'mq_calibration.json',
        Path(__file__).resolve().parents[5] / 'ops' / 'environment' / 'mq_calibration.json',
    ])
    return paths


def load_converter(path: str | Path | None = None) -> MqConverter | None:
    """Load converter; coursework default is always-on demo mode unless disabled."""
    if os.environ.get('HSMIBOT_MQ_DISABLE', '').strip() in ('1', 'true', 'TRUE', 'yes'):
        return None
    candidates = [Path(path)] if path else default_config_paths()
    for candidate in candidates:
        if candidate is None or not candidate.is_file():
            continue
        try:
            return MqConverter(load_config_file(candidate))
        except (OSError, ValueError, json.JSONDecodeError, TypeError):
            continue
    # No file: still enable relative ppm for the student demo.
    return MqConverter(demo_config())
