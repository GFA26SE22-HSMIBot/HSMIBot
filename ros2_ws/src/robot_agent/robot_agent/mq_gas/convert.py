"""ADC raw → voltage → Rs → Rs/R0 → estimated ppm for MQ modules.

Single real path only: persisted hardware + R0 from calibrate_cli.
Never invents R0 at startup and never clamps ppm into the datasheet band.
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
    PROPANE_CURVE,
    ScaleExponentCurve,
)


UNCALIBRATED = 'UNCALIBRATED'
WARMING_UP = 'WARMING_UP'
CALIBRATED = 'CALIBRATED'
INVALID = 'INVALID'

MEASUREMENT_UNAVAILABLE = 'UNAVAILABLE'
MEASUREMENT_READY = 'READY'
BELOW_RANGE = 'BELOW_RANGE'
OUT_OF_RANGE = 'OUT_OF_RANGE'

# Legacy wire token: calibrated + in-band ppm (older Backend consumers).
READY = 'READY'
MISSING_HARDWARE_CONFIG = 'MISSING_HARDWARE_CONFIG'
INVALID_ADC = 'INVALID_ADC'
CO2_REFERENCE = 'CO2_REFERENCE'
PROPANE_EQ = 'PROPANE_EQ'
CO2_EQ = 'CO2_EQ'


@dataclass(frozen=True)
class GasEstimate:
    """One sensor conversion.

    Telemetry carries display estimates when the calibration reference matches the model.
    Only in-range results from a verified model qualify for ppm alerts.
    """

    gas: str
    calibration_status: str
    measurement_status: str = MEASUREMENT_UNAVAILABLE
    ppm: float | None = None
    rs_ohm: float | None = None
    ratio: float | None = None
    voltage: float | None = None
    verified_for_alerts: bool = False

    def as_wire(self) -> dict[str, Any]:
        wire_cal = self.calibration_status
        if (
            self.calibration_status == CALIBRATED
            and self.measurement_status == MEASUREMENT_READY
            and self.ppm is not None
            and not self.verified_for_alerts
        ):
            # The legacy READY token is display-only. CALIBRATED + READY qualifies for alerts.
            wire_cal = READY
        value = {
            'gas': self.gas,
            'calibrationStatus': wire_cal,
            'measurementStatus': self.measurement_status,
            'ppm': None if self.ppm is None else round(self.ppm, 1),
        }
        rs_ohm = None if self.rs_ohm is None else round(self.rs_ohm, 1)
        ratio = None if self.ratio is None else round(self.ratio, 4)
        if rs_ohm is not None and 0 < rs_ohm <= 1e9:
            value['rsOhm'] = rs_ohm
        if ratio is not None and 0 < ratio <= 1e6:
            value['rsOverR0'] = ratio
        return value


@dataclass
class SensorHardware:
    rl_ohm: float | None
    r0_ohm: float | None
    target_gas: str
    r0_reference: str = 'CLEAN_AIR'
    verified_ppm_model: str | None = None
    ppm_curve: ScaleExponentCurve | None = None


@dataclass
class MqHardwareConfig:
    adc_bits: int = 10
    vref_volts: float | None = None
    vcc_volts: float | None = None
    warmup_seconds: float = 180.0
    mq2: SensorHardware = field(
        default_factory=lambda: SensorHardware(5000.0, None, PROPANE_EQ))
    mq135: SensorHardware = field(
        default_factory=lambda: SensorHardware(10000.0, None, CO2_EQ))
    started_monotonic: float | None = None
    source_path: str | None = None


def _positive(value: Any) -> float | None:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) and number > 0 else None


def default_config() -> MqHardwareConfig:
    """Typical Mega + breakout RL/Vref defaults; R0 must be calibrated separately."""
    return MqHardwareConfig(
        adc_bits=10,
        vref_volts=5.0,
        vcc_volts=5.0,
        warmup_seconds=180.0,
    )


# Backward-compatible alias used by older call sites / tests.
production_config = default_config


def _ppm_curve(config: dict[str, Any], gas: str) -> ScaleExponentCurve | None:
    model = config.get('ppm_curve')
    if model is None:
        return None
    if not isinstance(model, dict):
        raise ValueError('ppm_curve must be an object')
    scale = _positive(model.get('a'))
    exponent_magnitude = _positive(-model['b']) if type(model.get('b')) in (int, float) else None
    lower = _positive(model.get('min_ppm'))
    upper = _positive(model.get('max_ppm'))
    provenance = model.get('source')
    if (scale is None or exponent_magnitude is None or lower is None or upper is None
            or not lower < upper <= 1_000_000 or not isinstance(provenance, str) or not provenance.strip()):
        raise ValueError('ppm_curve requires positive a, negative b, ordered range and source')
    if gas == PROPANE_EQ and not 300 <= lower < upper <= 10_000:
        raise ValueError('propane curve range must be within 300–10000 ppm')
    return ScaleExponentCurve(gas, scale, -exponent_magnitude, lower, upper, provenance)


def parse_config(raw: dict[str, Any]) -> MqHardwareConfig:
    hw = raw.get('hardware') if isinstance(raw.get('hardware'), dict) else raw
    adc_bits = int(hw.get('adc_bits', 10))
    if adc_bits < 8 or adc_bits > 16:
        raise ValueError('adc_bits out of range')
    warmup_seconds = float(raw.get('warmup_seconds', hw.get('warmup_seconds', 180.0)))
    if not math.isfinite(warmup_seconds) or warmup_seconds < 0:
        raise ValueError('warmup_seconds must be finite and non-negative')
    mq2 = hw.get('mq2') if isinstance(hw.get('mq2'), dict) else {}
    mq135 = hw.get('mq135') if isinstance(hw.get('mq135'), dict) else {}
    return MqHardwareConfig(
        adc_bits=adc_bits,
        vref_volts=_positive(hw.get('vref_volts')),
        vcc_volts=_positive(hw.get('vcc_volts')),
        warmup_seconds=warmup_seconds,
        mq2=SensorHardware(
            rl_ohm=_positive(mq2.get('rl_ohm')),
            r0_ohm=_positive(mq2.get('r0_ohm')),
            target_gas=str(mq2.get('target_gas', PROPANE_EQ)).upper(),
            r0_reference=str(mq2.get('r0_reference', 'CLEAN_AIR')).upper(),
            verified_ppm_model=mq2.get('verified_ppm_model'),
            ppm_curve=_ppm_curve(mq2, PROPANE_EQ),
        ),
        mq135=SensorHardware(
            rl_ohm=_positive(mq135.get('rl_ohm')),
            r0_ohm=_positive(mq135.get('r0_ohm')),
            target_gas=str(mq135.get('target_gas', 'CO2_EQ')).upper(),
            r0_reference=str(mq135.get('r0_reference', 'CLEAN_AIR')).upper(),
            verified_ppm_model=mq135.get('verified_ppm_model'),
            ppm_curve=_ppm_curve(mq135, CO2_EQ),
        ),
    )


def load_config_file(path: str | Path) -> MqHardwareConfig:
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError('mq config must be a JSON object')
    cfg = parse_config(data)
    cfg.source_path = str(Path(path).resolve())
    return cfg


def save_r0(
    path: str | Path,
    mq2_r0: float | None = None,
    mq135_r0: float | None = None,
    *,
    mq135_reference_ppm: float | None = None,
) -> None:
    """Persist R0 into JSON so the next robot start reuses calibration."""
    target = Path(path)
    if target.is_file():
        data = json.loads(target.read_text(encoding='utf-8'))
        if not isinstance(data, dict):
            data = {}
        # Drop obsolete demo_mode if an older file still carries it.
        data.pop('demo_mode', None)
    else:
        data = {
            'warmup_seconds': 180,
            'hardware': {
                'adc_bits': 10,
                'vref_volts': 5.0,
                'vcc_volts': 5.0,
                'mq2': {
                    'rl_ohm': 5000,
                    'target_gas': PROPANE_EQ,
                    'r0_reference': 'CLEAN_AIR',
                },
                'mq135': {
                    'rl_ohm': 10000,
                    'target_gas': CO2_EQ,
                    'r0_reference': 'CLEAN_AIR',
                },
            },
        }
    hardware = data.get('hardware')
    if not isinstance(hardware, dict):
        hardware = data
    hardware.pop('demo_mode', None)
    if mq2_r0 is not None:
        sensor = hardware.setdefault('mq2', {})
        sensor['r0_ohm'] = round(float(mq2_r0), 2)
        sensor['calibrated_at'] = time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
        sensor.pop('verified_ppm_model', None)
    if mq135_r0 is not None:
        sensor = hardware.setdefault('mq135', {})
        sensor['r0_ohm'] = round(float(mq135_r0), 2)
        sensor['calibrated_at'] = time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
        sensor.pop('verified_ppm_model', None)
        if mq135_reference_ppm is not None:
            sensor['r0_reference'] = CO2_REFERENCE
            sensor['r0_reference_ppm'] = mq135_reference_ppm
        else:
            sensor['r0_reference'] = 'CLEAN_AIR'
            sensor.pop('r0_reference_ppm', None)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(data, indent=2, sort_keys=True) + '\n', encoding='utf-8')


def adc_to_voltage(adc: int, adc_bits: int, vref_volts: float) -> float:
    full_scale = (1 << adc_bits) - 1
    return (adc / full_scale) * vref_volts


def voltage_to_rs(voltage: float, vcc_volts: float, rl_ohm: float) -> float | None:
    if voltage <= 0 or voltage >= vcc_volts:
        return None
    return rl_ohm * (vcc_volts - voltage) / voltage


def _raw_ppm(curve, ratio: float) -> float | None:
    if ratio <= 0:
        return None
    if hasattr(curve, 'ratio_at_ref'):
        if curve.slope == 0:
            return None
        raw = curve.ref_ppm * (ratio / curve.ratio_at_ref) ** (1.0 / curve.slope)
    else:
        raw = curve.scale * (ratio ** curve.exponent)
    return raw if math.isfinite(raw) else None


def classify_ppm(curve, ratio: float) -> tuple[str, float | None]:
    """Map ratio → (measurement_status, ppm).

    Never clamps. Out-of-band results still return the calculated ppm with
    BELOW_RANGE / OUT_OF_RANGE (extrapolated, lower confidence).
    """
    try:
        raw = _raw_ppm(curve, ratio)
    except (OverflowError, ZeroDivisionError):
        return OUT_OF_RANGE, None
    if raw is None or raw < 0:
        return OUT_OF_RANGE, None
    if raw < curve.ppm_min:
        return BELOW_RANGE, raw
    if raw > curve.ppm_max:
        return OUT_OF_RANGE, raw
    return MEASUREMENT_READY, raw


class MqConverter:
    """Warm-up gate + persisted R0 only. Never invents a session baseline."""

    def __init__(self, config: MqHardwareConfig, monotonic=time.monotonic):
        self.config = config
        self._monotonic = monotonic
        if config.started_monotonic is None:
            config.started_monotonic = monotonic()

    def _sensor_cfg(self, sensor: str) -> SensorHardware:
        return self.config.mq2 if sensor == 'mq2' else self.config.mq135

    def _estimate_shell(
        self,
        gas: str,
        calibration_status: str,
        measurement_status: str = MEASUREMENT_UNAVAILABLE,
        *,
        ppm: float | None = None,
        rs_ohm: float | None = None,
        ratio: float | None = None,
        voltage: float | None = None,
        verified_for_alerts: bool = False,
    ) -> GasEstimate:
        return GasEstimate(
            gas=gas,
            calibration_status=calibration_status,
            measurement_status=measurement_status,
            ppm=ppm,
            rs_ohm=rs_ohm,
            ratio=ratio,
            voltage=voltage,
            verified_for_alerts=verified_for_alerts,
        )

    def estimate(
        self, sensor: str, adc: int | None, *,
        relative_only: bool = False, telemetry: bool = False,
    ) -> GasEstimate:
        cfg = self._sensor_cfg(sensor)
        model = PROPANE_EQ if sensor == 'mq2' else CO2_EQ
        gas = 'RELATIVE_RESPONSE' if relative_only else model if telemetry else cfg.target_gas
        if adc is None or type(adc) is not int:
            return self._estimate_shell(gas, INVALID)
        full_scale = (1 << self.config.adc_bits) - 1
        if not 0 < adc < full_scale:
            return self._estimate_shell(gas, INVALID)

        if self.config.vref_volts is None or self.config.vcc_volts is None or cfg.rl_ohm is None:
            return self._estimate_shell(gas, INVALID)

        elapsed = self._monotonic() - self.config.started_monotonic
        voltage = adc_to_voltage(adc, self.config.adc_bits, self.config.vref_volts)
        rs = voltage_to_rs(voltage, self.config.vcc_volts, cfg.rl_ohm)
        if rs is None:
            return self._estimate_shell(gas, INVALID, voltage=voltage)

        if elapsed < self.config.warmup_seconds:
            return self._estimate_shell(
                gas, WARMING_UP, MEASUREMENT_UNAVAILABLE, rs_ohm=rs, voltage=voltage)

        if cfg.r0_ohm is None:
            return self._estimate_shell(
                gas, UNCALIBRATED, MEASUREMENT_UNAVAILABLE, rs_ohm=rs, voltage=voltage)

        ratio = rs / cfg.r0_ohm
        verified = cfg.verified_ppm_model == model
        fitted_curve = None
        if cfg.r0_reference == 'CLEAN_AIR' and gas == model:
            fitted_curve = cfg.ppm_curve
            if fitted_curve is None and gas == PROPANE_EQ:
                fitted_curve = PROPANE_CURVE
        if relative_only or (telemetry and (fitted_curve is None or (gas == CO2_EQ and not verified))):
            return self._estimate_shell(
                gas, CALIBRATED, rs_ohm=rs, ratio=ratio, voltage=voltage)
        curve = fitted_curve or (MQ2_CURVES if sensor == 'mq2' else MQ135_CURVES).get(gas)
        if curve is None:
            return self._estimate_shell(
                gas, INVALID, MEASUREMENT_UNAVAILABLE, rs_ohm=rs, ratio=ratio, voltage=voltage)

        measurement, ppm = classify_ppm(curve, ratio)
        if telemetry and measurement != MEASUREMENT_READY:
            ppm = None
        return self._estimate_shell(
            gas, CALIBRATED, measurement,
            ppm=ppm, rs_ohm=rs, ratio=ratio, voltage=voltage,
            verified_for_alerts=telemetry and verified and measurement == MEASUREMENT_READY)

    def calibrate_clean_air(self, sensor: str, adc: int) -> float:
        rs = self._calibration_resistance(sensor, adc)
        cfg = self._sensor_cfg(sensor)
        if sensor == 'mq2' and cfg.r0_reference == 'DATASHEET_H2_1000PPM':
            return rs / MQ2_CLEAN_AIR_RS_OVER_R0
        return rs

    def calibrate_co2_reference(self, adc: int, reference_ppm: float) -> float:
        curve = MQ135_CURVES['CO2_EQ']
        if not curve.ppm_min <= reference_ppm <= curve.ppm_max:
            raise RuntimeError('CO2 reference ppm is outside the CO2_EQ model range')
        rs = self._calibration_resistance('mq135', adc)
        ratio = (reference_ppm / curve.scale) ** (1.0 / curve.exponent)
        return rs / ratio

    def _calibration_resistance(self, sensor: str, adc: int) -> float:
        cfg = self._sensor_cfg(sensor)
        if self.config.vref_volts is None or self.config.vcc_volts is None or cfg.rl_ohm is None:
            raise RuntimeError('hardware vref/vcc/rl required before calibration')
        if not 0 < adc < (1 << self.config.adc_bits) - 1:
            raise RuntimeError('ADC is saturated or out of range for calibration')
        voltage = adc_to_voltage(adc, self.config.adc_bits, self.config.vref_volts)
        rs = voltage_to_rs(voltage, self.config.vcc_volts, cfg.rl_ohm)
        if rs is None:
            raise RuntimeError('ADC out of divider range for calibration')
        return rs

    def apply_persisted_r0(self, sensor: str, r0_ohm: float) -> None:
        """Update in-memory R0 after calibrate_cli without process restart."""
        self._sensor_cfg(sensor).r0_ohm = float(r0_ohm)


def default_config_paths() -> list[Path]:
    env = os.environ.get('HSMIBOT_MQ_CONFIG')
    paths = []
    if env:
        paths.append(Path(env))
    paths.extend([
        Path('/etc/hsmibot/mq_calibration.json'),
        Path.home() / '.config' / 'hsmibot' / 'mq_calibration.json',
        # Container/runtime homes used on the robot bring-up image.
        Path('/home/ubuntu/.config/hsmibot/mq_calibration.json'),
        Path('/home/hsmibot/.config/hsmibot/mq_calibration.json'),
        # src layout: .../repo/ros2_ws/src/robot_agent/robot_agent/mq_gas → parents[5]=repo
        Path(__file__).resolve().parents[5] / 'ops' / 'environment' / 'mq_calibration.json',
        # build layout: .../repo/ros2_ws/build/robot_agent/... → parents[4]=repo
        Path(__file__).resolve().parents[4] / 'ops' / 'environment' / 'mq_calibration.json',
    ])
    return paths


def load_converter(path: str | Path | None = None) -> MqConverter | None:
    """Load converter from calibration file, else defaults without R0 (UNCALIBRATED)."""
    if os.environ.get('HSMIBOT_MQ_DISABLE', '').strip().lower() in ('1', 'true', 'yes'):
        return None
    candidates = [Path(path)] if path else default_config_paths()
    for candidate in candidates:
        if candidate is None or not candidate.is_file():
            continue
        try:
            return MqConverter(load_config_file(candidate))
        except (OSError, ValueError, json.JSONDecodeError, TypeError):
            continue
    return MqConverter(default_config())
