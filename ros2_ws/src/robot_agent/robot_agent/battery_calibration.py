"""Pi-side scale for Arduino A3 battery millivolts (no firmware flash required).

The Mega firmware assumes a 5:1 0–25 V module. Until a multimeter confirms the
true pack voltage, operators may set a provisional ``mvScale`` so MQTT/Backend
see 4S endpoints (12.8–16.8 V) instead of the raw under-read.

Optional ``maxMillivolts`` (default from ``assumedFullMillivolts``) hard-caps the
published value so a 4S pack never reports above a full charge (16.8 V).
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Optional

from robot_agent.adapters.environment import EnvironmentSample

# Keep parity with environment_topic / Gateway acceptance.
_MAX_BATTERY_MILLIVOLTS = 25000


@dataclass(frozen=True)
class BatteryCalibration:
    """Pi-side A3 millivolt correction."""

    mv_scale: float = 1.0
    max_millivolts: Optional[int] = None


def default_config_paths() -> list[Path]:
    env = os.environ.get('HSMIBOT_BATTERY_CONFIG')
    paths: list[Path] = []
    if env:
        paths.append(Path(env))
    paths.extend([
        Path('/etc/hsmibot/battery_calibration.json'),
        Path.home() / '.config' / 'hsmibot' / 'battery_calibration.json',
        Path('/home/ubuntu/.config/hsmibot/battery_calibration.json'),
        Path('/home/hsmibot/.config/hsmibot/battery_calibration.json'),
        # src: .../repo/ros2_ws/src/robot_agent/robot_agent → parents[4]=repo
        Path(__file__).resolve().parents[4] / 'ops' / 'environment' / 'battery_calibration.json',
        # build: .../repo/ros2_ws/build/robot_agent/... → parents[3]=repo
        Path(__file__).resolve().parents[3] / 'ops' / 'environment' / 'battery_calibration.json',
    ])
    return paths


def _positive_float(value) -> Optional[float]:
    try:
        scale = float(value)
    except (TypeError, ValueError):
        return None
    return scale if scale > 0 else None


def _positive_int(value) -> Optional[int]:
    try:
        if isinstance(value, bool):
            return None
        number = int(value)
    except (TypeError, ValueError):
        return None
    return number if number > 0 else None


def load_battery_calibration(path: str | Path | None = None) -> BatteryCalibration:
    """Load scale and optional publish ceiling.

    Precedence for scale: ``HSMIBOT_BATTERY_MV_SCALE`` env, then JSON ``mvScale``.
    Ceiling: ``HSMIBOT_BATTERY_MAX_MILLIVOLTS`` env, else JSON ``maxMillivolts`` /
    ``assumedFullMillivolts``.
    """
    env_scale = os.environ.get('HSMIBOT_BATTERY_MV_SCALE', '').strip()
    env_max = os.environ.get('HSMIBOT_BATTERY_MAX_MILLIVOLTS', '').strip()
    scale_from_env = _positive_float(env_scale) if env_scale else None
    max_from_env = _positive_int(env_max) if env_max else None
    if env_scale and scale_from_env is None:
        raise ValueError('HSMIBOT_BATTERY_MV_SCALE must be a positive number')
    if env_max and max_from_env is None:
        raise ValueError('HSMIBOT_BATTERY_MAX_MILLIVOLTS must be a positive integer')

    scale = scale_from_env
    max_millivolts = max_from_env
    candidates = [Path(path)] if path else default_config_paths()
    for candidate in candidates:
        if candidate is None or not candidate.is_file():
            continue
        try:
            payload = json.loads(candidate.read_text(encoding='utf-8'))
        except (OSError, UnicodeDecodeError, json.JSONDecodeError):
            continue
        if not isinstance(payload, dict):
            continue
        if scale is None:
            parsed = _positive_float(payload.get('mvScale'))
            if parsed is not None:
                scale = parsed
        if max_millivolts is None:
            for key in ('maxMillivolts', 'assumedFullMillivolts'):
                parsed = _positive_int(payload.get(key))
                if parsed is not None:
                    max_millivolts = parsed
                    break
        if scale is not None and max_millivolts is not None:
            break

    return BatteryCalibration(mv_scale=scale if scale is not None else 1.0,
                              max_millivolts=max_millivolts)


def load_battery_mv_scale(path: str | Path | None = None) -> float:
    """Compatibility helper: return only the millivolt scale factor."""
    return load_battery_calibration(path).mv_scale


def scale_battery_millivolts(
    millivolts: Optional[int],
    scale: float,
    max_millivolts: Optional[int] = None,
) -> Optional[int]:
    """Apply scale, then clamp to the configured full-pack ceiling and MQTT max."""
    if millivolts is None:
        return None
    if type(millivolts) is not int or millivolts <= 0:
        raise ValueError('battery millivolts must be a positive int or null')
    if not (isinstance(scale, (int, float)) and scale > 0):
        raise ValueError('battery scale must be a positive number')
    ceiling = _MAX_BATTERY_MILLIVOLTS
    if max_millivolts is not None:
        if type(max_millivolts) is not int or max_millivolts <= 0:
            raise ValueError('battery max millivolts must be a positive int')
        ceiling = min(ceiling, max_millivolts)
    if scale == 1:
        scaled = millivolts
    else:
        scaled = int(round(millivolts * float(scale)))
    if scaled < 1:
        return None
    return min(scaled, ceiling)


def apply_battery_scale(
    sample: EnvironmentSample,
    scale: float,
    max_millivolts: Optional[int] = None,
) -> EnvironmentSample:
    """Return a sample with scaled/capped ``battery_millivolts``."""
    if sample.battery_millivolts is None:
        return sample
    if scale == 1 and max_millivolts is None:
        return sample
    return replace(
        sample,
        battery_millivolts=scale_battery_millivolts(
            sample.battery_millivolts, scale, max_millivolts=max_millivolts),
    )


def apply_battery_calibration(
    sample: EnvironmentSample,
    calibration: BatteryCalibration,
) -> EnvironmentSample:
    """Apply a loaded ``BatteryCalibration`` to one sample."""
    return apply_battery_scale(
        sample, calibration.mv_scale, max_millivolts=calibration.max_millivolts)
