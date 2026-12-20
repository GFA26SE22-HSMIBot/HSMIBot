"""Shared ROS topic contract for continuous Arduino environment samples."""

from __future__ import annotations

from collections import deque
import json
import math
import threading
import time

from robot_agent.adapters.environment import EnvironmentSample
from robot_agent.mq_gas.convert import (
    BELOW_RANGE,
    CALIBRATED,
    INVALID,
    INVALID_ADC,
    MEASUREMENT_READY,
    MEASUREMENT_UNAVAILABLE,
    MISSING_HARDWARE_CONFIG,
    OUT_OF_RANGE,
    READY,
    UNCALIBRATED,
    WARMING_UP,
    GasEstimate,
)


ENVIRONMENT_TOPIC = "/environment/telemetry"
ENVIRONMENT_FRESH_SECONDS = 5.0

_REQUIRED = {"available", "mq2RawAdc", "mq135RawAdc", "temperatureC", "humidityPct", "uptimeMs"}
_OPTIONAL = {"mq2", "mq135", "batteryMillivolts", "mq2Adc", "mq135Adc"}
_CALIBRATION = {
    READY, UNCALIBRATED, WARMING_UP, MISSING_HARDWARE_CONFIG, INVALID_ADC, OUT_OF_RANGE,
    CALIBRATED, INVALID, BELOW_RANGE,
}
_MEASUREMENT = {
    MEASUREMENT_UNAVAILABLE, MEASUREMENT_READY, BELOW_RANGE, OUT_OF_RANGE,
}


def _gas_wire(estimate: GasEstimate | None) -> dict | None:
    return None if estimate is None else estimate.as_wire()


def encode_sample(sample: EnvironmentSample | None) -> str:
    """Encode the latest-source state; ``None`` explicitly means unavailable."""
    if sample is None:
        value = {"available": False}
    else:
        value = {
            "available": True,
            "mq2RawAdc": sample.mq2_raw,
            "mq135RawAdc": sample.mq135_raw,
            "temperatureC": sample.temperature_c,
            "humidityPct": sample.humidity_pct,
            "uptimeMs": sample.uptime_ms,
        }
        if sample.filtered_mq:
            value.update(mq2Adc=sample.mq2_adc, mq135Adc=sample.mq135_adc)
        mq2 = _gas_wire(sample.mq2_gas)
        mq135 = _gas_wire(sample.mq135_gas)
        if not sample.filtered_mq and mq2 is not None:
            value["mq2"] = mq2
        if not sample.filtered_mq and mq135 is not None:
            value["mq135"] = mq135
        if sample.battery_millivolts is not None:
            value["batteryMillivolts"] = sample.battery_millivolts
    return json.dumps(value, separators=(",", ":"), allow_nan=False)


def _displayable_ppm(status: str, measurement: str | None, ppm) -> bool:
    """True when wire may carry a calculated ppm (in-band or extrapolated)."""
    if ppm is None:
        return False
    if status == READY:
        return True
    if status != CALIBRATED:
        return False
    return measurement in (MEASUREMENT_READY, BELOW_RANGE, OUT_OF_RANGE, None)


def _decode_gas(raw) -> GasEstimate | None:
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ValueError("invalid gas estimate")
    gas = raw.get("gas")
    status = raw.get("calibrationStatus")
    if type(gas) is not str or not gas or type(status) is not str or status not in _CALIBRATION:
        raise ValueError("invalid gas estimate identity")
    measurement = raw.get("measurementStatus")
    if measurement is None:
        # Legacy robot payloads: READY means in-band ppm; other statuses → UNAVAILABLE.
        if status == READY:
            measurement = MEASUREMENT_READY
        elif status in (BELOW_RANGE, OUT_OF_RANGE):
            measurement = status
        else:
            measurement = MEASUREMENT_UNAVAILABLE
    elif type(measurement) is not str or measurement not in _MEASUREMENT:
        raise ValueError("invalid measurementStatus")
    ppm = raw.get("ppm")
    if ppm is not None and (type(ppm) not in (int, float) or not math.isfinite(ppm) or ppm < 0):
        raise ValueError("invalid gas ppm")
    if _displayable_ppm(status, measurement, ppm):
        pass
    elif ppm is not None:
        raise ValueError("ppm only allowed when calibrated measurement is READY/BELOW_RANGE/OUT_OF_RANGE")
    elif status == READY or (
        status == CALIBRATED and measurement in (MEASUREMENT_READY, BELOW_RANGE, OUT_OF_RANGE)
    ):
        # In-band READY still requires ppm; extrapolated may omit only if math failed.
        if measurement == MEASUREMENT_READY or status == READY:
            raise ValueError("READY estimate requires ppm")
    if "demoMode" in raw:
        raise ValueError("demoMode is not supported")
    rs = raw.get("rsOhm")
    if rs is not None and (type(rs) not in (int, float) or not math.isfinite(rs) or rs <= 0):
        raise ValueError("invalid rsOhm")
    ratio = raw.get("rsOverR0")
    if ratio is not None and (type(ratio) not in (int, float) or not math.isfinite(ratio) or ratio <= 0):
        raise ValueError("invalid rsOverR0")
    # Normalize legacy READY wire into CALIBRATED + READY measurement for in-memory use.
    cal = CALIBRATED if status == READY else status
    if status in (INVALID_ADC, MISSING_HARDWARE_CONFIG):
        cal = INVALID
    return GasEstimate(
        gas=gas,
        calibration_status=cal,
        measurement_status=measurement,
        ppm=None if ppm is None else float(ppm),
        rs_ohm=None if rs is None else float(rs),
        ratio=None if ratio is None else float(ratio),
    )


def decode_sample(raw: str) -> EnvironmentSample | None:
    """Strictly decode one monitor message without coercing invalid values to zero."""
    value = json.loads(raw)
    if not isinstance(value, dict) or type(value.get("available")) is not bool:
        raise ValueError("invalid environment topic payload")
    if not value["available"]:
        if set(value) != {"available"}:
            raise ValueError("invalid unavailable environment payload")
        return None
    keys = set(value)
    if not _REQUIRED.issubset(keys) or not keys.issubset(_REQUIRED | _OPTIONAL):
        raise ValueError("invalid environment sample fields")
    for key in ("mq2RawAdc", "mq135RawAdc"):
        item = value[key]
        if item is not None and (type(item) is not int or not 0 <= item <= 65535):
            raise ValueError("invalid environment ADC")
    filtered = "mq2Adc" in value
    if filtered != ("mq135Adc" in value):
        raise ValueError("invalid filtered ADC field pair")
    for key in ("mq2Adc", "mq135Adc"):
        item = value.get(key)
        if item is not None and (type(item) is not int or not 0 <= item <= 1023):
            raise ValueError("invalid filtered ADC")
    if type(value["uptimeMs"]) is not int or value["uptimeMs"] < 0:
        raise ValueError("invalid environment uptime")
    battery = value.get("batteryMillivolts")
    if battery is not None and (type(battery) is not int or not 0 < battery <= 25000):
        raise ValueError("invalid environment battery voltage")
    for key, lower, upper in (("temperatureC", -50, 150), ("humidityPct", 0, 100)):
        item = value[key]
        if item is not None and (type(item) not in (int, float) or not math.isfinite(item)
                                 or not lower <= item <= upper):
            raise ValueError("invalid environment measurement")
    return EnvironmentSample(
        value["mq2RawAdc"], value["mq135RawAdc"],
        None if value["temperatureC"] is None else float(value["temperatureC"]),
        None if value["humidityPct"] is None else float(value["humidityPct"]),
        value["uptimeMs"],
        _decode_gas(value.get("mq2")),
        _decode_gas(value.get("mq135")),
        battery,
        filtered,
        value.get("mq2Adc"),
        value.get("mq135Adc"),
    )


class LatestEnvironmentBuffer:
    """Thread-safe depth-one/drop-oldest buffer used by workflow topic subscribers."""

    def __init__(self, monotonic=time.monotonic, fresh_seconds=ENVIRONMENT_FRESH_SECONDS):
        self._monotonic = monotonic
        self._fresh_seconds = fresh_seconds
        self._items = deque(maxlen=1)
        self._generation = 0
        self._condition = threading.Condition()

    def update(self, raw: str) -> None:
        try:
            sample = decode_sample(raw)
        except (TypeError, ValueError, json.JSONDecodeError):
            sample = None
        with self._condition:
            self._generation += 1
            self._items.append((sample, self._monotonic(), self._generation))
            self._condition.notify_all()

    def read(self, after_generation=0, timeout_seconds=2.5):
        deadline = self._monotonic() + timeout_seconds
        with self._condition:
            while (not self._items or self._items[-1][2] <= after_generation):
                remaining = deadline - self._monotonic()
                if remaining <= 0 or not self._condition.wait(remaining):
                    raise RuntimeError("Environment monitor sample timed out")
            sample, observed, generation = self._items[-1]
            if sample is None:
                raise RuntimeError("Environment monitor is unavailable")
            if self._monotonic() - observed > self._fresh_seconds:
                raise RuntimeError("Environment monitor sample is stale")
            return sample, generation


class RosEnvironmentAdapter:
    """Workflow adapter backed by the continuous monitor; it never opens serial."""

    def __init__(self, node, topic=ENVIRONMENT_TOPIC, timeout_seconds=2.5):
        from std_msgs.msg import String
        self._buffer = LatestEnvironmentBuffer()
        self._last_generation = 0
        self._timeout_seconds = timeout_seconds
        self._node = node
        self._subscription = node.create_subscription(String, topic, self._on_message, 1)

    def _on_message(self, message) -> None:
        self._buffer.update(message.data)

    def read_sample(self) -> EnvironmentSample:
        sample, generation = self._buffer.read(self._last_generation, self._timeout_seconds)
        self._last_generation = generation
        return sample

    def close(self) -> None:
        if self._subscription is not None:
            self._node.destroy_subscription(self._subscription)
            self._subscription = None
