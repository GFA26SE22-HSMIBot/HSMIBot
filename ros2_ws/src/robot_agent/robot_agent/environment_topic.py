"""Shared ROS topic contract for continuous Arduino environment samples."""

from __future__ import annotations

from collections import deque
import json
import math
import threading
import time

from robot_agent.adapters.environment import EnvironmentSample


ENVIRONMENT_TOPIC = "/environment/telemetry"
ENVIRONMENT_FRESH_SECONDS = 5.0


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
    return json.dumps(value, separators=(",", ":"), allow_nan=False)


def decode_sample(raw: str) -> EnvironmentSample | None:
    """Strictly decode one monitor message without coercing invalid values to zero."""
    value = json.loads(raw)
    if not isinstance(value, dict) or type(value.get("available")) is not bool:
        raise ValueError("invalid environment topic payload")
    if not value["available"]:
        if set(value) != {"available"}:
            raise ValueError("invalid unavailable environment payload")
        return None
    expected = {"available", "mq2RawAdc", "mq135RawAdc", "temperatureC", "humidityPct", "uptimeMs"}
    if set(value) != expected:
        raise ValueError("invalid environment sample fields")
    for key in ("mq2RawAdc", "mq135RawAdc"):
        item = value[key]
        if item is not None and (type(item) is not int or not 0 <= item <= 65535):
            raise ValueError("invalid environment ADC")
    if type(value["uptimeMs"]) is not int or value["uptimeMs"] < 0:
        raise ValueError("invalid environment uptime")
    for key, lower, upper in (("temperatureC", -50, 150), ("humidityPct", 0, 100)):
        item = value[key]
        if item is not None and (type(item) not in (int, float) or not math.isfinite(item)
                                 or not lower <= item <= upper):
            raise ValueError("invalid environment measurement")
    return EnvironmentSample(value["mq2RawAdc"], value["mq135RawAdc"],
                             (None if value["temperatureC"] is None
                              else float(value["temperatureC"])),
                             None if value["humidityPct"] is None else float(value["humidityPct"]),
                             value["uptimeMs"])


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
