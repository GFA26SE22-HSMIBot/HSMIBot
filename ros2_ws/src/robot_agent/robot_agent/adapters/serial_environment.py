"""Arduino serial environment adapter."""

from __future__ import annotations

import json
import math
import time
from typing import Any, Callable, Optional

from robot_agent.adapters.environment import (
    EnvironmentAdapter,
    EnvironmentSample,
)


class SerialEnvironmentAdapter(EnvironmentAdapter):
    """Read JSON-lines telemetry from the Arduino Mega."""

    def __init__(
        self,
        port: str = "/dev/arduino",
        baudrate: int = 115200,
        timeout_seconds: float = 2.0,
        startup_delay_seconds: float = 2.0,
        serial_factory: Optional[Callable[..., Any]] = None,
    ) -> None:
        self._port = port
        self._baudrate = baudrate
        self._timeout_seconds = timeout_seconds
        self._startup_delay_seconds = startup_delay_seconds
        self._serial_factory = serial_factory
        self._serial = None

    def read_sample(self) -> EnvironmentSample:
        """Read and validate one telemetry snapshot."""
        connection = self._ensure_serial()

        last_error = None

        for _ in range(6):
            raw = connection.readline()

            if not raw:
                last_error = "timed out waiting for Arduino telemetry"
                continue

            try:
                line = raw.decode(
                    "utf-8",
                    errors="strict",
                ).strip()

                if not line:
                    continue

                payload = json.loads(line)

                return self.parse_payload(payload)

            except (
                UnicodeDecodeError,
                json.JSONDecodeError,
                TypeError,
                ValueError,
            ) as exc:
                last_error = str(exc)

        raise RuntimeError(
            "Unable to read valid Arduino telemetry: "
            f"{last_error or 'no data'}"
        )

    def close(self) -> None:
        """Close the serial port if it was opened."""
        if self._serial is None:
            return

        try:
            self._serial.close()
        finally:
            self._serial = None

    @staticmethod
    def parse_payload(
        payload: Any,
    ) -> EnvironmentSample:
        """Convert one decoded JSON object into a sample."""
        if not isinstance(payload, dict):
            raise ValueError(
                "Arduino telemetry must be a JSON object"
            )

        if ("mq2_adc" in payload) != ("mq135_adc" in payload):
            raise ValueError("Arduino filtered ADC fields must be provided together")
        return EnvironmentSample(
            mq2_raw=SerialEnvironmentAdapter._nullable_adc(
                payload,
                "mq2_raw",
            ),
            mq135_raw=SerialEnvironmentAdapter._nullable_adc(
                payload,
                "mq135_raw",
            ),
            temperature_c=(
                SerialEnvironmentAdapter._nullable_number(
                    payload,
                    "temperature_c",
                )
            ),
            humidity_pct=(
                SerialEnvironmentAdapter._nullable_number(
                    payload,
                    "humidity_pct",
                )
            ),
            uptime_ms=SerialEnvironmentAdapter._required_int(
                payload,
                "uptime_ms",
            ),
            battery_millivolts=SerialEnvironmentAdapter._nullable_battery(payload),
            filtered_mq="mq2_adc" in payload and "mq135_adc" in payload,
            mq2_adc=SerialEnvironmentAdapter._filtered_adc(payload, "mq2_adc"),
            mq135_adc=SerialEnvironmentAdapter._filtered_adc(payload, "mq135_adc"),
        )

    @staticmethod
    def _filtered_adc(payload, key):
        value = payload.get(key)
        if value is not None and (type(value) is not int or not 0 <= value <= 1023):
            raise ValueError(f"Arduino {key} must be a 0..1023 integer or null")
        return value

    @staticmethod
    def _nullable_battery(payload: dict) -> Optional[int]:
        value = payload.get("battery_millivolts")
        if value is None:
            return None
        if type(value) is not int or not 0 < value <= 25000:
            raise ValueError("Arduino battery_millivolts must be a 1..25000 integer or null")
        return value

    def _ensure_serial(self):
        if self._serial is not None:
            return self._serial

        if self._serial_factory is None:
            try:
                import serial
            except ImportError as exc:
                raise RuntimeError(
                    "pyserial is not installed"
                ) from exc

            factory = serial.Serial
        else:
            factory = self._serial_factory

        try:
            self._serial = factory(
                port=self._port,
                baudrate=self._baudrate,
                timeout=self._timeout_seconds,
            )
        except Exception as exc:
            raise RuntimeError(
                "Unable to open Arduino serial port "
                f"'{self._port}': {exc}"
            ) from exc

        if self._startup_delay_seconds > 0:
            time.sleep(
                self._startup_delay_seconds
            )

        if hasattr(
            self._serial,
            "reset_input_buffer",
        ):
            self._serial.reset_input_buffer()

        return self._serial

    @staticmethod
    def _required_int(
        payload: dict,
        key: str,
    ) -> int:
        value = payload.get(key)

        if (
            isinstance(value, bool)
            or not isinstance(value, int)
        ):
            raise ValueError(
                f"Arduino field '{key}' must be an integer"
            )

        if value < 0:
            raise ValueError(
                f"Arduino field '{key}' is outside its supported range"
            )

        return value

    @staticmethod
    def _nullable_adc(payload: dict, key: str) -> Optional[int]:
        if key not in payload:
            raise ValueError(f"Arduino field '{key}' is required")
        value = payload.get(key)
        if value is None:
            return None
        if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 65535:
            raise ValueError(f"Arduino field '{key}' must be a 0..65535 integer or null")
        return value

    @staticmethod
    def _nullable_number(
        payload: dict,
        key: str,
    ) -> Optional[float]:
        value = payload.get(key)

        if value is None:
            return None

        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
        ):
            raise ValueError(
                f"Arduino field '{key}' must be a number or null"
            )

        value = float(value)

        if not math.isfinite(value):
            raise ValueError(
                f"Arduino field '{key}' must be finite"
            )

        bounds = {
            "temperature_c": (-50.0, 150.0),
            "humidity_pct": (0.0, 100.0),
        }
        lower, upper = bounds[key]
        if not lower <= value <= upper:
            raise ValueError(
                f"Arduino field '{key}' is outside its supported range"
            )

        return value
