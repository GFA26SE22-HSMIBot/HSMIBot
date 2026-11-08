"""SENSE_AND_DETECT workflow step implementation."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Dict, List

from robot_agent.adapters.environment import (
    EnvironmentAdapter,
    EnvironmentSample,
)
from robot_agent.evidence_capture import evidence_parameters
from robot_agent.face_best_shot import select_best_shot
from robot_agent.models import (
    StepRequest,
    StepResult,
    WorkflowContext,
)
from robot_agent.steps.base import BaseStep


class EnvironmentSamplingCanceled(RuntimeError):
    """A valid Gateway cancel arrived while READ_ENVIRONMENT was still sampling."""


class SenseAndDetectStep(BaseStep):
    """Execute sensing and detection workflow actions."""

    READ_ENVIRONMENT = "READ_ENVIRONMENT"
    ANALYZE_VISION = "ANALYZE_VISION"

    SUPPORTED_ENVIRONMENT_SENSORS = {
        "SMOKE",
        "TEMPERATURE",
        "HUMIDITY",
        "AIR_QUALITY",
    }

    DEFAULT_SAMPLE_INTERVAL_MS = 500
    # Headroom over duration_seconds for read latency and scheduling; the Backend's own expiry
    # budget for READ_ENVIRONMENT is duration + 20 s, so this stays inside it.
    ENVIRONMENT_DEADLINE_MARGIN_SECONDS = 10.0
    # Longest uninterruptible wait between two samples, so a cancel is acted on promptly even when
    # sample_interval_ms is large.
    SLEEP_SLICE_SECONDS = 0.25

    def __init__(
        self,
        environment: EnvironmentAdapter,
        sleep_fn=time.sleep,
        vision=None,
        face=None,
        recognition=None,
        motion=None,
        evidence=None,
        clock=time.monotonic,
    ) -> None:
        self._environment = environment
        self._evidence = evidence
        self._vision = vision
        self._face = face
        self._recognition = recognition
        self._motion = motion
        self._sleep = sleep_fn
        self._clock = clock
        # One READ_ENVIRONMENT sampling run at a time, matching EvidenceCapture's cancel contract.
        self._guard = threading.Lock()
        self._sampling = None

    def cancel(self, step_id):
        """Stop the in-flight READ_ENVIRONMENT of this step. True only when that step was sampling.

        This never touches the continuous environment monitor: that is a separate single-owner node
        publishing /environment/telemetry, and a Workflow cancel must not interrupt it.
        """
        with self._guard:
            if self._sampling is None or self._sampling[0] != step_id:
                return False
            self._sampling[1].set()
            return True

    @property
    def step_type(self) -> str:
        """Return the workflow step type."""
        return "SENSE_AND_DETECT"

    def execute(
        self,
        request: StepRequest,
        context: WorkflowContext,
    ) -> StepResult:
        """Execute a SENSE_AND_DETECT action."""
        action = request.action.strip().upper()

        if action == self.READ_ENVIRONMENT:
            return self._read_environment(
                request
            )

        if action == self.ANALYZE_VISION:
            return self._analyze_vision(request)

        return StepResult.failure(
            step_id=request.step_id,
            error=(
                "Unsupported SENSE_AND_DETECT action "
                f"'{request.action}'"
            ),
        )

    def _analyze_vision(self, request: StepRequest) -> StepResult:
        """Read a recent person detection result from the Vision Worker."""
        try:
            params = request.params
            if not isinstance(params, dict):
                raise ValueError("params must be an object")
            mode = params.get("mode")
            if mode not in ("PERSON_DETECTION", "FACE_DETECTION", "FACE_RECOGNITION", "MOTION"):
                raise ValueError("Unsupported ANALYZE_VISION mode")
            unknown = set(params) - {
                "mode", "timeout_seconds", "min_confidence",
                "max_age_seconds", "on_detect",
            }
            if unknown:
                raise ValueError(
                    "Unsupported ANALYZE_VISION params: "
                    + ", ".join(sorted(unknown))
                )
            timeout = params.get("timeout_seconds", 5)
            age = params.get("max_age_seconds", 1)
            confidence = params.get("min_confidence", 0.35)
            if not (type(confidence) in (int, float)
                    and math.isfinite(confidence)
                    and 0 <= confidence <= 1):
                raise ValueError("min_confidence must be between 0 and 1")
            on_detect = params.get("on_detect")
            if "on_detect" in params:
                if mode != "PERSON_DETECTION":
                    raise ValueError("on_detect is only supported for PERSON_DETECTION")
                evidence_parameters(on_detect)
                if self._evidence is None:
                    raise RuntimeError("EVIDENCE_CAPTURE_NOT_CONFIGURED")
            if mode == 'FACE_RECOGNITION':
                if 'min_confidence' in params:
                    raise ValueError('FACE_RECOGNITION uses the worker quality gate')
                if self._recognition is None:
                    raise RuntimeError('Face Recognition adapter is not configured')
                # Multi-frame best shot inside timeout_seconds; identity only from quality frames.
                recognition = select_best_shot(
                    self._recognition.collect(
                        timeout_seconds=timeout,
                        max_age_seconds=(age if 'max_age_seconds' in params else 3),
                    ),
                    window_seconds=min(self._recognition.window_seconds, timeout),
                )
                output = {'action': self.ANALYZE_VISION, 'mode': mode,
                          **recognition}
                output['unknown_person_detected'] = (
                    recognition['recognition_status'] == 'UNKNOWN'
                    and recognition['experimental_decisions'])
                return StepResult.success(request.step_id, output)
            if mode == 'MOTION':
                if 'min_confidence' in params:
                    raise ValueError('MOTION does not provide confidence probabilities')
                if self._motion is None:
                    raise RuntimeError('Motion adapter is not configured')
                observation = self._motion.receive(
                    timeout_seconds=timeout,
                    max_age_seconds=age if 'max_age_seconds' in params else 2,
                )
                output = {'action': self.ANALYZE_VISION, 'mode': mode,
                          **observation}
                output.pop('status', None)
                # A warm-up frame is explicitly inconclusive, not "no motion".
                output['motion_detected'] = (
                    observation['motion_detected'] if observation['analysis_ready']
                    else None)
                return StepResult.success(request.step_id, output)
            vision_adapter = (
                self._vision if mode == "PERSON_DETECTION" else self._face
            )
            if vision_adapter is None:
                raise RuntimeError("Vision adapter is not configured")
            if on_detect is None:
                result = vision_adapter.receive(
                    timeout_seconds=timeout, max_age_seconds=age,
                )
            else:
                # Watch for a person for up to timeout_seconds, then capture in this same step.
                self._evidence.prepare()
                result = vision_adapter.wait_until(
                    lambda r: any(d["confidence"] >= confidence
                                  for d in r["detections"]),
                    timeout_seconds=timeout, max_age_seconds=age,
                )
            detections = [
                d for d in result["detections"]
                if d["confidence"] >= confidence
            ]
            extra = {}
            if on_detect is not None:
                # No person: no capture, no upload. A failed capture fails the step.
                extra["evidence"] = (self._evidence.best_shot(
                    request.step_id, on_detect, confidence) if detections else None)
            return StepResult.success(request.step_id, {
                "action": self.ANALYZE_VISION,
                "mode": mode,
                ("person_count" if mode == "PERSON_DETECTION"
                 else "face_count"): len(detections),
                "detections": detections,
                "image_width": result["image_width"],
                "image_height": result["image_height"],
                "model": result["model"],
                "source_topic": result["source_topic"],
                "published_at_unix_ms": result["published_at_unix_ms"],
                "inference_ms": result["inference_ms"],
                "pipeline_ms": result["pipeline_ms"],
                **extra,
            })
        except (ValueError, TypeError, RuntimeError, TimeoutError) as exc:
            return StepResult.failure(request.step_id, str(exc))

    def _read_environment(
        self,
        request: StepRequest,
    ) -> StepResult:
        try:
            sensors = self._sensors(
                request.params
            )

            duration_seconds = (
                self._optional_positive_int(
                    request.params,
                    "duration_seconds",
                )
            )

            sample_interval_ms = (
                self._sample_interval_ms(
                    request.params
                )
            )

            sample_count = self._sample_count(
                duration_seconds,
                sample_interval_ms,
            )

            stop = threading.Event()
            with self._guard:
                if self._sampling is not None:
                    return StepResult.failure(
                        step_id=request.step_id,
                        error="READ_ENVIRONMENT_BUSY",
                    )
                self._sampling = (request.step_id, stop)
            try:
                samples = self._collect_samples(
                    sample_count=sample_count,
                    sample_interval_ms=(
                        sample_interval_ms
                    ),
                    stop=stop,
                    deadline=self._clock() + (
                        (duration_seconds or 0)
                        + self.ENVIRONMENT_DEADLINE_MARGIN_SECONDS
                    ),
                )
            finally:
                with self._guard:
                    if (self._sampling is not None
                            and self._sampling[0] == request.step_id):
                        self._sampling = None

            output = self._build_environment_output(
                sensors=sensors,
                samples=samples,
                duration_seconds=(
                    duration_seconds
                ),
                sample_interval_ms=(
                    sample_interval_ms
                ),
            )

        except EnvironmentSamplingCanceled:
            # A canceled request never reports SUCCEEDED, and the partial samples are discarded.
            return StepResult.canceled(
                step_id=request.step_id,
                error="READ_ENVIRONMENT_CANCELED",
            )

        except (
            RuntimeError,
            TypeError,
            ValueError,
        ) as exc:
            return StepResult.failure(
                step_id=request.step_id,
                error=str(exc),
            )

        return StepResult.success(
            step_id=request.step_id,
            output=output,
        )

    def _collect_samples(
        self,
        sample_count: int,
        sample_interval_ms: int,
        stop: threading.Event | None = None,
        deadline: float | None = None,
    ) -> List[EnvironmentSample]:
        samples = []

        for index in range(sample_count):
            self._check_sampling(stop, deadline)
            samples.append(
                self._environment.read_sample()
            )

            if index + 1 < sample_count:
                self._wait(
                    sample_interval_ms / 1000.0,
                    stop,
                    deadline,
                )

        return samples

    def _check_sampling(self, stop, deadline) -> None:
        if stop is not None and stop.is_set():
            raise EnvironmentSamplingCanceled()
        if deadline is not None and self._clock() > deadline:
            raise RuntimeError(
                "READ_ENVIRONMENT_DEADLINE_EXCEEDED"
            )

    def _wait(self, seconds: float, stop, deadline) -> None:
        """Sleep in bounded slices so a cancel or the deadline is noticed during a long interval."""
        if stop is None and deadline is None:
            self._sleep(seconds)
            return
        remaining = seconds
        while remaining > 0:
            self._check_sampling(stop, deadline)
            slice_seconds = min(
                remaining,
                self.SLEEP_SLICE_SECONDS,
            )
            self._sleep(slice_seconds)
            remaining -= slice_seconds
        self._check_sampling(stop, deadline)

    def _build_environment_output(
        self,
        sensors: List[str],
        samples: List[EnvironmentSample],
        duration_seconds: int | None,
        sample_interval_ms: int,
    ) -> Dict[str, Any]:
        output = {
            "action": self.READ_ENVIRONMENT,
            "sensors": sensors,
            "sample_count": len(samples),
        }

        if duration_seconds is not None:
            output["duration_seconds"] = (
                duration_seconds
            )

        output["sample_interval_ms"] = (
            sample_interval_ms
        )

        if "SMOKE" in sensors:
            smoke_values = [
                sample.mq2_raw
                for sample in samples
                if sample.mq2_raw is not None
            ]

            if not smoke_values:
                raise RuntimeError(
                    "MQ2 smoke data is unavailable"
                )

            output["smoke"] = max(
                smoke_values
            )

        if "TEMPERATURE" in sensors:
            temperature_values = [
                sample.temperature_c
                for sample in samples
                if sample.temperature_c is not None
            ]

            if not temperature_values:
                raise RuntimeError(
                    "DHT22 temperature data is unavailable"
                )

            output["temperature"] = max(
                temperature_values
            )

        air_quality_values = [
            sample.mq135_raw
            for sample in samples
            if sample.mq135_raw is not None
        ]
        if not air_quality_values:
            raise RuntimeError(
                "MQ135 air-quality data is unavailable"
            )
        output["air_quality_raw"] = max(
            air_quality_values
        )

        humidity_values = [
            sample.humidity_pct
            for sample in samples
            if sample.humidity_pct is not None
        ]

        if "HUMIDITY" in sensors and not humidity_values:
            raise RuntimeError(
                "DHT22 humidity data is unavailable"
            )

        if humidity_values:
            output["humidity"] = max(
                humidity_values
            )

        output["arduino_uptime_ms"] = (
            samples[-1].uptime_ms
        )

        return output

    @classmethod
    def _sensors(
        cls,
        params: Dict[str, Any],
    ) -> List[str]:
        raw = params.get("sensors")

        if not isinstance(raw, list):
            raise ValueError(
                "SENSE_AND_DETECT parameter 'sensors' "
                "must be an array"
            )

        if not raw:
            raise ValueError(
                "SENSE_AND_DETECT parameter 'sensors' "
                "must contain at least one sensor"
            )

        sensors = []

        for value in raw:
            if not isinstance(value, str):
                raise ValueError(
                    "Each sensor must be a string"
                )

            sensor = value.strip().upper()

            if (
                sensor
                not in cls.SUPPORTED_ENVIRONMENT_SENSORS
            ):
                raise ValueError(
                    "Unsupported environment sensor "
                    f"'{value}'"
                )

            if sensor in sensors:
                raise ValueError(
                    "Duplicate environment sensor "
                    f"'{sensor}'"
                )

            sensors.append(sensor)

        return sensors

    @classmethod
    def _sample_interval_ms(
        cls,
        params: Dict[str, Any],
    ) -> int:
        value = params.get(
            "sample_interval_ms",
            cls.DEFAULT_SAMPLE_INTERVAL_MS,
        )

        if (
            isinstance(value, bool)
            or not isinstance(value, int)
            or value <= 0
        ):
            raise ValueError(
                "SENSE_AND_DETECT parameter "
                "'sample_interval_ms' must be "
                "a positive integer"
            )

        return value

    @staticmethod
    def _optional_positive_int(
        params: Dict[str, Any],
        key: str,
    ) -> int | None:
        if key not in params:
            return None

        value = params[key]

        if (
            isinstance(value, bool)
            or not isinstance(value, int)
            or value <= 0
        ):
            raise ValueError(
                f"SENSE_AND_DETECT parameter '{key}' "
                "must be a positive integer"
            )

        return value

    @staticmethod
    def _sample_count(
        duration_seconds: int | None,
        sample_interval_ms: int,
    ) -> int:
        if duration_seconds is None:
            return 1

        return max(
            1,
            math.floor(
                duration_seconds
                * 1000
                / sample_interval_ms
            ) + 1,
        )
