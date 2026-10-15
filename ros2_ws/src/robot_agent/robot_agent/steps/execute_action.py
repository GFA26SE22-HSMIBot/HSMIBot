"""Validate and execute robot media and sound actions."""

from __future__ import annotations

import math

from robot_agent.models import StepResult
from robot_agent.steps.base import BaseStep


class ExecuteActionStep(BaseStep):
    """Execute verified hardware actions; reject unsupported modes safely."""

    def __init__(self, camera, audio_adapter=None):
        """Accept an injectable camera adapter for isolation in tests."""
        self._camera = camera
        self._audio = audio_adapter

    @property
    def step_type(self):
        """Return the workflow step type."""
        return "EXECUTE_ACTION"

    def execute(self, request, context):
        """Validate action parameters before touching external devices."""
        try:
            action = request.action
            params = request.params
            if not isinstance(params, dict):
                raise ValueError("params must be an object")
            if action == "CAPTURE_MEDIA":
                return self._capture(request.step_id, params, context.workflow_id)
            if action == "PLAY_AUDIO":
                self._validate_audio(params)
                return self._play_audio(request.step_id, params)
            raise ValueError(f"Unsupported EXECUTE_ACTION action: {action}")
        except Exception as exc:
            return StepResult.failure(request.step_id, str(exc))

    @staticmethod
    def _positive_number(value, name):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a positive number")
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be a positive number")

    def _capture(self, step_id, params, workflow_id):
        mode = params.get("mode")
        if mode not in ("SNAPSHOT", "VIDEO", "STREAM"):
            raise ValueError("mode must be SNAPSHOT, VIDEO, or STREAM")
        if "storage_required" in params and not isinstance(
            params["storage_required"], bool
        ):
            raise ValueError("storage_required must be boolean")
        if "resolution" in params:
            raise ValueError("Custom camera resolution is not supported yet")
        if mode == "VIDEO":
            duration = params.get("duration_seconds")
            self._positive_number(duration, "duration_seconds")
            if duration > 60:
                raise ValueError("duration_seconds must not exceed 60")
            if params.get("storage_required") is False:
                raise RuntimeError("VIDEO without storage is not supported")
            result = self._camera.record_video(
                workflow_id=workflow_id,
                step_id=step_id,
                duration_seconds=duration,
            )
            return StepResult.success(
                step_id, {"action": "CAPTURE_MEDIA", "mode": mode, **result}
            )
        if "duration_seconds" in params:
            raise ValueError("duration_seconds is only permitted for VIDEO")
        if mode == "STREAM":
            if params.get("storage_required") is True:
                raise ValueError("STREAM does not write files; storage_required must be false")
            result = self._camera.start_stream()
            return StepResult.success(
                step_id, {"action": "CAPTURE_MEDIA", "mode": mode, **result}
            )
        if params.get("storage_required") is False:
            raise RuntimeError("SNAPSHOT without storage is not supported")
        result = self._camera.snapshot(
            workflow_id=workflow_id,
            step_id=step_id,
        )
        return StepResult.success(step_id, {"action": "CAPTURE_MEDIA", "mode": mode, **result})

    def _play_audio(self, step_id, params):
        """Request supported preset playback without claiming completion."""
        if "volume" in params:
            raise ValueError("volume control is unavailable for WonderEcho presets")
        if "duration_seconds" in params:
            raise ValueError("duration_seconds is unavailable for WonderEcho presets")
        if self._audio is None:
            raise RuntimeError("PLAY_AUDIO backend is not configured")

        playback = self._audio.play(
            mode=params["mode"], content=params.get("content")
        )
        return StepResult.success(
            step_id,
            {"action": "PLAY_AUDIO", "mode": params["mode"], **playback},
        )

    @staticmethod
    def _validate_audio(params):
        mode = params.get("mode")
        if mode not in ("SIREN", "TTS"):
            raise ValueError("mode must be SIREN or TTS")
        if mode == "TTS":
            if not isinstance(params.get("content"), str) or not params["content"].strip():
                raise ValueError("content is required for TTS")
        elif "content" in params:
            raise ValueError("content is only permitted for TTS")
        if "volume" in params:
            volume = params["volume"]
            if type(volume) is not int or not 0 <= volume <= 100:
                raise ValueError("volume must be an integer from 0 to 100")
        if "duration_seconds" in params:
            duration = params["duration_seconds"]
            if type(duration) is not int or duration <= 0:
                raise ValueError("duration_seconds must be a positive integer")
