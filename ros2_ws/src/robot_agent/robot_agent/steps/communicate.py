"""Implement the COMMUNICATE workflow step with real text input."""

from __future__ import annotations

from robot_agent.adapters.text_command import TextCommandCanceled
from robot_agent.adapters.voice_command import VoiceCommandCanceled
from robot_agent.models import StepResult
from robot_agent.steps.base import BaseStep


class CommunicateStep(BaseStep):
    """Wait for a command from a supported physical or external input."""

    def __init__(self, text_adapter, voice_adapter=None):
        """Inject the TEXT and optional WonderEcho VOICE adapters."""
        self._text_adapter = text_adapter
        self._voice_adapter = voice_adapter

    @property
    def step_type(self):
        """Return the workflow step type handled here."""
        return "COMMUNICATE"

    def execute(self, request, context):
        """Validate RECEIVE_COMMAND and wait for fresh TEXT input."""
        try:
            if request.action != "RECEIVE_COMMAND":
                raise ValueError("Unsupported COMMUNICATE action")
            params = request.params
            if not isinstance(params, dict):
                raise ValueError("params must be an object")
            input_type = params.get("input_type")
            if input_type not in ("TEXT", "VOICE"):
                raise ValueError("input_type must be TEXT or VOICE")
            if input_type == "VOICE" and self._voice_adapter is None:
                raise RuntimeError("VOICE backend is not configured")
            source_type = params.get("source_type")
            if source_type is not None and source_type not in (
                    "MEMBER", "STRANGER"):
                raise ValueError("source_type must be MEMBER or STRANGER")
            timeout_seconds = params.get("timeout_seconds", 30)
            if isinstance(timeout_seconds, bool) or not isinstance(
                    timeout_seconds, (int, float)) or not 0 < timeout_seconds <= 300:
                raise ValueError("timeout_seconds must be > 0 and <= 300")
            unknown = set(params) - {
                "input_type", "source_type", "timeout_seconds"
            }
            if unknown:
                raise ValueError("Unsupported COMMUNICATE params: " + ", ".join(sorted(unknown)))
            if input_type == "VOICE":
                adapter = self._voice_adapter
            else:
                adapter = self._text_adapter
            received = adapter.receive(
                timeout_seconds=timeout_seconds, source_type=source_type
            )
            return StepResult.success(request.step_id, {
                "action": "RECEIVE_COMMAND", **received
            })
        except (TextCommandCanceled, VoiceCommandCanceled) as exc:
            return StepResult.canceled(request.step_id, error=str(exc))
        except Exception as exc:
            return StepResult.failure(request.step_id, str(exc))
