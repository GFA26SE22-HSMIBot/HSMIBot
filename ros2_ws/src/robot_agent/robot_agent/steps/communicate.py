"""Implement the COMMUNICATE workflow step with real text input."""

from __future__ import annotations

from robot_agent.adapters.text_command import TextCommandCanceled
from robot_agent.models import StepResult
from robot_agent.steps.base import BaseStep


class CommunicateStep(BaseStep):
    """Wait for a command from a supported physical or external input."""

    def __init__(self, text_adapter):
        """Inject the ROS text adapter for unit testing."""
        self._text_adapter = text_adapter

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
            if params.get("input_type") != "TEXT":
                raise RuntimeError("Only TEXT input is configured; VOICE is unavailable")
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
            received = self._text_adapter.receive(
                timeout_seconds=timeout_seconds, source_type=source_type
            )
            return StepResult.success(request.step_id, {
                "action": "RECEIVE_COMMAND", **received
            })
        except TextCommandCanceled as exc:
            return StepResult.canceled(request.step_id, error=str(exc))
        except Exception as exc:
            return StepResult.failure(request.step_id, str(exc))
