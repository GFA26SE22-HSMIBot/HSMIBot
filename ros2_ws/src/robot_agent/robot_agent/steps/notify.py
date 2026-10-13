"""Workflow NOTIFY actions and strict parameter validation."""

from __future__ import annotations

from typing import Any, Dict, Optional

from robot_agent.adapters.notification import (
    DeliveryReceipt,
    NotificationAdapter,
)
from robot_agent.models import StepRequest, StepResult, WorkflowContext
from robot_agent.steps.base import BaseStep


class NotifyStep(BaseStep):
    """Validate and deliver alert/event notifications via an adapter."""

    ALERT_TYPES = {"UNKNOWN_PERSON", "MOTION", "FIRE", "TEMPERATURE"}
    EVENT_TYPES = {"PATROL", "UNKNOWN_PERSON", "MOTION", "FIRE", "TEMPERATURE"}
    SEVERITIES = {"INFO", "WARNING", "CRITICAL"}

    def __init__(self, adapter: NotificationAdapter) -> None:
        self._adapter = adapter

    @property
    def step_type(self) -> str:
        """Return the workflow step type."""
        return "NOTIFY"

    @staticmethod
    def _text(params: Dict[str, Any], name: str) -> str:
        value = params.get(name)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{name} must be a non-empty string")
        return value.strip()

    @staticmethod
    def _ids(params: Dict[str, Any], name: str) -> Optional[list]:
        if name not in params:
            return None
        value = params[name]
        if not isinstance(value, list) or any(
            not isinstance(item, str) or not item.strip() for item in value
        ):
            raise ValueError(f"{name} must be an array of non-empty string IDs")
        if len(value) != len(set(value)):
            raise ValueError(f"{name} must not contain duplicate IDs")
        return value.copy()

    @staticmethod
    def _allowed(value: str, name: str, choices: set) -> str:
        if value not in choices:
            raise ValueError(f"Unsupported {name} '{value}'")
        return value

    def _payload(self, action: str, params: Dict[str, Any]) -> Dict[str, Any]:
        if action == "PUSH_ALERT":
            allowed_keys = {
                "alert_type", "severity", "message", "media_ids", "recipient_ids"
            }
            if set(params) - allowed_keys:
                raise ValueError("Unsupported PUSH_ALERT parameters")
            result = {
                "alert_type": self._allowed(
                    self._text(params, "alert_type"), "alert_type", self.ALERT_TYPES
                ),
                "severity": self._allowed(
                    self._text(params, "severity"), "severity", self.SEVERITIES
                ),
                "message": self._text(params, "message"),
            }
            optional_names = ("media_ids", "recipient_ids")
        else:
            allowed_keys = {
                "event_type", "severity", "description", "location_id", "media_ids"
            }
            if set(params) - allowed_keys:
                raise ValueError("Unsupported LOG_EVENT parameters")
            result = {
                "event_type": self._allowed(
                    self._text(params, "event_type"), "event_type", self.EVENT_TYPES
                ),
                "severity": self._allowed(
                    self._text(params, "severity"), "severity", self.SEVERITIES
                ),
                "description": self._text(params, "description"),
            }
            if "location_id" in params:
                result["location_id"] = self._text(params, "location_id")
            optional_names = ("media_ids",)
        for name in optional_names:
            ids = self._ids(params, name)
            if ids is not None:
                result[name] = ids
        return result

    def execute(
        self, request: StepRequest, context: WorkflowContext
    ) -> StepResult:
        """Deliver an action only after validation and confirmed acknowledgement."""
        try:
            if not isinstance(request.action, str):
                raise ValueError("action must be a string")
            action = request.action.strip()
            if action not in {"PUSH_ALERT", "LOG_EVENT"}:
                raise ValueError(f"Unsupported NOTIFY action '{request.action}'")
            if not isinstance(request.params, dict):
                raise ValueError("params must be an object")
            payload = self._payload(action, request.params)
            if action == "PUSH_ALERT":
                receipt = self._adapter.push_alert(payload)
            else:
                receipt = self._adapter.log_event(payload)
            if not isinstance(receipt, DeliveryReceipt):
                raise RuntimeError("NOTIFY adapter returned an invalid receipt")
            if receipt.acknowledged is not True:
                raise RuntimeError(receipt.detail or "NOTIFY delivery was not acknowledged")
            return StepResult.success(request.step_id, {
                "action": action,
                "acknowledged": True,
                "reference_id": receipt.reference_id,
            })
        except Exception as exc:
            return StepResult.failure(request.step_id, str(exc))
