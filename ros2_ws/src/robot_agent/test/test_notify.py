"""Unit tests for NOTIFY step delivery and validation."""

import pytest

from robot_agent.adapters.notification import (
    DeliveryReceipt,
    NotificationAdapter,
    UnconfiguredNotificationAdapter,
)
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.notify import NotifyStep


class FakeBackend(NotificationAdapter):
    """Record adapter calls and optionally simulate a rejection."""

    def __init__(self, receipt=None, error=None):
        self.calls = []
        self.receipt = receipt or DeliveryReceipt(True, "backend-123")
        self.error = error

    def push_alert(self, payload):
        """Record an alert delivery."""
        self.calls.append(("PUSH_ALERT", payload))
        if self.error:
            raise self.error
        return self.receipt

    def log_event(self, payload):
        """Record an event delivery."""
        self.calls.append(("LOG_EVENT", payload))
        if self.error:
            raise self.error
        return self.receipt


def execute(action, params, adapter=None):
    """Execute one step with fake backend."""
    backend = adapter or FakeBackend()
    request = StepRequest("notify-001", "NOTIFY", action, params)
    result = NotifyStep(backend).execute(request, WorkflowContext("wf-notify"))
    return result, backend


ALERT = {"alert_type": "FIRE", "severity": "CRITICAL", "message": "Fire detected"}
EVENT = {"event_type": "PATROL", "severity": "INFO", "description": "Patrol done"}


@pytest.mark.parametrize("action,params", [("PUSH_ALERT", ALERT), ("LOG_EVENT", EVENT)])
def test_delivery_acknowledged(action, params):
    """Successful delivery requires a real receipt."""
    result, backend = execute(action, params)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["acknowledged"] is True
    assert result.output["reference_id"] == "backend-123"
    assert backend.calls == [(action, params)]


@pytest.mark.parametrize("action,params", [
    ("PUSH_ALERT", {**ALERT, "media_ids": ["media-1"], "recipient_ids": ["user-1"]}),
    ("LOG_EVENT", {**EVENT, "media_ids": [], "location_id": "zone-1"}),
])
def test_optional_fields(action, params):
    """Optional IDs reach the adapter unchanged."""
    result, backend = execute(action, params)
    assert result.status == StepStatus.SUCCEEDED
    assert backend.calls[0][1] == params


@pytest.mark.parametrize("action,params", [
    ("PUSH_ALERT", {**ALERT, "alert_type": "PATROL"}),
    ("PUSH_ALERT", {**ALERT, "severity": "LOW"}),
    ("PUSH_ALERT", {**ALERT, "message": "   "}),
    ("PUSH_ALERT", {"alert_type": "FIRE", "severity": "INFO"}),
    ("PUSH_ALERT", {**ALERT, "recipient_ids": "user-1"}),
    ("PUSH_ALERT", {**ALERT, "media_ids": [3]}),
    ("PUSH_ALERT", {**ALERT, "media_ids": ["a", "a"]}),
    ("PUSH_ALERT", {**ALERT, "bad_key": 1}),
    ("LOG_EVENT", {**EVENT, "event_type": "SIREN"}),
    ("LOG_EVENT", {**EVENT, "description": ""}),
    ("LOG_EVENT", {**EVENT, "location_id": 10}),
    ("LOG_EVENT", {**EVENT, "media_ids": [None]}),
    ("LOG_EVENT", {**EVENT, "recipient_ids": []}),
    ("UNKNOWN", ALERT),
])
def test_invalid_input_is_rejected_without_delivery(action, params):
    """Validation must fail before invoking any backend method."""
    result, backend = execute(action, params)
    assert result.status == StepStatus.FAILED
    assert result.error
    assert backend.calls == []


@pytest.mark.parametrize("action,params", [("PUSH_ALERT", ALERT), ("LOG_EVENT", EVENT)])
def test_unconfigured_backend_fails(action, params):
    """Unconfigured production adapter must never report success."""
    result, _ = execute(action, params, UnconfiguredNotificationAdapter())
    assert result.status == StepStatus.FAILED
    assert "not configured" in result.error


@pytest.mark.parametrize("receipt", [
    DeliveryReceipt(False, detail="Rejected"),
    None,
    {"acknowledged": True},
])
def test_missing_acknowledgement_fails(receipt):
    """A backend may not accidentally return a false success."""
    backend = FakeBackend()
    backend.receipt = receipt
    result, _ = execute("PUSH_ALERT", ALERT, backend)
    assert result.status == StepStatus.FAILED


def test_transport_exception_fails():
    """Adapter transport failures propagate as failed steps."""
    backend = FakeBackend(error=TimeoutError("backend timed out"))
    result, _ = execute("LOG_EVENT", EVENT, backend)
    assert result.status == StepStatus.FAILED
    assert "timed out" in result.error
