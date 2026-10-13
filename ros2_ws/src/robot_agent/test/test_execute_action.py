"""Unit tests for execute-action validation and dispatch."""

from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.execute_action import ExecuteActionStep


class FakeCamera:
    """Count snapshot calls and return deterministic metadata."""

    def __init__(self):
        """Initialize the test spy."""
        self.calls = []

    def snapshot(self, workflow_id, step_id):
        """Simulate a successful snapshot."""
        self.calls.append((workflow_id, step_id))
        return {"file_path": "/tmp/test.jpg", "width": 640, "height": 400}


def perform(action, params):
    """Run one isolated workflow action."""
    camera = FakeCamera()
    request = StepRequest("s1", "EXECUTE_ACTION", action, params)
    result = ExecuteActionStep(camera).execute(request, WorkflowContext("wf1"))
    return result, camera


def test_snapshot_success():
    """Accept a valid capture and include adapter metadata."""
    result, camera = perform("CAPTURE_MEDIA", {"mode": "SNAPSHOT"})
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["width"] == 640
    assert camera.calls == [("wf1", "s1")]


def test_bad_modes_and_params():
    """Fail invalid requests before invoking hardware."""
    invalid = (
        {"mode": "BAD"},
        {"mode": "SNAPSHOT", "duration_seconds": 1},
        {"mode": "SNAPSHOT", "storage_required": "yes"},
        {"mode": "SNAPSHOT", "resolution": "100x100"},
        {"mode": "VIDEO", "duration_seconds": 0},
        {"mode": "VIDEO", "duration_seconds": True},
    )
    for params in invalid:
        result, camera = perform("CAPTURE_MEDIA", params)
        assert result.status == StepStatus.FAILED
        assert not camera.calls


def test_unconfigured_modes_fail():
    """Do not pretend unsupported media and audio actions succeeded."""
    for action, params in (
        ("CAPTURE_MEDIA", {"mode": "VIDEO", "duration_seconds": 1}),
        ("CAPTURE_MEDIA", {"mode": "STREAM"}),
        ("PLAY_AUDIO", {"mode": "SIREN"}),
        ("PLAY_AUDIO", {"mode": "TTS", "content": "hello"}),
    ):
        result, camera = perform(action, params)
        assert result.status == StepStatus.FAILED
        assert not camera.calls


def test_invalid_audio():
    """Reject invalid TTS and volume requests."""
    for params in (
        {"mode": "TTS"},
        {"mode": "SIREN", "content": "hi"},
        {"mode": "SIREN", "volume": True},
        {"mode": "SIREN", "volume": 101},
    ):
        result, _ = perform("PLAY_AUDIO", params)
        assert result.status == StepStatus.FAILED
