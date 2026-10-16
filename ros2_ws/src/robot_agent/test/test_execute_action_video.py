"""Tests for VIDEO dispatch, validation and genuine backend failures."""

from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.execute_action import ExecuteActionStep


class FakeCamera:
    """Record requested video parameters without invoking ROS hardware."""

    def __init__(self, fails=False):
        """Set mock behavior."""
        self.calls = []
        self.fails = fails

    def record_video(self, **kwargs):
        """Return mock metadata or a simulated hardware error."""
        self.calls.append(kwargs)
        if self.fails:
            raise TimeoutError("Camera RGB frame timeout during VIDEO")
        return {"file_path": "/tmp/test.mp4", "media_id": "test",
                "duration_seconds": kwargs["duration_seconds"]}


def make_request(duration, **other):
    """Construct a video step request."""
    return StepRequest(
        "vid-001", "EXECUTE_ACTION", "CAPTURE_MEDIA",
        {"mode": "VIDEO", "duration_seconds": duration, **other},
    )


def test_video_success():
    """Successful video dispatch passes duration and workflow identifiers."""
    camera = FakeCamera()
    result = ExecuteActionStep(camera).execute(
        make_request(3), WorkflowContext("wf-test")
    )
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["mode"] == "VIDEO"
    assert camera.calls == [
        {"workflow_id": "wf-test", "step_id": "vid-001", "duration_seconds": 3}
    ]


def test_video_rejects_invalid_duration():
    """Reject unsupported video durations without touching hardware."""
    camera = FakeCamera()
    for duration in (None, 0, -1, True, float("inf"), 61):
        result = ExecuteActionStep(camera).execute(
            make_request(duration), WorkflowContext("wf-test")
        )
        assert result.status == StepStatus.FAILED
    assert camera.calls == []


def test_video_rejects_no_storage():
    """Do not silently ignore storage_required=false."""
    camera = FakeCamera()
    result = ExecuteActionStep(camera).execute(
        make_request(3, storage_required=False), WorkflowContext("wf-test")
    )
    assert result.status == StepStatus.FAILED
    assert camera.calls == []


def test_video_reports_camera_failure():
    """Propagate a hardware timeout as a failed workflow step."""
    result = ExecuteActionStep(FakeCamera(fails=True)).execute(
        make_request(3), WorkflowContext("wf-test")
    )
    assert result.status == StepStatus.FAILED
    assert "timeout" in result.error
