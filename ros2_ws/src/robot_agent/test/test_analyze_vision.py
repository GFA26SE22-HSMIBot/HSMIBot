"""Unit tests for person-vision workflow and ROS result validation."""

import json
import threading
import time

import pytest
from std_msgs.msg import String

from robot_agent.adapters.vision_result import VisionResultAdapter
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.sense_and_detect import SenseAndDetectStep


class FakeNode:
    """Capture the ROS callback for deterministic tests."""

    def create_subscription(self, msg_type, topic, callback, depth):
        """Return a placeholder subscription."""
        self.callback = callback
        return object()


def make_result(persons=1, status="SUCCEEDED", offset=0):
    """Build a valid Vision Worker message."""
    payload = {
        "status": status, "model": "yolo26n_ncnn",
        "image_width": 640, "image_height": 400,
        "inference_ms": 18.5, "pipeline_ms": 29.9,
        "person_count": persons,
        "detections": ([{
            "class_id": 0, "class": "person",
            "confidence": 0.53, "bbox": [200, 50, 100, 200],
        }] if persons else []),
        "published_at_unix_ms": int((time.time() + offset) * 1000),
    }
    if status == "FAILED":
        payload["error"] = "inference crashed"
    message = String()
    message.data = json.dumps(payload)
    return message


def run_step(adapter, params):
    """Execute one isolated ANALYZE_VISION workflow request."""
    request = StepRequest("vision-1", "SENSE_AND_DETECT", "ANALYZE_VISION", params)
    return SenseAndDetectStep(None, vision=adapter).execute(
        request, WorkflowContext("wf-vision")
    )


def test_person_detected():
    """Report exactly one actual detection."""
    node = FakeNode()
    adapter = VisionResultAdapter(node)
    node.callback(make_result())
    result = run_step(adapter, {"mode": "PERSON_DETECTION"})
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["person_count"] == 1
    assert result.output["detections"][0]["confidence"] == 0.53


def test_empty_scene_succeeds():
    """An empty scene is not an inference failure."""
    node = FakeNode()
    adapter = VisionResultAdapter(node)
    node.callback(make_result(0))
    result = run_step(adapter, {"mode": "PERSON_DETECTION"})
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["person_count"] == 0


def test_confidence_filter():
    """Apply the workflow confidence threshold without changing input."""
    node = FakeNode()
    adapter = VisionResultAdapter(node)
    node.callback(make_result())
    result = run_step(adapter, {
        "mode": "PERSON_DETECTION", "min_confidence": 0.6,
    })
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["person_count"] == 0


def test_no_worker_times_out():
    """Reject missing results instead of returning fake success."""
    adapter = VisionResultAdapter(FakeNode())
    result = run_step(adapter, {
        "mode": "PERSON_DETECTION", "timeout_seconds": 0.03,
    })
    assert result.status == StepStatus.FAILED
    assert "timeout" in result.error


def test_stale_publisher_timestamp_rejected():
    """Reject old events even if delivered on a currently live topic."""
    node = FakeNode()
    adapter = VisionResultAdapter(node)
    node.callback(make_result(offset=-10))
    result = run_step(adapter, {
        "mode": "PERSON_DETECTION", "timeout_seconds": 0.03,
    })
    assert result.status == StepStatus.FAILED


def test_failure_propagated():
    """Preserve a genuine Vision Worker failure."""
    node = FakeNode()
    adapter = VisionResultAdapter(node)
    node.callback(make_result(status="FAILED"))
    result = run_step(adapter, {"mode": "PERSON_DETECTION"})
    assert result.status == StepStatus.FAILED
    assert "inference crashed" in result.error


@pytest.mark.parametrize("params", [
    {"mode": "FACE"}, {"mode": "MOTION"},
    {"mode": "PERSON_DETECTION", "min_confidence": True},
    {"mode": "PERSON_DETECTION", "timeout_seconds": 0},
    {"mode": "PERSON_DETECTION", "extra": 2},
])
def test_invalid_params_fail(params):
    """Refuse unavailable modes and malformed workflow requests."""
    result = run_step(VisionResultAdapter(FakeNode()), params)
    assert result.status == StepStatus.FAILED


def test_shutdown_unblocks_waiter():
    """Close wakes the workflow worker without waiting for timeout."""
    adapter = VisionResultAdapter(FakeNode())
    results = []
    thread = threading.Thread(
        target=lambda: results.append(run_step(adapter, {
            "mode": "PERSON_DETECTION", "timeout_seconds": 5,
        }))
    )
    thread.start()
    time.sleep(0.03)
    adapter.close()
    thread.join(timeout=1)
    assert not thread.is_alive()
    assert results[0].status == StepStatus.FAILED
