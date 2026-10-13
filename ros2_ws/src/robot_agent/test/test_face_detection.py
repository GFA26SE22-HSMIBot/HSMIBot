"""Validate FACE_DETECTION workflow contract and fail-closed edge cases."""

import json
import time

from std_msgs.msg import String

from robot_agent.adapters.vision_result import VisionResultAdapter
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.sense_and_detect import SenseAndDetectStep


class FakeNode:
    """Record the face topic callback without spinning ROS."""

    def create_subscription(self, msg_type, topic, callback, depth):
        """Store the callback used by the adapter."""
        self.topic = topic
        self.callback = callback
        return object()


def face_message(count=1, offset=0, error=None, corrupt=None):
    """Construct SCRFD V1 JSON with a timestamp like real worker output."""
    data = {
        "status": "FAILED" if error else "SUCCEEDED",
        "model": "scrfd_500m", "image_width": 640, "image_height": 400,
        "inference_ms": 15.8, "pipeline_ms": 28.0,
        "face_count": count,
        "published_at_unix_ms": int((time.time() + offset) * 1000),
        "detections": [{
            "class_id": 0, "class": "face", "confidence": 0.56,
            "bbox": [300, 110, 25, 37],
            "landmarks": [[310, 120], [320, 121], [315, 127],
                          [309, 137], [319, 138]],
        }] if count else [],
    }
    if error:
        data["error"] = error
    if corrupt:
        corrupt(data)
    msg = String()
    msg.data = json.dumps(data)
    return msg


def setup():
    """Create a configured face-result adapter and fake ROS publisher."""
    node = FakeNode()
    adapter = VisionResultAdapter(
        node, topic="/robot_agent/vision/face_detections",
        model="scrfd_500m", detection_class="face",
        count_field="face_count",
    )
    return node, adapter


def execute(adapter, params=None):
    """Execute a face-detection step independently of the ROS executor."""
    request = StepRequest(
        "face-001", "SENSE_AND_DETECT", "ANALYZE_VISION",
        params or {"mode": "FACE_DETECTION"},
    )
    return SenseAndDetectStep(None, face=adapter).execute(
        request, WorkflowContext("wf-face-test"),
    )


def test_face_detected():
    """Accept a fresh valid face including landmarks."""
    node, adapter = setup()
    assert node.topic == "/robot_agent/vision/face_detections"
    node.callback(face_message())
    result = execute(adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["face_count"] == 1
    assert len(result.output["detections"][0]["landmarks"]) == 5
    assert result.output["mode"] == "FACE_DETECTION"
    assert "person_count" not in result.output


def test_empty_scene_is_success():
    """No faces in a valid image is not an inference error."""
    node, adapter = setup()
    node.callback(face_message(count=0))
    result = execute(adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["face_count"] == 0
    assert result.output["detections"] == []


def test_minimum_confidence_filter():
    """Apply caller's confidence threshold to the face count."""
    node, adapter = setup()
    node.callback(face_message())
    result = execute(adapter, {
        "mode": "FACE_DETECTION", "min_confidence": 0.8,
    })
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["face_count"] == 0


def test_missing_face_worker_fails():
    """Never report success if the face topic has no fresh publication."""
    _, adapter = setup()
    result = execute(adapter, {
        "mode": "FACE_DETECTION", "timeout_seconds": 0.02,
    })
    assert result.status == StepStatus.FAILED
    assert "timeout" in result.error.lower()


def test_stale_face_result_fails():
    """Refuse a result delayed in transit for ten seconds."""
    node, adapter = setup()
    node.callback(face_message(offset=-10))
    result = execute(adapter, {
        "mode": "FACE_DETECTION", "timeout_seconds": 0.02,
    })
    assert result.status == StepStatus.FAILED


def test_face_inference_error_propagates():
    """Propagate actual SCRFD failures without fabricating a face count."""
    node, adapter = setup()
    node.callback(face_message(error="face model failed"))
    result = execute(adapter)
    assert result.status == StepStatus.FAILED
    assert "face model failed" in result.error


def test_missing_landmarks_rejected():
    """Reject incomplete face detections rather than returning success."""
    node, adapter = setup()
    node.callback(face_message(
        corrupt=lambda data: data["detections"][0].pop("landmarks")
    ))
    result = execute(adapter, {
        "mode": "FACE_DETECTION", "timeout_seconds": 0.02,
    })
    assert result.status == StepStatus.FAILED


def test_invalid_face_bbox_rejected():
    """Reject coordinates extending beyond the actual image."""
    node, adapter = setup()
    node.callback(face_message(
        corrupt=lambda data: data["detections"][0].update(
            {"bbox": [625, 20, 100, 100]})
    ))
    result = execute(adapter, {
        "mode": "FACE_DETECTION", "timeout_seconds": 0.02,
    })
    assert result.status == StepStatus.FAILED


def test_person_model_on_face_topic_rejected():
    """Do not misinterpret a person's YOLO result as an SCRFD face."""
    node, adapter = setup()
    node.callback(face_message(
        corrupt=lambda data: data.update({"model": "yolo26n_ncnn"})
    ))
    result = execute(adapter, {
        "mode": "FACE_DETECTION", "timeout_seconds": 0.02,
    })
    assert result.status == StepStatus.FAILED


def test_face_adapter_missing_fails():
    """FACE mode requires a separately configured face adapter."""
    result = execute(None)
    assert result.status == StepStatus.FAILED
    assert "not configured" in result.error
