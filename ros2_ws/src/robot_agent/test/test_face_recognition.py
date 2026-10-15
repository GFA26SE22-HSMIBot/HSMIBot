"""Contract tests for face-recognition workflow and metadata validation."""
import json
import sys
import time
import types

try:
    from std_msgs.msg import String
except ImportError:
    class String:
        def __init__(self, data=''):
            self.data = data

    std_msgs = types.ModuleType('std_msgs')
    msg = types.ModuleType('std_msgs.msg')
    msg.String = String
    std_msgs.msg = msg
    sys.modules['std_msgs'] = std_msgs
    sys.modules['std_msgs.msg'] = msg

from robot_agent.adapters.face_recognition_result import FaceRecognitionResultAdapter
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.sense_and_detect import SenseAndDetectStep


class FakeNode:
    def create_subscription(self, msg_type, topic, callback, depth):
        self.topic = topic
        self.callback = callback
        return object()


def make_message(recognition_status='UNVERIFIED', offset=0, overrides=None):
    data = {
        'status': 'SUCCEEDED',
        'model': 'w600k_mbf',
        'image_width': 640,
        'image_height': 400,
        'face_count': 1,
        'face_bbox': [200, 100, 120, 140],
        'face_confidence': 0.88,
        'recognition_status': recognition_status,
        'person_id': 'person_001' if recognition_status == 'KNOWN' else None,
        'candidate_person_id': 'person_001',
        'max_cosine': 0.82,
        'mean_cosine': 0.74,
        'reason': 'AMBIGUOUS_SCORE',
        'experimental_decisions': recognition_status != 'UNVERIFIED',
        'liveness_verified': False,
        'inference_ms': 42,
        'detection_ms': 18,
        'embedding_ms': 24,
        'pipeline_ms': 50,
        'published_at_unix_ms': int((time.time() + offset) * 1000),
    }
    if overrides:
        data.update(overrides)
    return String(data=json.dumps(data))


def run(node, adapter, params=None):
    node.callback(make_message())
    return SenseAndDetectStep(None, recognition=adapter).execute(
        StepRequest(
            'recognition-1', 'SENSE_AND_DETECT', 'ANALYZE_VISION',
            params or {'mode': 'FACE_RECOGNITION'},
        ),
        WorkflowContext('wf-face-recognition'),
    )


def run_direct(adapter, params=None):
    return SenseAndDetectStep(None, recognition=adapter).execute(
        StepRequest(
            'r', 'SENSE_AND_DETECT', 'ANALYZE_VISION',
            params or {'mode': 'FACE_RECOGNITION'},
        ),
        WorkflowContext('wf'),
    )


def test_unverified_is_success_but_no_unknown_alert():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node)
    result = run(node, adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output['recognition_status'] == 'UNVERIFIED'
    assert result.output['unknown_person_detected'] is False
    assert result.output['max_cosine'] == 0.82
    assert result.output['person_id'] is None


def test_confirmed_known_only_experimental():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node)
    node.callback(make_message('KNOWN'))
    result = run_direct(adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output['person_id'] == 'person_001'
    assert result.output['recognition_status'] == 'KNOWN'


def test_unknown_flag_requires_experimental_metadata():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node)
    node.callback(make_message('UNKNOWN'))
    result = run_direct(adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output['unknown_person_detected'] is True


def test_no_face_is_unverified():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node)
    node.callback(make_message(overrides={
        'face_count': 0,
        'face_bbox': None,
        'face_confidence': None,
        'max_cosine': None,
        'mean_cosine': None,
        'candidate_person_id': None,
        'reason': 'NO_FACE',
    }))
    result = run_direct(adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output['recognition_status'] == 'UNVERIFIED'
    assert result.output['face_count'] == 0


def test_unconfigured_adapter_fails():
    result = run_direct(None)
    assert result.status == StepStatus.FAILED


def test_missing_worker_times_out():
    adapter = FaceRecognitionResultAdapter(FakeNode())
    result = run_direct(adapter, {
        'mode': 'FACE_RECOGNITION',
        'timeout_seconds': 0.02,
    })
    assert result.status == StepStatus.FAILED


def test_old_publication_rejected():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node)
    node.callback(make_message(offset=-10))
    result = run_direct(adapter, {
        'mode': 'FACE_RECOGNITION',
        'timeout_seconds': 0.02,
    })
    assert result.status == StepStatus.FAILED


def test_spoofed_known_without_decision_enable_rejected():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node)
    node.callback(make_message('KNOWN', overrides={
        'experimental_decisions': False,
    }))
    assert adapter._last is None


def test_malformed_invalid_score_rejected():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node)
    node.callback(make_message(overrides={'max_cosine': 2.0}))
    assert adapter._last is None


def test_malformed_bbox_rejected():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node)
    node.callback(make_message(overrides={
        'face_bbox': [600, 10, 80, 80],
    }))
    assert adapter._last is None


def test_failed_child_propagates():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node)
    node.callback(make_message(overrides={
        'status': 'FAILED', 'error': 'model crashed',
    }))
    result = run_direct(adapter, {
        'mode': 'FACE_RECOGNITION',
        'timeout_seconds': 0.02,
    })
    assert result.status == StepStatus.FAILED
    assert 'model crashed' in result.error


def test_recognition_refuses_override_of_quality_confidence():
    result = run_direct(object(), {
        'mode': 'FACE_RECOGNITION',
        'min_confidence': 0.1,
    })
    assert result.status == StepStatus.FAILED
