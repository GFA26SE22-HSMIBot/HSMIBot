"""Motion adapter contracts and workflow integration without actual camera."""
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

from robot_agent.adapters.motion_result import MotionResultAdapter
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.sense_and_detect import SenseAndDetectStep


class FakeNode:
    def create_subscription(self, msg, topic, callback, depth):
        self.callback = callback
        self.topic = topic
        return object()


def sample(ready=True, detected=True, score=0.15, offset=0):
    payload = {
        'status': 'SUCCEEDED',
        'model': 'frame_diff_v1',
        'image_width': 640,
        'image_height': 400,
        'analysis_ready': ready,
        'motion_detected': detected,
        'motion_score': score,
        'reason': 'FRAME_DIFFERENCE' if ready else 'WARMING_UP',
        'camera_motion_sensitive': True,
        'inference_ms': 2.0,
        'pipeline_ms': 3.0,
        'published_at_unix_ms': int((time.time() + offset) * 1000),
    }
    return String(data=json.dumps(payload))


def run_step(adapter, params=None):
    return SenseAndDetectStep(None, motion=adapter).execute(
        StepRequest(
            'step', 'SENSE_AND_DETECT', 'ANALYZE_VISION',
            params or {'mode': 'MOTION'},
        ),
        WorkflowContext('wf'),
    )


def test_motion_true():
    node = FakeNode()
    adapter = MotionResultAdapter(node)
    node.callback(sample())
    result = run_step(adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output['motion_detected'] is True
    assert result.output['camera_motion_sensitive'] is True


def test_motion_static():
    node = FakeNode()
    adapter = MotionResultAdapter(node)
    node.callback(sample(detected=False, score=0))
    result = run_step(adapter)
    assert result.output['motion_detected'] is False


def test_warmup_is_inconclusive():
    node = FakeNode()
    adapter = MotionResultAdapter(node)
    node.callback(sample(ready=False, detected=False, score=0))
    result = run_step(adapter)
    assert result.output['motion_detected'] is None
    assert result.output['analysis_ready'] is False


def test_stale_message_times_out():
    node = FakeNode()
    adapter = MotionResultAdapter(node)
    node.callback(sample(offset=-15))
    result = run_step(adapter, {'mode': 'MOTION', 'timeout_seconds': 0.02})
    assert result.status == StepStatus.FAILED


def test_missing_worker_fails():
    adapter = MotionResultAdapter(FakeNode())
    result = run_step(adapter, {'mode': 'MOTION', 'timeout_seconds': 0.02})
    assert result.status == StepStatus.FAILED


def test_bad_score_rejected():
    node = FakeNode()
    adapter = MotionResultAdapter(node)
    node.callback(sample(score=2))
    assert adapter._last is None


def test_motion_rejects_confidence_probability():
    result = run_step(
        MotionResultAdapter(FakeNode()),
        {'mode': 'MOTION', 'min_confidence': 0.3},
    )
    assert result.status == StepStatus.FAILED


def test_closed_adapter():
    node = FakeNode()
    adapter = MotionResultAdapter(node)
    adapter.close()
    result = run_step(adapter, {'mode': 'MOTION', 'timeout_seconds': 0.02})
    assert result.status == StepStatus.FAILED
