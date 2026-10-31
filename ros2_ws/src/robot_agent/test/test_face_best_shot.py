"""Multi-frame best shot: window limits, selection, identity safety and wire compatibility."""
import json
import sys
import threading
import time
import types
from pathlib import Path

import pytest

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

from robot_agent.adapters.face_recognition_result import FaceRecognitionResultAdapter  # noqa: E402
from robot_agent.face_best_shot import select_best_shot  # noqa: E402
from robot_agent.models import StepRequest, StepStatus, WorkflowContext  # noqa: E402
from robot_agent.steps.sense_and_detect import SenseAndDetectStep  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'robot_mqtt_gateway'))
from robot_mqtt_gateway import full_protocol  # noqa: E402


class FakeNode:
    def create_subscription(self, msg_type, topic, callback, depth):
        self.callback = callback
        return object()


def quality(score, reasons=()):
    return {'passed': not reasons, 'score': score, 'reasons': list(reasons),
            'metrics': {'face_px': 140, 'sharpness': 120.0, 'brightness': 128.0, 'contrast': 40.0,
                        'yaw_ratio': 0.02, 'roll_deg': 1.0, 'confidence': 0.9},
            'occlusion': 'NOT_ASSESSED'}


def frame(seq, score=0.8, *, reasons=(), faces=1, match='AMBIGUOUS', candidate='person_001',
          status='UNVERIFIED', gate=True, cosine=0.6):
    """A recognition-server payload; single passing faces carry a cosine and frame match."""
    single, passed = faces == 1, faces == 1 and not reasons
    data = {
        'status': 'SUCCEEDED', 'model': 'w600k_mbf', 'image_width': 640, 'image_height': 480,
        'face_count': faces, 'face_bbox': [200, 100, 140, 160] if single else None,
        'face_confidence': 0.9 if single else None, 'recognition_status': status,
        'person_id': candidate if status == 'KNOWN' else None,
        'candidate_person_id': candidate if passed else None,
        'max_cosine': cosine if passed else None, 'mean_cosine': cosine - 0.05 if passed else None,
        'reason': ('NO_FACE' if faces == 0 else 'MULTIPLE_FACES' if faces > 1
                   else 'INSUFFICIENT_QUALITY' if reasons else 'TEMPORAL_CONFIRMATION_REQUIRED'),
        'experimental_decisions': True, 'liveness_verified': False,
        'inference_ms': 40, 'detection_ms': 15, 'embedding_ms': 20, 'pipeline_ms': 55,
        'published_at_unix_ms': int(time.time() * 1000),
        'camera_stamp': {'sec': 1000 + seq, 'nanosec': 0},
    }
    if gate:
        data.update(quality_gate=True, frame_seq=seq,
                    quality=quality(score, reasons) if single else None,
                    frame_match=match if passed else None)
    return String(data=json.dumps(data))


def validated(*messages):
    """Payloads as the adapter accepted them (validation included), oldest first."""
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=1, max_frames=10)
    for m in messages:
        node.callback(m)
    assert len(adapter._history) == len(messages), 'a test frame failed adapter validation'
    return [item for _, item in adapter._history]


def publish_later(node, messages, gap=0.05):
    def run():
        for m in messages:
            time.sleep(gap)
            node.callback(m)
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    return thread


# Selection

def test_sharpest_frame_wins_not_the_last_one():
    out = select_best_shot(validated(frame(1, 0.55), frame(2, 0.91), frame(3, 0.60)), 3)
    assert out['quality_status'] == 'OK'
    assert out['best_shot']['frame_seq'] == 2
    assert out['best_shot']['camera_stamp'] == {'sec': 1002, 'nanosec': 0}
    assert out['selection']['score'] == 0.91 and out['selection']['runner_up_score'] == 0.60
    assert 'not the latest' in out['selection']['explanation']
    assert out['frames'] == {'considered': 3, 'accepted': 3, 'no_face': 0, 'multiple_faces': 0,
                             'insufficient_quality': 0}


def test_blurred_frames_are_skipped_even_if_latest():
    out = select_best_shot(validated(frame(1, 0.7), frame(2, 0.2, reasons=['BLURRY'])), 3)
    assert out['best_shot']['frame_seq'] == 1 and out['frames']['insufficient_quality'] == 1


def test_unanimous_confirmed_match_is_known():
    out = select_best_shot(validated(frame(1, 0.6, match='KNOWN'),
                                     frame(2, 0.9, match='KNOWN', status='KNOWN')), 3)
    assert out['recognition_status'] == 'KNOWN' and out['person_id'] == 'person_001'
    assert out['reason'] == 'EXPERIMENTAL_TEMPORAL_MATCH'


def test_match_without_worker_confirmation_stays_unverified():
    out = select_best_shot(validated(frame(1, match='KNOWN'), frame(2, match='KNOWN')), 3)
    assert out['recognition_status'] == 'UNVERIFIED' and out['person_id'] is None


def test_second_person_in_window_never_inherits_the_first_identity():
    # Person A confirmed, then a sharper face matching person B: no name at all.
    out = select_best_shot(validated(
        frame(1, 0.6, match='KNOWN', status='KNOWN'),
        frame(2, 0.95, match='KNOWN', candidate='person_002')), 3)
    assert out['recognition_status'] == 'UNVERIFIED' and out['person_id'] is None
    assert out['reason'] == 'IDENTITY_INCONSISTENT'
    # Person A confirmed, then an unmatched (ambiguous) face: still no name.
    out = select_best_shot(validated(frame(1, 0.6, match='KNOWN', status='KNOWN'),
                                     frame(2, 0.95, match='AMBIGUOUS', candidate='person_002')), 3)
    assert out['recognition_status'] == 'UNVERIFIED' and out['person_id'] is None


def test_known_and_unknown_in_one_window_is_inconsistent():
    out = select_best_shot(validated(frame(1, match='KNOWN', status='KNOWN'),
                                     frame(2, match='UNKNOWN', status='UNKNOWN', cosine=0.1)), 3)
    assert out['recognition_status'] == 'UNVERIFIED' and out['reason'] == 'IDENTITY_INCONSISTENT'


def test_multiple_faces_frames_are_not_used_for_identity():
    out = select_best_shot(validated(frame(1, faces=2), frame(2, faces=3)), 3)
    assert out['quality_status'] == 'MULTIPLE_FACES' and out['face_count'] == 3
    assert out['recognition_status'] == 'UNVERIFIED' and out['best_shot'] is None


def test_no_valid_frame_is_insufficient_quality_not_a_guess():
    out = select_best_shot(validated(frame(1, 0.3, reasons=['BLURRY']),
                                     frame(2, 0.2, reasons=['TOO_DARK', 'POSE_YAW'])), 3)
    assert out['quality_status'] == out['reason'] == 'INSUFFICIENT_QUALITY'
    assert out['recognition_status'] == 'UNVERIFIED' and out['person_id'] is None
    assert out['candidate_person_id'] is None and out['face_count'] == 1
    assert out['selection']['rejection_reasons'] == ['BLURRY', 'POSE_YAW', 'TOO_DARK']


def test_no_face_in_window():
    out = select_best_shot(validated(frame(1, faces=0), frame(2, faces=0)), 3)
    assert out['quality_status'] == 'NO_FACE' and out['face_count'] == 0


def test_worker_without_quality_gate_keeps_single_result_behavior():
    out = select_best_shot(validated(frame(1, gate=False, status='KNOWN', match=None)), 3)
    assert out['quality_status'] == 'NOT_ASSESSED' and out['recognition_status'] == 'KNOWN'


# Collection window

def test_window_collects_frames_published_after_the_step_starts():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=0.6, max_frames=10)
    publish_later(node, [frame(i, 0.5 + i / 10) for i in range(1, 4)])
    started = time.monotonic()
    results = adapter.collect(timeout_seconds=5)
    assert [r['frame_seq'] for r in results] == [1, 2, 3]
    assert 0.5 < time.monotonic() - started < 1.5


def test_max_frames_ends_the_window_early_and_bounds_memory():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=10, max_frames=3)
    for i in range(100):
        node.callback(frame(i))
    assert len(adapter._history) == FaceRecognitionResultAdapter.HISTORY
    publish_later(node, [frame(200 + i) for i in range(5)], gap=0.02)
    started = time.monotonic()
    results = adapter.collect(timeout_seconds=10)
    assert len(results) == 3 and time.monotonic() - started < 2
    # The fresh cached result counts first; the 100 older ones never do.
    assert results[0]['frame_seq'] == 99


def test_window_never_outlasts_the_step_timeout():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=30, max_frames=10)
    publish_later(node, [frame(1)])
    started = time.monotonic()
    assert len(adapter.collect(timeout_seconds=1)) == 1
    assert time.monotonic() - started < 1.5


def test_camera_or_worker_silent_times_out():
    adapter = FaceRecognitionResultAdapter(FakeNode(), window_seconds=1, max_frames=10)
    with pytest.raises(TimeoutError):
        adapter.collect(timeout_seconds=0.2)


def test_stale_cached_result_is_not_used():
    node = FakeNode()
    offset = [0.0]
    adapter = FaceRecognitionResultAdapter(node, clock=lambda: time.monotonic() + offset[0],
                                           window_seconds=0.1, max_frames=10)
    node.callback(frame(1))
    offset[0] = 10  # the cached result is now older than max_age_seconds
    with pytest.raises(TimeoutError):
        adapter.collect(timeout_seconds=0.05)


def test_worker_failure_during_window_fails_safe():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=2, max_frames=10)
    failed = String(data=json.dumps({'status': 'FAILED', 'model': 'w600k_mbf',
                                     'error': 'camera lost',
                                     'published_at_unix_ms': int(time.time() * 1000)}))
    publish_later(node, [frame(1), failed])
    with pytest.raises(RuntimeError, match='camera lost'):
        adapter.collect(timeout_seconds=5)


def test_cancel_stops_an_active_window():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=10, max_frames=10)
    assert adapter.cancel_pending() is False
    publish_later(node, [frame(1)])
    threading.Timer(0.3, adapter.cancel_pending).start()
    started = time.monotonic()
    with pytest.raises(RuntimeError, match='cancelled'):
        adapter.collect(timeout_seconds=10)
    assert time.monotonic() - started < 2
    # The next capture starts clean.
    node.callback(frame(2))
    adapter.window_seconds = 0.05
    assert adapter.collect(timeout_seconds=1)[0]['frame_seq'] == 2


def test_close_wakes_an_active_window():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=10, max_frames=10)
    threading.Timer(0.2, adapter.close).start()
    with pytest.raises(RuntimeError, match='closed'):
        adapter.collect(timeout_seconds=10)


def test_malformed_quality_is_dropped():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=1, max_frames=10)
    bad = json.loads(frame(1).data)
    bad['quality']['passed'] = True
    bad['quality']['reasons'] = ['BLURRY']  # contradicts passed
    node.callback(String(data=json.dumps(bad)))
    spoof = json.loads(frame(2).data)
    spoof['quality_gate'] = False  # quality without a gate
    node.callback(String(data=json.dumps(spoof)))
    assert len(adapter._history) == 0


def test_invalid_window_configuration_is_rejected(monkeypatch):
    monkeypatch.setenv('HSMIBOT_FACE_BEST_SHOT_MAX_FRAMES', '500')
    with pytest.raises(ValueError):
        FaceRecognitionResultAdapter(FakeNode())
    monkeypatch.setenv('HSMIBOT_FACE_BEST_SHOT_MAX_FRAMES', '5')
    monkeypatch.setenv('HSMIBOT_FACE_BEST_SHOT_WINDOW_SECONDS', '2.5')
    adapter = FaceRecognitionResultAdapter(FakeNode())
    assert (adapter.window_seconds, adapter.max_frames) == (2.5, 5)


# Step and MQTT wire

COMMAND = {'action': 'ANALYZE_VISION', 'input': {'mode': 'FACE_RECOGNITION', 'timeout_seconds': 5}}

def test_step_output_fits_the_unchanged_mqtt_contract():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=0.5, max_frames=10)
    publish_later(node, [frame(1, 0.4, reasons=['BLURRY']),
                         frame(2, 0.9, match='UNKNOWN', status='UNKNOWN', cosine=0.1),
                         frame(3, 0.6, match='UNKNOWN', cosine=0.12)])
    result = SenseAndDetectStep(None, recognition=adapter).execute(
        StepRequest('face-1', 'SENSE_AND_DETECT', 'ANALYZE_VISION',
                    {'mode': 'FACE_RECOGNITION', 'timeout_seconds': 5}),
        WorkflowContext('wf-face'))
    assert result.status == StepStatus.SUCCEEDED
    out = result.output
    assert out['recognition_status'] == 'UNKNOWN' and out['unknown_person_detected'] is True
    assert out['best_shot']['frame_seq'] == 2 and out['selection']['window_seconds'] == 0.5
    assert 'quality' not in out and 'frame_match' not in out
    wire = full_protocol.compact(COMMAND, out)
    assert wire == {'action': 'ANALYZE_VISION', 'mode': 'FACE_RECOGNITION', 'detected': True,
                    'count': 1, 'max_confidence': None, 'recognition_status': 'UNKNOWN',
                    'person_id': None, 'unknown_person': True}


def test_insufficient_quality_reaches_the_wire_as_unverified():
    node = FakeNode()
    adapter = FaceRecognitionResultAdapter(node, window_seconds=0.3, max_frames=10)
    publish_later(node, [frame(1, 0.2, reasons=['BLURRY'])])
    result = SenseAndDetectStep(None, recognition=adapter).execute(
        StepRequest('face-2', 'SENSE_AND_DETECT', 'ANALYZE_VISION',
                    {'mode': 'FACE_RECOGNITION', 'timeout_seconds': 5}),
        WorkflowContext('wf-face'))
    assert result.output['quality_status'] == 'INSUFFICIENT_QUALITY'
    wire = full_protocol.compact(COMMAND, result.output)
    assert wire['recognition_status'] == 'UNVERIFIED' and wire['person_id'] is None
    assert wire['unknown_person'] is False
