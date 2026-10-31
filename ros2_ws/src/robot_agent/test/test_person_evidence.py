"""DETECT_PERSON on_detect: person-triggered, face-ranked BEST_SHOT evidence; offline fakes only."""
import importlib.util
import json
import os
import subprocess
import sys
import threading
import time
import types
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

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

from robot_agent.adapters.face_detector_client import FaceDetectorClient  # noqa: E402
from robot_agent.adapters.media_upload import MediaUploader, MediaUploadError  # noqa: E402
from robot_agent.adapters.vision_result import VisionResultAdapter  # noqa: E402
from robot_agent.evidence_capture import (  # noqa: E402
    FACE, PERSON, USABLE_FACE, BestShotSelector, Candidate, EvidenceCapture, EvidencePolicy,
    evidence_parameters)
from robot_agent.models import StepRequest, StepStatus, WorkflowContext  # noqa: E402
from robot_agent.steps.sense_and_detect import SenseAndDetectStep  # noqa: E402

AGENT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AGENT.parent / 'robot_mqtt_gateway'))
from robot_mqtt_gateway import full_protocol  # noqa: E402

FAST = EvidencePolicy(fps=5, min_gap_seconds=0.1, frame_timeout_seconds=0.5, face_timeout_seconds=0.5,
                      upload_seconds=5)
ON_DETECT = {'capture_mode': 'BEST_SHOT', 'duration_seconds': 1, 'max_images': 3, 'media_ids': [71, 72, 73]}


class FakeNode:
    def create_subscription(self, msg_type, topic, callback, depth):
        self.callback = callback
        return object()


def person_message(confidences):
    detections = [{'class_id': 0, 'class': 'person', 'confidence': c, 'bbox': [100, 50, 200, 380]}
                  for c in confidences]
    return String(json.dumps({
        'status': 'SUCCEEDED', 'model': 'yolo26n_ncnn', 'image_width': 640, 'image_height': 480,
        'inference_ms': 90.0, 'pipeline_ms': 120.0, 'person_count': len(detections),
        'detections': detections, 'published_at_unix_ms': int(time.time() * 1000)}))


def face(score, passed=True, px=120):
    return {'bbox': [260, 80, px, px], 'confidence': 0.9, 'landmarks': [[0, 0]] * 5,
            'quality': {'passed': passed, 'score': score, 'reasons': [] if passed else ['POSE_YAW'],
                        'metrics': {'face_px': px}}}


class Camera:
    """Fresh frames with increasing sequence; payload bytes name the frame index."""

    def __init__(self, fail=False):
        self.sequence, self.fail = 0, fail

    def fresh_jpeg(self, after_sequence=None, timeout_seconds=2.0, quality=90):
        if self.fail:
            raise TimeoutError('Camera RGB frame timeout')
        assert after_sequence is None or after_sequence == self.sequence
        self.sequence += 1
        return {'jpeg': b'jpeg-%d' % self.sequence, 'width': 640, 'height': 480, 'sequence': self.sequence}


class Faces:
    """Scripted SCRFD answers per frame: a list of faces, or an exception to raise."""

    def __init__(self, script):
        self.script, self.calls, self.started = list(script), 0, 0

    def start(self):
        self.started += 1

    def detect(self, jpeg, timeout_seconds=5.0):
        self.calls += 1
        answer = self.script[min(self.calls, len(self.script)) - 1]
        if isinstance(answer, Exception):
            raise answer
        return answer


class Uploader:
    def __init__(self, error=None):
        self.uploads, self.error = [], error

    def upload(self, media_id, path, mime_type, deadline=None):
        assert mime_type == 'image/jpeg' and deadline is not None and os.path.isfile(path)
        if self.error:
            raise self.error
        self.uploads.append((media_id, Path(path).read_bytes()))
        return {'upload_status': 'AVAILABLE'}


def capture(faces, tmp_path, people=(0.92,), camera=None, uploader=None, policy=FAST):
    node = FakeNode()
    vision = VisionResultAdapter(node)
    if people:
        node.callback(person_message(people))
    return EvidenceCapture(camera or Camera(), vision, faces, uploader or Uploader(), policy,
                           storage_dir=str(tmp_path)), vision, node


def test_back_turned_frame_never_displaces_a_clear_face(tmp_path):
    # Frame 1: back to the camera (highest person confidence). Frame 2: side face. Frame 3: clear face.
    faces = Faces([[], [face(0.42, passed=False)], [face(0.86)], [], []])
    manager, _, _ = capture(faces, tmp_path)
    evidence = manager.best_shot('step-1', ON_DETECT, 0.5)
    uploaded = manager._uploader.uploads
    assert [data for _, data in uploaded] == [b'jpeg-3', b'jpeg-2']
    assert [m for m, _ in uploaded] == [71, 72]
    assert evidence['face_status'] == 'USABLE_FACE' and evidence['frames'] == 5
    assert evidence['media'][0] == {'media_id': 71, 'size_bytes': 6, 'face_count': 1, 'face_score': 0.86}
    assert evidence['media'][1]['face_score'] == 0.42
    assert list(tmp_path.iterdir()) == []


def test_side_face_is_kept_when_no_frontal_face_appears(tmp_path):
    manager, _, _ = capture(Faces([[], [face(0.35, passed=False)], []]), tmp_path)
    evidence = manager.best_shot('step-2', ON_DETECT, 0.5)
    assert evidence['face_status'] == 'NO_USABLE_FACE'
    assert [data for _, data in manager._uploader.uploads] == [b'jpeg-2']


def test_no_visible_face_still_uploads_the_best_person_frame(tmp_path):
    manager, _, _ = capture(Faces([[]]), tmp_path)
    evidence = manager.best_shot('step-3', ON_DETECT, 0.5)
    assert evidence['face_status'] == 'NO_USABLE_FACE'
    assert evidence['media'] == [{'media_id': 71, 'size_bytes': 6, 'face_count': 0, 'face_score': None}]


def test_detector_failure_keeps_capturing_and_reports_not_assessed(tmp_path):
    faces = Faces([RuntimeError('Face detector response timeout')])
    manager, _, _ = capture(faces, tmp_path)
    evidence = manager.best_shot('step-4', ON_DETECT, 0.5)
    assert evidence['face_status'] == 'NOT_ASSESSED' and faces.calls == 1
    assert len(manager._uploader.uploads) == 1


def test_several_people_are_reported_not_resolved_on_the_robot(tmp_path):
    manager, _, _ = capture(Faces([[face(0.8), face(0.5, passed=False)]]), tmp_path, people=(0.9, 0.8))
    evidence = manager.best_shot('step-5', ON_DETECT, 0.5)
    assert evidence['media'][0]['face_count'] == 2 and evidence['media'][0]['face_score'] == 0.8


def test_frame_without_person_or_face_is_never_uploaded(tmp_path):
    manager, _, _ = capture(Faces([[]]), tmp_path, people=())
    with pytest.raises(RuntimeError, match='EVIDENCE_NO_PERSON_FRAME'):
        manager.best_shot('step-6', ON_DETECT, 0.5)
    assert manager._uploader.uploads == []


def test_camera_unavailable_fails_without_upload(tmp_path):
    manager, _, _ = capture(Faces([[face(0.9)]]), tmp_path, camera=Camera(fail=True))
    with pytest.raises(TimeoutError):
        manager.best_shot('step-7', ON_DETECT, 0.5)
    assert manager._uploader.uploads == []


def test_upload_failure_fails_the_capture_and_removes_temporary_files(tmp_path):
    uploader = Uploader(error=MediaUploadError('MEDIA_UPLOAD_UNREACHABLE'))
    manager, _, _ = capture(Faces([[face(0.9)]]), tmp_path, uploader=uploader)
    with pytest.raises(MediaUploadError):
        manager.best_shot('step-8', ON_DETECT, 0.5)
    assert list(tmp_path.iterdir()) == []


def test_upload_requires_configuration(tmp_path):
    manager, _, _ = capture(Faces([[face(0.9)]]), tmp_path)
    manager._uploader = None
    with pytest.raises(RuntimeError, match='MEDIA_UPLOAD_NOT_CONFIGURED'):
        manager.prepare()  # before the step waits for a person
    with pytest.raises(RuntimeError, match='MEDIA_UPLOAD_NOT_CONFIGURED'):
        manager.best_shot('step-9', ON_DETECT, 0.5)


def test_cancel_stops_sampling_and_nothing_is_uploaded(tmp_path):
    manager, _, _ = capture(Faces([[face(0.9)]]), tmp_path)
    timer = threading.Timer(0.3, lambda: manager.cancel('step-10'))
    timer.start()
    started = time.monotonic()
    with pytest.raises(RuntimeError, match='EVIDENCE_CAPTURE_CANCELED'):
        manager.best_shot('step-10', dict(ON_DETECT, duration_seconds=5), 0.5)
    assert time.monotonic() - started < 1.5
    assert manager._uploader.uploads == [] and manager.cancel('step-10') is False


def test_cancel_for_another_step_is_ignored():
    manager = EvidenceCapture(Camera(), None, None, Uploader())
    assert manager.cancel('step-x') is False


def test_one_capture_session_at_a_time(tmp_path):
    manager, _, _ = capture(Faces([[face(0.9)]]), tmp_path)
    worker = threading.Thread(target=lambda: manager.best_shot('step-a', ON_DETECT, 0.5))
    worker.start()
    time.sleep(0.1)
    with pytest.raises(RuntimeError, match='EVIDENCE_CAPTURE_BUSY'):
        manager.best_shot('step-b', ON_DETECT, 0.5)
    worker.join()


def test_frame_count_follows_window_and_rate(tmp_path):
    camera = Camera()
    manager, _, _ = capture(Faces([[face(0.5)]]), tmp_path, camera=camera)
    evidence = manager.best_shot('step-11', dict(ON_DETECT, duration_seconds=2), 0.5)
    assert evidence['frames'] == camera.sequence <= 10


def test_selector_memory_is_bounded_and_keeps_time_diverse_frames():
    selector = BestShotSelector(max_images=3, min_gap=0.5)
    for i in range(50):
        selector.offer(Candidate(i * 0.1, USABLE_FACE, 0.5 + (i % 7) / 100, 1, 0.5, b'x'))
        assert len(selector.kept) <= 3
    times = sorted(c.at for c in selector.kept)
    assert all(b - a >= 0.5 for a, b in zip(times, times[1:]))
    near = BestShotSelector(max_images=3, min_gap=0.5)
    near.offer(Candidate(0.0, USABLE_FACE, 0.8, 1, 0.8, b'a'))
    near.offer(Candidate(0.1, USABLE_FACE, 0.7, 1, 0.7, b'b'))
    near.offer(Candidate(0.2, PERSON, 0.99, 0, None, b'c'))
    assert [c.jpeg for c in near.result()] == [b'a']
    mixed = BestShotSelector(max_images=3, min_gap=0.0)
    for tier, data in ((PERSON, b'p'), (FACE, b'f')):
        mixed.offer(Candidate(len(mixed.kept), tier, 0.9, 0, None, data))
    assert [c.jpeg for c in mixed.result()] == [b'f']


@pytest.mark.parametrize('bad', [
    dict(ON_DETECT, capture_mode='BURST'), dict(ON_DETECT, duration_seconds=11),
    dict(ON_DETECT, duration_seconds=2.5), dict(ON_DETECT, max_images=4, media_ids=[1, 2, 3, 4]),
    dict(ON_DETECT, media_ids=[71, 72]), dict(ON_DETECT, media_ids=[71, 71, 72]),
    dict(ON_DETECT, media_ids=[71, 72, True]), dict(ON_DETECT, upload=True)])
def test_invalid_on_detect_is_rejected(bad):
    with pytest.raises(ValueError):
        evidence_parameters(bad)


def test_policy_reads_bounded_environment():
    assert EvidencePolicy.from_env({}) == EvidencePolicy()
    assert EvidencePolicy.from_env({'HSMIBOT_EVIDENCE_FPS': '2'}).fps == 2
    for bad in ({'HSMIBOT_EVIDENCE_FPS': '9'}, {'HSMIBOT_EVIDENCE_UPLOAD_SECONDS': '60'},
                {'HSMIBOT_EVIDENCE_MIN_GAP_SECONDS': 'x'}):
        with pytest.raises(ValueError):
            EvidencePolicy.from_env(bad)


# --- ANALYZE_VISION step ---------------------------------------------------------------

def vision_request(params):
    return StepRequest('step-v', 'SENSE_AND_DETECT', 'ANALYZE_VISION', params)


def command(params):
    return {'action': 'ANALYZE_VISION', 'input': params}


class Evidence:
    def __init__(self, result=None, error=None):
        self.calls, self.prepared, self.result, self.error = [], 0, result, error

    def prepare(self):
        self.prepared += 1

    def best_shot(self, step_id, on_detect, min_confidence):
        self.calls.append((step_id, on_detect, min_confidence))
        if self.error:
            raise self.error
        return self.result


EVIDENCE = {'capture_mode': 'BEST_SHOT', 'face_status': 'USABLE_FACE', 'frames': 9,
            'media': [{'media_id': 71, 'size_bytes': 52311, 'face_count': 1, 'face_score': 0.8612}]}


def test_person_detection_without_on_detect_is_unchanged():
    node, evidence = FakeNode(), Evidence(EVIDENCE)
    vision = VisionResultAdapter(node)
    node.callback(person_message([0.9]))
    params = {'mode': 'PERSON_DETECTION', 'timeout_seconds': 2}
    result = SenseAndDetectStep(None, vision=vision, evidence=evidence).execute(
        vision_request(params), WorkflowContext('wf'))
    assert result.status == StepStatus.SUCCEEDED and 'evidence' not in result.output
    assert evidence.calls == [] and evidence.prepared == 0
    assert full_protocol.compact(command(params), result.output) == {
        'action': 'ANALYZE_VISION', 'mode': 'PERSON_DETECTION', 'detected': True, 'count': 1,
        'max_confidence': 0.9, 'recognition_status': None, 'person_id': None, 'unknown_person': None}


def test_detected_person_triggers_capture_in_the_same_step():
    node, evidence = FakeNode(), Evidence(EVIDENCE)
    vision = VisionResultAdapter(node)
    # The first fresh result has nobody; a person appears shortly after.
    node.callback(person_message([0.2]))
    threading.Timer(0.2, lambda: node.callback(person_message([0.88]))).start()
    params = {'mode': 'PERSON_DETECTION', 'timeout_seconds': 3, 'min_confidence': 0.5,
              'on_detect': ON_DETECT}
    result = SenseAndDetectStep(None, vision=vision, evidence=evidence).execute(
        vision_request(params), WorkflowContext('wf'))
    assert result.status == StepStatus.SUCCEEDED
    assert evidence.calls == [('step-v', ON_DETECT, 0.5)] and evidence.prepared == 1
    wire = full_protocol.compact(command(params), result.output)
    assert wire['detected'] is True and wire['evidence'] == dict(
        EVIDENCE, media=[dict(EVIDENCE['media'][0], face_score=0.86)])


def test_no_person_means_no_capture_and_no_upload():
    node, evidence = FakeNode(), Evidence(EVIDENCE)
    vision = VisionResultAdapter(node)
    node.callback(person_message([]))
    params = {'mode': 'PERSON_DETECTION', 'timeout_seconds': 1, 'on_detect': ON_DETECT}
    result = SenseAndDetectStep(None, vision=vision, evidence=evidence).execute(
        vision_request(params), WorkflowContext('wf'))
    assert result.status == StepStatus.SUCCEEDED and result.output['evidence'] is None
    assert evidence.calls == []
    wire = full_protocol.compact(command(params), result.output)
    assert wire['detected'] is False and wire['evidence'] is None


def test_capture_or_upload_failure_fails_the_step_not_a_guess():
    node = FakeNode()
    vision = VisionResultAdapter(node)
    node.callback(person_message([0.9]))
    params = {'mode': 'PERSON_DETECTION', 'timeout_seconds': 1, 'on_detect': ON_DETECT}
    result = SenseAndDetectStep(None, vision=vision, evidence=Evidence(error=MediaUploadError('MEDIA_UPLOAD_HTTP_403'))
                                ).execute(vision_request(params), WorkflowContext('wf'))
    assert result.status == StepStatus.FAILED and result.error == 'MEDIA_UPLOAD_HTTP_403'


@pytest.mark.parametrize('params, error', [
    ({'mode': 'FACE_DETECTION', 'timeout_seconds': 1, 'on_detect': ON_DETECT}, 'only supported'),
    ({'mode': 'PERSON_DETECTION', 'timeout_seconds': 1, 'on_detect': dict(ON_DETECT, max_images=2)},
     'media_ids'),
])
def test_on_detect_is_validated_before_any_capture(params, error):
    evidence = Evidence(EVIDENCE)
    result = SenseAndDetectStep(None, vision=Mock(), face=Mock(), evidence=evidence).execute(
        vision_request(params), WorkflowContext('wf'))
    assert result.status == StepStatus.FAILED and error in result.error and evidence.calls == []


def test_on_detect_without_capture_manager_fails():
    params = {'mode': 'PERSON_DETECTION', 'timeout_seconds': 1, 'on_detect': ON_DETECT}
    result = SenseAndDetectStep(None, vision=Mock()).execute(vision_request(params), WorkflowContext('wf'))
    assert result.status == StepStatus.FAILED and result.error == 'EVIDENCE_CAPTURE_NOT_CONFIGURED'


# --- No identity work on the Robot -------------------------------------------------------

def test_new_path_loads_no_recognition_model_or_gallery():
    client = FaceDetectorClient(python='/venv/python', environ={})
    joined = ' '.join(client.command)
    assert 'infer_face_server.py' in joined and '--quality' in client.command
    assert 'scrfd_500m.onnx' in joined
    for forbidden in ('recognition', 'w600k', 'gallery', 'embedding'):
        assert forbidden not in joined
    code = ('import sys; import robot_agent.evidence_capture, robot_agent.adapters.face_detector_client; '
            'print(any("face_recognition" in m or "face_best_shot" in m for m in sys.modules))')
    out = subprocess.run([sys.executable, '-c', code], cwd=str(AGENT), capture_output=True, text=True,
                         check=True)
    assert out.stdout.strip() == 'False'


FAKE_SERVER = '''import json, sys, time
for line in sys.stdin:
    request = json.loads(line)
    if request['jpeg_base64'] == '':
        time.sleep(5)
    print(json.dumps({"status": "SUCCEEDED", "face_count": 1, "detections": [{"bbox": [1, 2, 30, 30]}]}),
          flush=True)
'''


def test_face_detector_client_times_out_kills_and_restarts(tmp_path):
    script = tmp_path / 'fake_face_server.py'
    script.write_text(FAKE_SERVER)
    client = FaceDetectorClient(python=sys.executable, script=str(script), model='m.onnx', environ={})
    try:
        assert client.detect(b'jpeg', timeout_seconds=5) == [{'bbox': [1, 2, 30, 30]}]
        first = client._child
        with pytest.raises(RuntimeError, match='timeout'):
            client.detect(b'', timeout_seconds=0.3)
        assert client._child is None and first.poll() is not None
        assert client.detect(b'jpeg', timeout_seconds=5)[0]['bbox'] == [1, 2, 30, 30]
    finally:
        client.close()


def test_face_detector_input_size_is_validated():
    with pytest.raises(ValueError):
        FaceDetectorClient(environ={'HSMIBOT_EVIDENCE_FACE_INPUT_SIZE': '480'})


# --- Shared upload budget and camera frames ----------------------------------------------

def test_upload_deadline_caps_attempts_and_stops_when_spent(tmp_path):
    path = tmp_path / 'e.jpg'
    path.write_bytes(b'\xff\xd8jpeg')
    timeouts = []

    def opener(request, timeout):
        timeouts.append(timeout)
        raise OSError('unreachable')

    now = [100.0]
    uploader = MediaUploader('https://backend.example', 7, 'key', opener=opener, sleep=lambda s: None,
                             clock=lambda: now[0])
    with pytest.raises(MediaUploadError, match='MEDIA_UPLOAD_UNREACHABLE'):
        uploader.upload(71, str(path), 'image/jpeg', deadline=104.0)
    assert timeouts == [4.0, 4.0, 4.0]
    timeouts.clear()
    with pytest.raises(MediaUploadError, match='MEDIA_UPLOAD_DEADLINE'):
        uploader.upload(71, str(path), 'image/jpeg', deadline=100.5)
    assert timeouts == []


def test_camera_fresh_jpeg_encodes_in_memory_without_files(tmp_path):
    encoded = SimpleNamespace(tobytes=lambda: b'\xff\xd8x')
    cv2 = SimpleNamespace(imencode=Mock(return_value=(True, encoded)), IMWRITE_JPEG_QUALITY=1)
    dependencies = {'cv2': cv2, 'cv_bridge': SimpleNamespace(CvBridge=Mock()),
                    'sensor_msgs': SimpleNamespace(), 'sensor_msgs.msg': SimpleNamespace(Image=Mock()),
                    'robot_agent.adapters.mjpeg_stream': SimpleNamespace(MjpegStreamServer=Mock())}
    spec = importlib.util.spec_from_file_location('_evidence_camera_unit',
                                                  AGENT / 'robot_agent/adapters/ros_camera.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict('sys.modules', dependencies):
        spec.loader.exec_module(module)
    camera = object.__new__(module.RosCameraAdapter)
    camera._condition, camera._closed = threading.Condition(), False
    camera._sequence, camera._latest_message = 4, object()
    camera._storage_dir = tmp_path
    frame = SimpleNamespace(shape=(480, 640, 3), size=480 * 640 * 3)
    camera._bridge = SimpleNamespace(imgmsg_to_cv2=lambda *a, **kw: frame)
    assert camera.fresh_jpeg(after_sequence=3)['sequence'] == 4
    with pytest.raises(TimeoutError):
        camera.fresh_jpeg(after_sequence=4, timeout_seconds=0.05)
    assert camera.fresh_jpeg(after_sequence=3)['jpeg'] == b'\xff\xd8x'
    assert list(tmp_path.iterdir()) == []
