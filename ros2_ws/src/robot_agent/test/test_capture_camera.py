"""Camera unit tests with injected ROS/OpenCV boundaries; no device or ROS runtime."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest


@pytest.fixture
def camera_module():
    cv2 = SimpleNamespace(VideoWriter=Mock(), VideoWriter_fourcc=lambda *codec: ''.join(codec),
                          error=RuntimeError, CAP_PROP_FRAME_COUNT=7, CAP_PROP_FPS=5)
    dependencies = {'cv2': cv2, 'cv_bridge': SimpleNamespace(CvBridge=Mock()),
                    'sensor_msgs': SimpleNamespace(), 'sensor_msgs.msg': SimpleNamespace(Image=Mock()),
                    'robot_agent.adapters.mjpeg_stream': SimpleNamespace(MjpegStreamServer=Mock())}
    path = Path(__file__).resolve().parents[1] / 'robot_agent/adapters/ros_camera.py'
    spec = importlib.util.spec_from_file_location('_capture_camera_unit', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict('sys.modules', dependencies):
        spec.loader.exec_module(module)
    return module


def test_writer_falls_back_to_webm_and_removes_rejected_encoder_files(camera_module, tmp_path):
    module = camera_module
    failed, working = Mock(), Mock()
    failed.isOpened.return_value = False
    working.isOpened.return_value = True
    module.cv2.VideoWriter.side_effect = [failed, working]
    camera = object.__new__(module.RosCameraAdapter)
    camera._storage_dir = tmp_path
    writer, path, codec, mime = camera._open_writer('capture_', 15, 64, 48)
    assert (writer, codec, mime) == (working, 'VP80', 'video/webm')
    assert path.endswith('.webm') and list(tmp_path.iterdir()) == [Path(path)]
    failed.release.assert_called_once()


def test_no_playable_codec_fails_and_cleans_all_attempts(camera_module, tmp_path):
    module = camera_module
    module.cv2.VideoWriter.side_effect = RuntimeError('encoder unavailable')
    camera = object.__new__(module.RosCameraAdapter)
    camera._storage_dir = tmp_path
    with pytest.raises(RuntimeError, match='browser-playable'):
        camera._open_writer('capture_', 15, 64, 48)
    assert list(tmp_path.iterdir()) == []


def test_video_throttles_30hz_camera_frames_to_15fps_playback(camera_module, tmp_path):
    module = camera_module
    camera = object.__new__(module.RosCameraAdapter)
    camera._sequence, camera._closed = 0, False
    camera._storage_dir, camera._topic = tmp_path, '/camera'
    camera._latest_message = object()
    frame = SimpleNamespace(shape=(48, 64, 3), size=48*64*3)
    camera._bridge = SimpleNamespace(imgmsg_to_cv2=lambda *a, **kw: frame)
    clock = SimpleNamespace(now=0.0)

    class Frames:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def wait(self, timeout):
            clock.now += 1/30
            camera._sequence += 1

    camera._condition = Frames()
    writer = Mock()
    writer.isOpened.return_value = True
    module.cv2.VideoWriter.return_value = writer
    writer.release.side_effect = lambda: next(tmp_path.iterdir()).write_bytes(b'encoded-video')
    capture = Mock()
    capture.isOpened.return_value = True
    capture.read.return_value = (True, frame)
    capture.get.side_effect = lambda prop: writer.write.call_count if prop == module.cv2.CAP_PROP_FRAME_COUNT else 15
    module.cv2.VideoCapture = Mock(return_value=capture)
    module.time = SimpleNamespace(monotonic=lambda: clock.now)
    result = camera.record_video('mission', 'step', 2)
    assert 29 <= writer.write.call_count <= 31  # two seconds at 15 FPS, not 60 frames
    assert result['duration_seconds'] == pytest.approx(2, abs=0.1)
    assert result['mime_type'] == 'video/mp4'
    capture.release.assert_called_once()


def test_real_encoder_produces_a_decodable_short_video(camera_module, tmp_path):
    import cv2
    import numpy as np

    camera_module.cv2 = cv2
    camera = object.__new__(camera_module.RosCameraAdapter)
    camera._storage_dir = tmp_path
    writer, path, codec, mime = camera._open_writer('real_', 15, 64, 48)
    try:
        for _ in range(30):
            writer.write(np.zeros((48, 64, 3), dtype=np.uint8))
    finally:
        writer.release()
    capture = cv2.VideoCapture(path)
    try:
        ok, frame = capture.read()
        assert ok and frame.shape == (48, 64, 3)
        assert capture.get(cv2.CAP_PROP_FRAME_COUNT) / capture.get(cv2.CAP_PROP_FPS) == pytest.approx(2, abs=0.1)
        assert (codec, mime) in (('avc1', 'video/mp4'), ('VP80', 'video/webm'))
    finally:
        capture.release()


def _stream_camera(module):
    import threading
    camera = object.__new__(module.RosCameraAdapter)
    camera._condition = threading.Condition()
    camera._closed = False
    camera._stream_server = None
    return camera


SECRET = 'camera-shared-secret-32-characters'


def test_serve_stream_opens_listener_once_without_waiting_for_a_frame(camera_module, monkeypatch):
    monkeypatch.setenv('HSMIBOT_STREAM_HOST', '100.101.138.78')
    monkeypatch.setenv('HSMIBOT_STREAM_PORT', '8081')
    monkeypatch.setenv('HSMIBOT_STREAM_KEY', SECRET)
    server_class = camera_module.MjpegStreamServer
    server_class.reset_mock()
    camera = _stream_camera(camera_module)
    assert camera.serve_stream() == ('100.101.138.78', 8081)
    assert camera.serve_stream() == ('100.101.138.78', 8081)
    server_class.assert_called_once_with(camera, '100.101.138.78', SECRET, 8081)
    server_class.return_value.start.assert_called_once()


@pytest.mark.parametrize('host, port, error', [
    ('', '8081', RuntimeError), ('192.168.1.5', '8081', ValueError),
    ('0.0.0.0', '8081', ValueError), ('100.101.138.78', '80', ValueError)])
def test_serve_stream_binds_only_a_tailnet_address(camera_module, monkeypatch, host, port, error):
    monkeypatch.setenv('HSMIBOT_STREAM_HOST', host)
    monkeypatch.setenv('HSMIBOT_STREAM_PORT', port)
    monkeypatch.setenv('HSMIBOT_STREAM_KEY', SECRET)
    camera_module.MjpegStreamServer.reset_mock()
    with pytest.raises(error):
        _stream_camera(camera_module).serve_stream()
    camera_module.MjpegStreamServer.assert_not_called()


@pytest.mark.parametrize('secret', ['', '   ', 'too-short'])
def test_serve_stream_fails_closed_without_a_usable_shared_secret(camera_module, monkeypatch, secret):
    """Streaming enabled plus absent or invalid auth config must never open a listener."""
    monkeypatch.setenv('HSMIBOT_STREAM_HOST', '100.101.138.78')
    monkeypatch.setenv('HSMIBOT_STREAM_PORT', '8081')
    monkeypatch.setenv('HSMIBOT_STREAM_KEY', secret)
    monkeypatch.delenv('HSMIBOT_STREAM_KEY_FILE', raising=False)
    camera_module.MjpegStreamServer.reset_mock()
    with pytest.raises(RuntimeError) as failure:
        _stream_camera(camera_module).serve_stream()
    assert not secret.strip() or secret.strip() not in str(failure.value)
    camera_module.MjpegStreamServer.assert_not_called()


def test_serve_stream_reads_the_shared_secret_from_a_private_file(camera_module, monkeypatch, tmp_path):
    key_file = tmp_path / 'camera.key'
    key_file.write_text(SECRET + '\n', encoding='utf-8')
    monkeypatch.setenv('HSMIBOT_STREAM_HOST', '100.101.138.78')
    monkeypatch.setenv('HSMIBOT_STREAM_PORT', '8081')
    monkeypatch.delenv('HSMIBOT_STREAM_KEY', raising=False)
    monkeypatch.setenv('HSMIBOT_STREAM_KEY_FILE', str(key_file))
    camera_module.MjpegStreamServer.reset_mock()
    camera = _stream_camera(camera_module)
    assert camera.serve_stream() == ('100.101.138.78', 8081)
    camera_module.MjpegStreamServer.assert_called_once_with(camera, '100.101.138.78', SECRET, 8081)


def test_effects_live_stream_is_opt_in_and_never_raises(monkeypatch):
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from robot_agent.effects_agent import start_live_stream
    camera, logger = Mock(), Mock()
    monkeypatch.delenv('HSMIBOT_STREAM_HOST', raising=False)
    assert start_live_stream(camera, logger) is False
    camera.serve_stream.assert_not_called()
    monkeypatch.setenv('HSMIBOT_STREAM_HOST', '100.101.138.78')
    camera.serve_stream.return_value = ('100.101.138.78', 8081)
    assert start_live_stream(camera, logger) is True
    camera.serve_stream.side_effect = OSError('Address already in use')
    assert start_live_stream(camera, logger) is False
    logger.error.assert_called_once()


def test_effects_env_template_stream_address_passes_validation(camera_module, monkeypatch):
    template = Path(__file__).resolve().parents[4] / 'ops/mqtt/media-upload.env.example'
    values = dict(line.split('=', 1) for line in template.read_text().splitlines()
                  if line and not line.startswith('#'))
    monkeypatch.setenv('HSMIBOT_STREAM_HOST', values['HSMIBOT_STREAM_HOST'])
    monkeypatch.setenv('HSMIBOT_STREAM_PORT', values['HSMIBOT_STREAM_PORT'])
    # The template points at a private host file that only exists on the Pi; its presence is the
    # contract being checked, so the test supplies the secret the same way the file would.
    assert values['HSMIBOT_STREAM_KEY_FILE'].startswith('/run/secrets/')
    monkeypatch.setenv('HSMIBOT_STREAM_KEY', SECRET)
    camera_module.MjpegStreamServer.reset_mock()
    assert _stream_camera(camera_module).serve_stream() == (values['HSMIBOT_STREAM_HOST'], 8081)
