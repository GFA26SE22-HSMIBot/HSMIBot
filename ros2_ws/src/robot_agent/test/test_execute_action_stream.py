"""Test STREAM validation and actual MJPEG HTTP endpoints."""

import threading
import time
import urllib.error
import urllib.request
from types import SimpleNamespace

import numpy as np

from robot_agent.adapters.mjpeg_stream import MjpegStreamServer
from robot_agent.steps.execute_action import ExecuteActionStep


class Camera:
    """Minimal fake camera for stream unit tests."""

    def __init__(self):
        self._condition = threading.Condition()
        self._sequence = 0
        self._closed = False
        self._latest_message = None
        self._bridge = SimpleNamespace(imgmsg_to_cv2=lambda msg, **kw: msg)

    def start_stream(self):
        """Return a synthetic stream endpoint."""
        return {"stream_url": "http://100.101.138.78:8081/stream"}


def result(params):
    """Execute a STREAM action with a fake camera."""
    request = SimpleNamespace(
        step_id="test-stream", action="CAPTURE_MEDIA", params=params
    )
    context = SimpleNamespace(workflow_id="test-workflow")
    return ExecuteActionStep(Camera()).execute(request, context)


def test_stream_action_success():
    """Accept a supported STREAM action."""
    result_obj = result({"mode": "STREAM"})
    assert result_obj.status.value == "SUCCEEDED"
    assert result_obj.output["stream_url"].endswith("/stream")


def test_stream_rejects_storage():
    """Do not claim STREAM stores a media recording."""
    result_obj = result({"mode": "STREAM", "storage_required": True})
    assert result_obj.status.value == "FAILED"


def test_http_stream_reads_real_jpeg():
    """Serve a decodable JPEG to a real local HTTP client."""
    camera = Camera()
    server = MjpegStreamServer(camera, "127.0.0.1", 0)
    server.start()
    port = server._server.server_address[1]
    try:
        with urllib.request.urlopen(
            f"http://127.0.0.1:{port}/health", timeout=2
        ) as response:
            assert response.read() == b"ok\n"
        with urllib.request.urlopen(
            f"http://127.0.0.1:{port}/stream", timeout=3
        ) as response:
            time.sleep(0.05)
            with camera._condition:
                camera._latest_message = np.zeros((24, 32, 3), dtype=np.uint8)
                camera._sequence += 1
                camera._condition.notify_all()
            payload = response.read(512)
            assert b"image/jpeg" in payload
            assert b"\xff\xd8" in payload
    finally:
        with camera._condition:
            camera._closed = True
            camera._condition.notify_all()
        server.stop()


def test_http_unknown_path_returns_404():
    """Avoid exposing unknown HTTP endpoints."""
    camera = Camera()
    server = MjpegStreamServer(camera, "127.0.0.1", 0)
    server.start()
    port = server._server.server_address[1]
    try:
        try:
            urllib.request.urlopen(f"http://127.0.0.1:{port}/missing", timeout=2)
            assert False, "Unexpected HTTP success"
        except urllib.error.HTTPError as exc:
            assert exc.code == 404
    finally:
        server.stop()


def test_listener_opened_before_any_frame_serves_no_stale_image():
    """A startup listener with no camera frames closes the stream without a JPEG."""
    camera = Camera()
    server = MjpegStreamServer(camera, "127.0.0.1", 0)
    server.start()
    port = server._server.server_address[1]
    try:
        with urllib.request.urlopen(
            f"http://127.0.0.1:{port}/stream", timeout=6
        ) as response:
            assert response.headers["Content-Type"].startswith("multipart/x-mixed-replace")
            assert b"\xff\xd8" not in response.read()
    finally:
        server.stop()
