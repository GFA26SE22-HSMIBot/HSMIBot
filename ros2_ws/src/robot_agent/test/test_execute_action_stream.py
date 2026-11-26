"""Test STREAM validation and actual MJPEG HTTP endpoints."""

import concurrent.futures
import threading
import time
import urllib.error
import urllib.request
from types import SimpleNamespace

import cv2
import numpy as np

from robot_agent.adapters.mjpeg_stream import (
    SECRET_HEADER,
    MjpegStreamServer,
    stream_jpeg_quality,
)
from robot_agent.steps.execute_action import ExecuteActionStep

SECRET = "camera-shared-secret-32-characters"


def test_stream_jpeg_quality_env(monkeypatch):
    monkeypatch.delenv("HSMIBOT_STREAM_JPEG_QUALITY", raising=False)
    assert stream_jpeg_quality() == 85
    monkeypatch.setenv("HSMIBOT_STREAM_JPEG_QUALITY", "75")
    assert stream_jpeg_quality() == 75
    monkeypatch.setenv("HSMIBOT_STREAM_JPEG_QUALITY", "85")
    assert stream_jpeg_quality() == 85


def serve(camera):
    """Start an authenticated local MJPEG listener on an ephemeral port."""
    server = MjpegStreamServer(camera, "127.0.0.1", SECRET, 0)
    server.start()
    return server, server._server.server_address[1]


def get(port, path, secret=SECRET, timeout=3):
    """Open an authenticated request against the local listener."""
    request = urllib.request.Request(f"http://127.0.0.1:{port}{path}")
    if secret is not None:
        request.add_header(SECRET_HEADER, secret)
    return urllib.request.urlopen(request, timeout=timeout)


def push(camera):
    """Publish one synthetic frame to every waiting viewer."""
    with camera._condition:
        camera._latest_message = np.zeros((24, 32, 3), dtype=np.uint8)
        camera._sequence += 1
        camera._latest_jpeg = None
        camera._jpeg_sequence = -1
        camera._condition.notify_all()


class Camera:
    """Minimal fake camera for stream unit tests."""

    def __init__(self):
        self._condition = threading.Condition()
        self._sequence = 0
        self._closed = False
        self._latest_message = None
        self._latest_jpeg = None
        self._jpeg_sequence = -1
        self._frame_width = 0
        self._frame_height = 0
        self._bridge = SimpleNamespace(imgmsg_to_cv2=lambda msg, **kw: msg)

    def shared_stream_jpeg(self, quality=75):
        """Match RosCameraAdapter: encode once per sequence for concurrent viewers."""
        with self._condition:
            if self._closed or self._latest_message is None:
                return None
            if self._latest_jpeg is not None and self._jpeg_sequence == self._sequence:
                return self._latest_jpeg
            message = self._latest_message
            sequence = self._sequence
        frame = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        if frame is None or getattr(frame, "size", 0) == 0:
            return None
        height, width = int(frame.shape[0]), int(frame.shape[1])
        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            return None
        payload = encoded.tobytes()
        with self._condition:
            if self._sequence == sequence:
                self._latest_jpeg = payload
                self._jpeg_sequence = sequence
                self._frame_width = width
                self._frame_height = height
                return self._latest_jpeg
        return payload

    def stream_frame_size(self):
        with self._condition:
            return int(self._frame_width), int(self._frame_height)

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
    server, port = serve(camera)
    try:
        with get(port, "/health", timeout=2) as response:
            body = response.read().decode()
            assert '"status":"ok"' in body
            assert '"frameWidth"' in body
            assert '"frameHeight"' in body
        with get(port, "/stream") as response:
            time.sleep(0.05)
            push(camera)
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
    server, port = serve(camera)
    try:
        try:
            get(port, "/missing", timeout=2)
            assert False, "Unexpected HTTP success"
        except urllib.error.HTTPError as exc:
            assert exc.code == 404
    finally:
        server.stop()


def test_listener_opened_before_any_frame_serves_no_stale_image():
    """A startup listener with no camera frames closes the stream without a JPEG."""
    camera = Camera()
    server, port = serve(camera)
    try:
        with get(port, "/stream", timeout=6) as response:
            assert response.headers["Content-Type"].startswith("multipart/x-mixed-replace")
            assert b"\xff\xd8" not in response.read()
    finally:
        server.stop()


def test_server_refuses_to_open_without_a_shared_secret():
    """Construction fails closed, so no code path can expose an unauthenticated listener."""
    for secret in (None, "", "   ", 12345):
        try:
            MjpegStreamServer(Camera(), "127.0.0.1", secret, 0)
            assert False, f"Unexpected acceptance of {secret!r}"
        except ValueError:
            pass


def test_both_endpoints_reject_a_missing_or_wrong_secret():
    """/stream and /health answer 401 unless the exact shared secret is presented."""
    camera = Camera()
    server, port = serve(camera)
    try:
        for path in ("/health", "/stream"):
            for secret in (None, "", "wrong-secret", SECRET + "x", SECRET.upper()):
                try:
                    get(port, path, secret=secret, timeout=2)
                    assert False, f"Unexpected HTTP success for {path} with {secret!r}"
                except urllib.error.HTTPError as exc:
                    assert exc.code == 401, (path, secret, exc.code)
                    assert SECRET.encode() not in exc.read()
        with get(port, "/health", timeout=2) as response:
            body = response.read().decode()
            assert '"status":"ok"' in body
    finally:
        server.stop()


def test_concurrent_viewers_each_receive_frames_and_cleanup_leaves_no_threads():
    """Two authenticated viewers share the one camera subscription; closing them frees the threads."""
    camera = Camera()
    server, port = serve(camera)
    before = threading.active_count()
    try:
        with get(port, "/stream") as first, get(port, "/stream") as second:
            time.sleep(0.05)
            for _ in range(3):
                push(camera)
                time.sleep(0.02)
            with concurrent.futures.ThreadPoolExecutor(2) as pool:
                payloads = list(pool.map(lambda r: r.read(512), (first, second)))
            for payload in payloads:
                assert b"image/jpeg" in payload and b"\xff\xd8" in payload
    finally:
        with camera._condition:
            camera._closed = True
            camera._condition.notify_all()
        server.stop()
    deadline = time.monotonic() + 5
    while threading.active_count() > before and time.monotonic() < deadline:
        time.sleep(0.05)
    assert threading.active_count() <= before
