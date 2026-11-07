"""Backend-reserved CAPTURE_MEDIA: capture, upload to the gateway endpoint, report a compact result."""

import http.server
import hashlib
import json
import threading
import urllib.error

import pytest

from robot_agent.adapters.media_upload import MediaUploader, MediaUploadError
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.execute_action import ExecuteActionStep


class Backend(http.server.BaseHTTPRequestHandler):
    """Loopback stand-in for POST /api/gateway/robots/{id}/media/{mediaId}/upload."""

    responses = []
    seen = []

    def do_POST(self):  # noqa: N802
        body = self.rfile.read(int(self.headers["Content-Length"]))
        Backend.seen.append((self.path, self.headers.get("X-Robot-Gateway-Key"),
                             self.headers.get("Content-Type"), body))
        file_data = body.split(b"\r\n\r\n", 1)[1].rsplit(b"\r\n--", 1)[0]
        metadata = {"id": int(self.path.split("/")[-2]), "uploadStatus": "AVAILABLE",
                    "mimeType": body.split(b"Content-Type: ", 1)[1].split(b"\r\n", 1)[0].decode(),
                    "fileSize": len(file_data), "sha256": hashlib.sha256(file_data).hexdigest()}
        code, payload = Backend.responses.pop(0) if Backend.responses else (200, {"data": metadata})
        data = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        if code == 302:
            self.send_header("Location", "/credentials-must-not-go-here")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


@pytest.fixture
def backend():
    Backend.responses, Backend.seen = [], []
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Backend)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield f"http://127.0.0.1:{server.server_address[1]}"
    server.shutdown()
    server.server_close()


def uploader(url, **kwargs):
    return MediaUploader(url, 9, "gateway-secret\n", sleep=lambda s: None, timeout=5, **kwargs)


def test_upload_posts_multipart_with_the_gateway_key(backend, tmp_path):
    photo = tmp_path / "x.jpg"
    photo.write_bytes(b"\xff\xd8jpeg-bytes\xff\xd9")
    assert uploader(backend).upload(41, photo, "image/jpeg") == {"upload_status": "AVAILABLE"}
    path, key, content_type, body = Backend.seen[0]
    assert path == "/api/gateway/robots/9/media/41/upload"
    assert key == "gateway-secret"
    assert content_type.startswith("multipart/form-data; boundary=")
    assert b'name="file"; filename="capture.jpg"' in body and b"Content-Type: image/jpeg" in body
    assert b"\xff\xd8jpeg-bytes\xff\xd9" in body


def test_retries_transient_failures_then_fails_closed(backend, tmp_path):
    clip = tmp_path / "x.webm"
    clip.write_bytes(b"webm")
    Backend.responses = [(502, {}), (503, {})]
    assert uploader(backend).upload(42, clip, "video/webm")["upload_status"] == "AVAILABLE"
    assert len(Backend.seen) == 3
    Backend.responses, Backend.seen = [(502, {})] * 3, []
    with pytest.raises(MediaUploadError, match="MEDIA_UPLOAD_HTTP_502"):
        uploader(backend).upload(42, clip, "video/webm")
    assert len(Backend.seen) == 3


def test_client_errors_and_unconfirmed_storage_are_not_retried(backend, tmp_path):
    photo = tmp_path / "x.jpg"
    photo.write_bytes(b"jpeg")
    Backend.responses = [(401, {"code": "GATEWAY_UNAUTHORIZED"})]
    with pytest.raises(MediaUploadError, match="MEDIA_UPLOAD_HTTP_401_GATEWAY_UNAUTHORIZED"):
        uploader(backend).upload(41, photo, "image/jpeg")
    Backend.responses = [(200, {"data": {"uploadStatus": "FAILED"}})]
    with pytest.raises(MediaUploadError, match="NOT_AVAILABLE"):
        uploader(backend).upload(41, photo, "image/jpeg")
    assert len(Backend.seen) == 2


def test_unreachable_backend_is_retried_and_reported():
    calls = []

    def refuse(request, timeout):
        calls.append(timeout)
        raise urllib.error.URLError("refused")

    with pytest.raises(MediaUploadError, match="UNREACHABLE"):
        MediaUploader("http://100.118.254.28:8080", 9, "k", opener=refuse, sleep=lambda s: None).upload(1, __file__, "image/jpeg")
    assert calls == [10.0, 10.0, 10.0]


def test_redirects_never_forward_the_gateway_credential(backend, tmp_path):
    photo = tmp_path / "x.jpg"
    photo.write_bytes(b"jpeg")
    Backend.responses = [(302, {})]
    with pytest.raises(MediaUploadError, match="HTTP_302"):
        uploader(backend).upload(41, photo, "image/jpeg")
    assert len(Backend.seen) == 1


@pytest.mark.parametrize("data", [[], None, {"id": 42, "uploadStatus": "AVAILABLE"},
                                {"id": True, "uploadStatus": "AVAILABLE"}])
def test_only_confirmation_for_the_reserved_media_is_accepted(backend, tmp_path, data):
    photo = tmp_path / "x.jpg"
    photo.write_bytes(b"jpeg")
    Backend.responses = [(200, {"data": data})]
    with pytest.raises(MediaUploadError, match="NOT_AVAILABLE"):
        uploader(backend).upload(41, photo, "image/jpeg")
    assert len(Backend.seen) == 1


def test_upload_rejects_a_backend_checksum_that_does_not_match_submitted_bytes(backend, tmp_path):
    photo = tmp_path / "x.jpg"
    photo.write_bytes(b"jpeg")
    Backend.responses = [(200, {"data": {"id": 41, "uploadStatus": "AVAILABLE",
                                        "mimeType": "image/jpeg", "fileSize": 4,
                                        "sha256": "0" * 64}})]
    with pytest.raises(MediaUploadError, match="NOT_AVAILABLE"):
        uploader(backend).upload(41, photo, "image/jpeg")


@pytest.mark.parametrize("mime, expected_timeout, budget", [("image/jpeg", 10, 45), ("video/webm", 20, 75)])
def test_large_files_do_not_expand_retries_past_the_step_budget(tmp_path, mime, expected_timeout, budget):
    calls, delays = [], []
    path = tmp_path / "large"
    path.write_bytes(b"x" * 4_000_000)

    def refuse(request, timeout):
        calls.append(timeout)
        raise urllib.error.URLError("timeout")

    with pytest.raises(MediaUploadError):
        MediaUploader("https://api.example.com", 9, "k", opener=refuse, sleep=delays.append).upload(1, path, mime)
    assert calls == [expected_timeout] * 3 and delays == [1, 2]
    assert sum(calls) + sum(delays) + 5 < budget


def test_only_https_or_tailnet_http_origins_are_accepted():
    for url in ("http://hsmibot-vps.tailefcec3.ts.net:8080", "https://api.example.com", "http://100.118.254.28:8080/"):
        MediaUploader(url, 9, "k")
    for url in ("http://203.0.113.5:8080", "http://example.com", "ftp://100.118.254.28", "https://x.ts.net/api",
                "https://x.ts.net?a=1", "https://name:password@api.example.com", ""):
        with pytest.raises(ValueError):
            MediaUploader(url, 9, "k")
    for robot_id, key in ((0, "k"), (True, "k"), ("9", "k"), (9, " ")):
        with pytest.raises(ValueError):
            MediaUploader("https://x.ts.net", robot_id, key)


def test_from_env_reads_the_key_file_and_is_off_without_a_url(tmp_path):
    assert MediaUploader.from_env({}) is None
    key = tmp_path / "key"
    key.write_text("s3cret\n")
    configured = MediaUploader.from_env({"HSMIBOT_MEDIA_UPLOAD_URL": "http://hsmibot-vps.tailefcec3.ts.net:8080",
                                         "HSMIBOT_MEDIA_ROBOT_ID": "9", "HSMIBOT_ROBOT_GATEWAY_KEY_FILE": str(key)})
    assert configured._key == "s3cret" and configured._robot_id == 9
    with pytest.raises(ValueError):
        MediaUploader.from_env({"HSMIBOT_MEDIA_UPLOAD_URL": "https://x.ts.net", "HSMIBOT_MEDIA_ROBOT_ID": "nine",
                                "HSMIBOT_ROBOT_GATEWAY_KEY": "k"})


class Camera:
    def __init__(self, tmp_path, mime_type="video/webm"):
        self.tmp_path, self.mime_type, self.calls = tmp_path, mime_type, []

    def snapshot(self, **kwargs):
        self.calls.append(("snapshot", kwargs))
        path = self.tmp_path / "snap.jpg"
        path.write_bytes(b"jpeg")
        return {"file_path": str(path), "size_bytes": 4, "width": 640, "height": 480}

    def record_video(self, **kwargs):
        self.calls.append(("video", kwargs))
        path = self.tmp_path / "clip.webm"
        path.write_bytes(b"webm-bytes")
        return {"file_path": str(path), "size_bytes": 10, "mime_type": self.mime_type, "duration_seconds": 4.93}


class Uploads:
    def __init__(self, fail=False):
        self.calls, self.fail = [], fail

    def upload(self, media_id, path, mime_type):
        self.calls.append((media_id, open(path, "rb").read(), mime_type))
        if self.fail:
            raise MediaUploadError("MEDIA_UPLOAD_HTTP_502")
        return {"upload_status": "AVAILABLE"}


def run(step, params):
    return step.execute(StepRequest("step-3", "EXECUTE_ACTION", "CAPTURE_MEDIA", params), WorkflowContext("mission-2"))


def test_snapshot_is_uploaded_to_the_reserved_media_and_the_local_copy_removed(tmp_path):
    camera, uploads = Camera(tmp_path), Uploads()
    result = run(ExecuteActionStep(camera, uploader=uploads), {"mode": "SNAPSHOT", "media_id": 41})
    assert result.status == StepStatus.SUCCEEDED
    assert result.output == {"action": "CAPTURE_MEDIA", "mode": "SNAPSHOT", "media_id": 41, "mime_type": "image/jpeg",
                             "size_bytes": 4, "duration_seconds": None, "upload_status": "AVAILABLE"}
    assert uploads.calls == [(41, b"jpeg", "image/jpeg")]
    assert not (tmp_path / "snap.jpg").exists()


def test_video_uses_the_encoder_mime_type_and_duration(tmp_path):
    camera, uploads = Camera(tmp_path), Uploads()
    result = run(ExecuteActionStep(camera, uploader=uploads), {"mode": "VIDEO", "media_id": 42, "duration_seconds": 5})
    assert result.status == StepStatus.SUCCEEDED
    assert (result.output["mime_type"], result.output["duration_seconds"]) == ("video/webm", 4.93)
    assert camera.calls == [("video", {"workflow_id": "mission-2", "step_id": "step-3", "duration_seconds": 5})]


def test_failed_upload_fails_the_step_and_still_removes_the_file(tmp_path):
    result = run(ExecuteActionStep(Camera(tmp_path), uploader=Uploads(fail=True)), {"mode": "SNAPSHOT", "media_id": 41})
    assert result.status == StepStatus.FAILED and "MEDIA_UPLOAD_HTTP_502" in result.error
    assert not (tmp_path / "snap.jpg").exists()


def test_invalid_or_unconfigured_requests_never_touch_the_camera(tmp_path):
    camera = Camera(tmp_path)
    for params in ({"mode": "STREAM", "media_id": 1}, {"mode": "SNAPSHOT", "media_id": 0},
                   {"mode": "SNAPSHOT", "media_id": 1, "duration_seconds": 3}, {"mode": "VIDEO", "media_id": 1},
                   {"mode": "VIDEO", "media_id": 1, "duration_seconds": 16},
                   {"mode": "SNAPSHOT", "media_id": 1, "storage_required": True}):
        assert run(ExecuteActionStep(camera, uploader=Uploads()), params).status == StepStatus.FAILED
    result = run(ExecuteActionStep(camera), {"mode": "SNAPSHOT", "media_id": 1})
    assert result.status == StepStatus.FAILED and "MEDIA_UPLOAD_NOT_CONFIGURED" in result.error
    assert camera.calls == []
