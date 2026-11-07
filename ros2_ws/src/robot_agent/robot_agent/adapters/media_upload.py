"""Upload a captured file to the Backend gateway endpoint for a Backend-reserved media_id."""

from __future__ import annotations

import ipaddress
import hashlib
import json
import os
import time
import urllib.error
import urllib.request
import uuid
from pathlib import Path
from urllib.parse import urlsplit

TAILNET = ipaddress.ip_network("100.64.0.0/10")
MAX_BYTES = 26214400
RETRYABLE = {429, 500, 502, 503, 504}
MIME_EXTENSIONS = {"image/jpeg": "jpg", "video/mp4": "mp4", "video/webm": "webm"}
MAX_ID = 2**63 - 1


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, request, fp, code, message, headers, new_url):
        # Never forward the shared gateway credential to a redirect destination.
        return None


def capture_parameters(params):
    """Validate the exact Backend-reserved form before touching the camera."""
    if not isinstance(params, dict) or params.get("mode") not in ("SNAPSHOT", "VIDEO"):
        raise ValueError("CAPTURE_MEDIA needs mode SNAPSHOT|VIDEO")
    video = params["mode"] == "VIDEO"
    if set(params) != {"mode", "media_id"} | ({"duration_seconds"} if video else set()):
        raise ValueError("Invalid CAPTURE_MEDIA fields")
    if type(params["media_id"]) is not int or not 1 <= params["media_id"] <= MAX_ID:
        raise ValueError("media_id must be a positive 64-bit integer")
    if video and (type(params["duration_seconds"]) is not int or not 1 <= params["duration_seconds"] <= 15):
        raise ValueError("duration_seconds must be an integer from 1 to 15")
    return params


class MediaUploadError(RuntimeError):
    """The Backend did not store the file; the step must fail."""


def _transport_allowed(url):
    """HTTPS anywhere; plain HTTP only inside the WireGuard-encrypted tailnet or to loopback."""
    parts = urlsplit(url)
    if parts.scheme == "https":
        return bool(parts.hostname)
    if parts.scheme != "http" or not parts.hostname:
        return False
    if parts.hostname.endswith(".ts.net"):
        return True
    try:
        address = ipaddress.ip_address(parts.hostname)
    except ValueError:
        return False
    return address in TAILNET or address.is_loopback


class MediaUploader:
    """POST /api/gateway/robots/{robot_id}/media/{media_id}/upload with X-Robot-Gateway-Key."""

    def __init__(self, base_url, robot_id, key, timeout=None, attempts=3, opener=None, sleep=time.sleep,
                 clock=time.monotonic):
        parts = urlsplit(base_url or "")
        if (not _transport_allowed(base_url or "") or parts.path not in ("", "/") or parts.query
                or parts.fragment or parts.username is not None or parts.password is not None):
            raise ValueError("Media upload URL must be https:// or a tailnet http:// origin without a path")
        if type(robot_id) is not int or not 1 <= robot_id <= MAX_ID:
            raise ValueError("Backend robot id must be a positive integer")
        if not isinstance(key, str) or not key.strip() or any(c in key.strip() for c in "\r\n"):
            raise ValueError("Robot gateway key is missing")
        if type(attempts) is not int or not 1 <= attempts <= 3:
            raise ValueError("Upload attempts must be from 1 to 3")
        if timeout is not None and (type(timeout) not in (int, float) or not 0 < timeout <= 20):
            raise ValueError("Upload timeout must be positive and at most 20 seconds")
        self._origin = f"{parts.scheme}://{parts.netloc}"
        self._robot_id = robot_id
        self._key = key.strip()
        self._timeout = timeout
        self._attempts = attempts
        self._open = opener or urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoRedirect()).open
        self._sleep = sleep
        self._clock = clock

    @classmethod
    def from_env(cls, environ=None, **options):
        """None when uploads are not configured; ValueError when configured incorrectly."""
        environ = os.environ if environ is None else environ
        url = environ.get("HSMIBOT_MEDIA_UPLOAD_URL", "").strip()
        if not url:
            return None
        key = environ.get("HSMIBOT_ROBOT_GATEWAY_KEY")
        key_file = environ.get("HSMIBOT_ROBOT_GATEWAY_KEY_FILE")
        if not key and key_file:
            key = Path(key_file).read_text(encoding="utf-8")
        try:
            robot_id = int(environ.get("HSMIBOT_MEDIA_ROBOT_ID", ""))
        except ValueError:
            raise ValueError("HSMIBOT_MEDIA_ROBOT_ID must be the Backend robot id") from None
        return cls(url, robot_id, key, **options)

    def upload(self, media_id, file_path, mime_type, deadline=None):
        """Return {'upload_status': 'AVAILABLE'} once the Backend confirms storage; raise otherwise.

        ``deadline`` (monotonic seconds) caps every attempt and backoff, so several uploads share one budget.
        """
        if type(media_id) is not int or not 1 <= media_id <= MAX_ID:
            raise ValueError("media_id must be a positive integer")
        if mime_type not in MIME_EXTENSIONS:
            raise MediaUploadError("MEDIA_MIME_TYPE_INVALID")
        with Path(file_path).open("rb") as stream:
            data = stream.read(MAX_BYTES + 1)
        if not data or len(data) > MAX_BYTES:
            raise MediaUploadError("MEDIA_FILE_SIZE_INVALID")
        sha256 = hashlib.sha256(data).hexdigest()
        boundary = uuid.uuid4().hex
        extension = MIME_EXTENSIONS[mime_type]
        body = b"".join((
            f"--{boundary}\r\n".encode(),
            f'Content-Disposition: form-data; name="file"; filename="capture.{extension}"\r\n'.encode(),
            f"Content-Type: {mime_type}\r\n\r\n".encode(),
            data,
            f"\r\n--{boundary}--\r\n".encode(),
        ))
        url = f"{self._origin}/api/gateway/robots/{self._robot_id}/media/{media_id}/upload"
        # Worst case: snapshot 3*10+3=33 s; video 3*20+3=63 s. Camera and transit
        # fit in the shared Gateway/Backend bounds (45 s / requested video seconds + 75 s).
        timeout = min(self._timeout or 20.0, 10.0) if mime_type == "image/jpeg" else self._timeout or 20.0
        last = "MEDIA_UPLOAD_FAILED"
        for attempt in range(self._attempts):
            if attempt:
                self._sleep(2 ** (attempt - 1))
            attempt_timeout = timeout
            if deadline is not None:
                attempt_timeout = min(timeout, deadline - self._clock())
                if attempt_timeout < 1:
                    raise MediaUploadError("MEDIA_UPLOAD_DEADLINE")
            request = urllib.request.Request(url, data=body, method="POST", headers={
                "Content-Type": f"multipart/form-data; boundary={boundary}",
                "X-Robot-Gateway-Key": self._key,
                "Accept": "application/json",
            })
            try:
                with self._open(request, timeout=attempt_timeout) as response:
                    payload = json.loads(response.read(65536) or b"{}")
            except urllib.error.HTTPError as exc:
                last = f"MEDIA_UPLOAD_HTTP_{exc.code}"
                try:
                    error_payload = json.loads(exc.read(65536) or b"{}")
                    backend_code = error_payload.get("code") if isinstance(error_payload, dict) else None
                    if (isinstance(backend_code, str) and len(backend_code) <= 80 and backend_code.isascii()
                            and backend_code.replace("_", "").isalnum()):
                        last += f"_{backend_code}"
                except (OSError, ValueError):
                    pass
                exc.close()
                if exc.code in RETRYABLE:
                    continue
                raise MediaUploadError(last) from None
            except (urllib.error.URLError, OSError, ValueError):
                last = "MEDIA_UPLOAD_UNREACHABLE"
                continue
            uploaded = payload.get("data") if isinstance(payload, dict) else None
            if (not isinstance(uploaded, dict) or uploaded.get("uploadStatus") != "AVAILABLE"
                    or type(uploaded.get("id")) is not int or uploaded["id"] != media_id
                    or uploaded.get("mimeType") != mime_type or type(uploaded.get("fileSize")) is not int
                    or uploaded["fileSize"] != len(data)
                    or uploaded.get("sha256") != sha256):
                raise MediaUploadError("MEDIA_UPLOAD_NOT_AVAILABLE")
            return {"upload_status": "AVAILABLE"}
        raise MediaUploadError(last)
