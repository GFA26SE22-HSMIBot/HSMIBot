"""Expose live ROS camera frames to tailnet clients via multipart MJPEG."""

from __future__ import annotations

import hmac
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


SECRET_HEADER = "X-Robot-Camera-Key"
ENDPOINTS = ("/health", "/stream")


def stream_jpeg_quality(default: int = 85) -> int:
    """Livestream JPEG quality from HSMIBOT_STREAM_JPEG_QUALITY (production default 85)."""
    raw = os.environ.get("HSMIBOT_STREAM_JPEG_QUALITY", "").strip()
    if not raw:
        return default
    try:
        value = int(raw)
    except ValueError as exc:
        raise ValueError("HSMIBOT_STREAM_JPEG_QUALITY must be an integer 50..95") from exc
    if not 50 <= value <= 95:
        raise ValueError("HSMIBOT_STREAM_JPEG_QUALITY must be 50..95")
    return value


class MjpegStreamServer:
    """One TCP listener serving multiple viewers of an existing camera.

    Every request to ``/stream`` and ``/health`` must present ``SECRET_HEADER`` with the shared
    secret; the secret is required at construction so a listener can never open unauthenticated.
    """

    def __init__(self, camera, host, secret, port=8081, jpeg_quality=None):
        """Configure listener without subscribing to another ROS image topic."""
        if not isinstance(secret, str) or not secret.strip():
            raise ValueError("MJPEG stream requires a non-empty shared secret")
        self._camera = camera
        self._host = host
        self._port = port
        # Bytes once, so request handling only does a constant-time compare.
        self._secret = secret.strip().encode("utf-8")
        self._jpeg_quality = int(jpeg_quality) if jpeg_quality is not None else stream_jpeg_quality()
        self._server = None
        self._thread = None

    def start(self):
        """Bind and start the server, failing if port/IP is unavailable."""
        camera = self._camera
        secret = self._secret
        jpeg_quality = self._jpeg_quality

        class Handler(BaseHTTPRequestHandler):
            """Serve frames with bounded waits and no stale-frame loop."""

            def log_message(self, format, *args):
                """Avoid writing a log line for every HTTP connection."""

            def authorized(self):
                """Constant-time check of the shared secret; the value is never logged or returned."""
                presented = self.headers.get(SECRET_HEADER) or ""
                return hmac.compare_digest(presented.strip().encode("utf-8", "replace"), secret)

            def do_GET(self):
                """Return a health response or continuous JPEG frames."""
                if self.path not in ENDPOINTS:
                    self.send_error(404)
                    return
                if not self.authorized():
                    # No hint about the expected value, and no body that echoes the request.
                    self.send_error(401, "Unauthorized")
                    return
                if self.path == "/health":
                    width = height = 0
                    try:
                        if hasattr(camera, "stream_frame_size"):
                            width, height = camera.stream_frame_size()
                    except Exception:
                        width = height = 0
                    body = (
                        f'{{"status":"ok","frameWidth":{int(width)},'
                        f'"frameHeight":{int(height)},"jpegQuality":{int(jpeg_quality)}}}\n'
                    ).encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.end_headers()
                    self.wfile.write(body)
                    return
                self.send_response(200)
                self.send_header(
                    "Content-Type", "multipart/x-mixed-replace; boundary=frame"
                )
                self.send_header("Cache-Control", "no-store, no-cache")
                self.end_headers()
                with camera._condition:
                    last_sequence = camera._sequence
                try:
                    while True:
                        with camera._condition:
                            deadline = time.monotonic() + 3.0
                            while (camera._sequence == last_sequence
                                   and not camera._closed):
                                remaining = deadline - time.monotonic()
                                if remaining <= 0:
                                    return
                                camera._condition.wait(remaining)
                            if camera._closed:
                                return
                            last_sequence = camera._sequence
                        # Encode once per sequence and share across concurrent viewers.
                        payload = camera.shared_stream_jpeg(quality=jpeg_quality)
                        if not payload:
                            return
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(payload)}\r\n\r\n".encode()
                            + payload + b"\r\n"
                        )
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

        self._server = ThreadingHTTPServer((self._host, self._port), Handler)
        self._server.daemon_threads = True
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            name="hsmibot-mjpeg-http",
            daemon=True,
        )
        self._thread.start()

    def stop(self):
        """Stop accepting new clients and release the listening socket."""
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None
