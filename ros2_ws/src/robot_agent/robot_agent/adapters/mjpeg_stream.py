"""Expose live ROS camera frames to tailnet clients via multipart MJPEG."""

from __future__ import annotations

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2


class MjpegStreamServer:
    """One TCP listener serving multiple viewers of an existing camera."""

    def __init__(self, camera, host, port=8081):
        """Configure listener without subscribing to another ROS image topic."""
        self._camera = camera
        self._host = host
        self._port = port
        self._server = None
        self._thread = None

    def start(self):
        """Bind and start the server, failing if port/IP is unavailable."""
        camera = self._camera

        class Handler(BaseHTTPRequestHandler):
            """Serve frames with bounded waits and no stale-frame loop."""

            def log_message(self, format, *args):
                """Avoid writing a log line for every HTTP connection."""

            def do_GET(self):
                """Return a health response or continuous JPEG frames."""
                if self.path == "/health":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/plain")
                    self.end_headers()
                    self.wfile.write(b"ok\n")
                    return
                if self.path != "/stream":
                    self.send_error(404)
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
                            message = camera._latest_message
                        frame = camera._bridge.imgmsg_to_cv2(
                            message, desired_encoding="bgr8"
                        )
                        if frame is None or frame.size == 0:
                            return
                        ok, image = cv2.imencode(
                            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75]
                        )
                        if not ok:
                            return
                        payload = image.tobytes()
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
