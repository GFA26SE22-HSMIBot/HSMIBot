"""Receive fresh ROS RGB frames and persist snapshots safely."""

from __future__ import annotations

import ipaddress
import math
import os
import re
import tempfile
import threading
import time
from pathlib import Path

import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from robot_agent.adapters.mjpeg_stream import MjpegStreamServer


class RosCameraAdapter:
    """Bridge an existing ROS node subscription to blocking worker calls."""

    def __init__(self, node, topic="/aurora/rgb/image_raw", storage_dir=None):
        """Subscribe without creating another ROS executor or agent node."""
        self._bridge = CvBridge()
        self._condition = threading.Condition()
        self._latest_message = None
        self._sequence = 0
        self._closed = False
        self._stream_server = None
        # Shared JPEG for all MJPEG viewers of the same sequence (encode once).
        self._latest_jpeg = None
        self._jpeg_sequence = -1
        # Source frame size as published by Aurora (no MJPEG downscale on this path).
        self._frame_width = 0
        self._frame_height = 0
        self._topic = topic
        self._storage_dir = Path(
            storage_dir or os.environ.get(
                "HSMIBOT_MEDIA_DIR", "/home/ubuntu/ros2_ws/media"
            )
        )
        self._subscription = node.create_subscription(
            Image, topic, self._on_image, 10
        )

    def _on_image(self, message):
        """Remember the latest frame without expensive callback processing."""
        with self._condition:
            if self._closed:
                return
            self._latest_message = message
            self._sequence += 1
            self._latest_jpeg = None
            self._jpeg_sequence = -1
            self._condition.notify_all()

    def shared_stream_jpeg(self, quality=75):
        """JPEG bytes for the current frame, encoded once and reused by every MJPEG client."""
        with self._condition:
            if self._closed or self._latest_message is None:
                return None
            if self._latest_jpeg is not None and self._jpeg_sequence == self._sequence:
                return self._latest_jpeg
            message = self._latest_message
            sequence = self._sequence
        frame = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        if frame is None or frame.size == 0:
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
        """Return (width, height) of the last encoded stream frame, or (0, 0)."""
        with self._condition:
            return int(self._frame_width), int(self._frame_height)

    def fresh_jpeg(self, after_sequence=None, timeout_seconds=2.0, quality=90):
        """A full-resolution JPEG of a frame newer than ``after_sequence`` (any new frame if None).

        Returns bytes in memory plus the frame sequence; nothing is written to disk.
        """
        if timeout_seconds <= 0:
            raise ValueError("Camera timeout must be positive")
        with self._condition:
            starting = self._sequence if after_sequence is None else after_sequence
            deadline = time.monotonic() + timeout_seconds
            while self._sequence == starting and not self._closed:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Camera RGB frame timeout")
                self._condition.wait(remaining)
            if self._closed:
                raise RuntimeError("Camera adapter is closed")
            message, sequence = self._latest_message, self._sequence
        frame = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        if frame is None or frame.size == 0:
            raise RuntimeError("Camera returned an empty frame")
        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            raise RuntimeError("JPEG encoding failed")
        return {"jpeg": encoded.tobytes(), "width": int(frame.shape[1]),
                "height": int(frame.shape[0]), "sequence": sequence}

    def snapshot(self, workflow_id, step_id, timeout_seconds=5.0):
        """Wait for a new RGB message and save a verified JPEG atomically."""
        if timeout_seconds <= 0:
            raise ValueError("Camera timeout must be positive")
        with self._condition:
            starting_sequence = self._sequence
            deadline = time.monotonic() + timeout_seconds
            while self._sequence == starting_sequence and not self._closed:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Camera RGB frame timeout")
                self._condition.wait(remaining)
            if self._closed:
                raise RuntimeError("Camera adapter is closed")
            message = self._latest_message

        frame = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        if frame is None or frame.size == 0:
            raise RuntimeError("Camera returned an empty frame")
        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise RuntimeError("JPEG encoding failed")

        # Restrict names and use unpredictable filenames to avoid collisions.
        def safe_part(value):
            return re.sub(r"[^A-Za-z0-9_-]", "_", str(value))[:50]

        self._storage_dir.mkdir(parents=True, exist_ok=True)
        prefix = f"{safe_part(workflow_id)}_{safe_part(step_id)}_"
        file_descriptor, file_path = tempfile.mkstemp(
            prefix=prefix, suffix=".jpg", dir=str(self._storage_dir)
        )
        try:
            with os.fdopen(file_descriptor, "wb") as stream:
                stream.write(encoded.tobytes())
                stream.flush()
                os.fsync(stream.fileno())
            if os.path.getsize(file_path) == 0:
                raise RuntimeError("Snapshot file is empty")
        except Exception:
            try:
                os.unlink(file_path)
            except OSError:
                pass
            raise
        return {
            "file_path": file_path,
            "media_id": Path(file_path).stem,
            "width": int(frame.shape[1]),
            "height": int(frame.shape[0]),
            "size_bytes": os.path.getsize(file_path),
            "encoding": "jpeg",
            "topic": self._topic,
        }

    def record_video(self, workflow_id, step_id, duration_seconds,
                     timeout_seconds=3.0, fps=15.0):
        """Write fresh camera frames to browser-playable MP4/WebM, cleaning failures."""
        if isinstance(duration_seconds, bool) or not isinstance(
            duration_seconds, (int, float)
        ) or not 0 < duration_seconds <= 60:
            raise ValueError("duration_seconds must be > 0 and <= 60")
        if timeout_seconds <= 0 or fps <= 0:
            raise ValueError("Camera timing settings must be positive")

        def safe_part(value):
            return re.sub(r"[^A-Za-z0-9_-]", "_", str(value))[:50]

        self._storage_dir.mkdir(parents=True, exist_ok=True)
        prefix = f"{safe_part(workflow_id)}_{safe_part(step_id)}_"
        file_path = None
        codec = mime_type = None
        writer = None
        frames = 0
        width = height = None
        started = None
        deadline = time.monotonic() + timeout_seconds

        try:
            with self._condition:
                last_sequence = self._sequence

            while True:
                with self._condition:
                    while self._sequence == last_sequence and not self._closed:
                        remaining = deadline - time.monotonic()
                        if remaining <= 0:
                            raise TimeoutError("Camera RGB frame timeout during VIDEO")
                        self._condition.wait(remaining)
                    if self._closed:
                        raise RuntimeError("Camera adapter is closed")
                    last_sequence = self._sequence
                    message = self._latest_message

                now = time.monotonic()
                deadline = now + timeout_seconds
                frame = self._bridge.imgmsg_to_cv2(
                    message, desired_encoding="bgr8"
                )
                if frame is None or frame.size == 0:
                    raise RuntimeError("Camera returned an empty VIDEO frame")

                if writer is None:
                    height, width = map(int, frame.shape[:2])
                    writer, file_path, codec, mime_type = self._open_writer(
                        prefix, fps, width, height
                    )
                    started = now
                elif frame.shape[0] != height or frame.shape[1] != width:
                    raise RuntimeError("Camera resolution changed during VIDEO")

                if now - started >= duration_seconds:
                    break
                # Camera publishers can run faster than the encoder's declared FPS.
                # Dropping those extra frames preserves the requested playback duration.
                if now - started < frames / fps:
                    continue

                writer.write(frame)
                frames += 1
                if os.path.getsize(file_path) > 26214400:
                    raise RuntimeError("VIDEO exceeds the 25 MiB upload limit")

            writer.release()
            writer = None
            if frames < 2:
                raise RuntimeError("VIDEO capture produced too few frames")
            if not os.path.isfile(file_path) or not 0 < os.path.getsize(file_path) <= 26214400:
                raise RuntimeError("VIDEO file is missing, empty or exceeds 25 MiB")

            capture = cv2.VideoCapture(file_path)
            try:
                if not capture.isOpened():
                    raise RuntimeError("Recorded VIDEO cannot be opened")
                ok, decoded_frame = capture.read()
                count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
                encoded_fps = float(capture.get(cv2.CAP_PROP_FPS))
                if ok and (count < 2 or count > frames + 1):
                    # WebM often reports no frame count; count decodable frames instead.
                    count = 1
                    while count <= frames + 10 and capture.read()[0]:
                        count += 1
                if not ok or decoded_frame is None or count < 2:
                    raise RuntimeError("Recorded VIDEO is not decodable")
                if not math.isfinite(encoded_fps) or encoded_fps <= 0 or encoded_fps > 1000:
                    encoded_fps = fps
            finally:
                capture.release()

            encoded_duration = count / encoded_fps if encoded_fps > 0 else 0
            if abs(encoded_duration - duration_seconds) > max(
                0.5, duration_seconds * 0.2
            ):
                raise RuntimeError(
                    "Recorded VIDEO duration differs from requested duration"
                )

            return {
                "file_path": file_path,
                "media_id": Path(file_path).stem,
                "width": width,
                "height": height,
                "size_bytes": os.path.getsize(file_path),
                "encoding": codec,
                "container": "webm" if mime_type == "video/webm" else "mp4",
                "mime_type": mime_type,
                "topic": self._topic,
                "frames": count,
                "fps": encoded_fps,
                "duration_seconds": encoded_duration,
                "requested_duration_seconds": duration_seconds,
            }
        except Exception:
            if writer is not None:
                writer.release()
            if file_path is not None:
                try:
                    os.unlink(file_path)
                except OSError:
                    pass
            raise

    # MPEG-4 Part 2 (mp4v) is deliberately excluded: browsers cannot play it.
    VIDEO_CODECS = (("avc1", ".mp4", "video/mp4"), ("VP80", ".webm", "video/webm"))

    def _open_writer(self, prefix, fps, width, height):
        """Open the first VideoWriter this OpenCV build supports; returns writer, path, codec, MIME."""
        for codec, suffix, mime_type in self.VIDEO_CODECS:
            descriptor, file_path = tempfile.mkstemp(
                prefix=prefix, suffix=suffix, dir=str(self._storage_dir)
            )
            os.close(descriptor)
            writer = None
            try:
                writer = cv2.VideoWriter(
                    file_path, cv2.VideoWriter_fourcc(*codec), fps, (width, height)
                )
                if writer.isOpened():
                    return writer, file_path, codec, mime_type
            except cv2.error:
                pass
            if writer is not None:
                writer.release()
            try:
                os.unlink(file_path)
            except OSError:
                pass
        raise RuntimeError("No browser-playable video encoder available (avc1, VP80)")

    #: Matches the Backend's app.robot.camera.shared-secret minimum, so one value fits both sides.
    MIN_STREAM_SECRET_LENGTH = 16

    @classmethod
    def _stream_secret(cls):
        """The shared secret every /stream and /health request must present.

        Streaming is opt-in, but once enabled it fails closed: a missing, unreadable or too short
        secret raises instead of opening an unauthenticated listener. The value is never logged.
        """
        secret = os.environ.get("HSMIBOT_STREAM_KEY", "")
        if not secret.strip():
            key_file = os.environ.get("HSMIBOT_STREAM_KEY_FILE", "").strip()
            secret = Path(key_file).read_text(encoding="utf-8") if key_file else ""
        secret = secret.strip()
        if len(secret) < cls.MIN_STREAM_SECRET_LENGTH:
            raise RuntimeError(
                "Live camera stream needs HSMIBOT_STREAM_KEY or HSMIBOT_STREAM_KEY_FILE with at "
                f"least {cls.MIN_STREAM_SECRET_LENGTH} characters"
            )
        return secret

    @staticmethod
    def _stream_address():
        host = os.environ.get("HSMIBOT_STREAM_HOST", "").strip()
        if not host:
            raise RuntimeError("Set HSMIBOT_STREAM_HOST to the Pi Tailscale IPv4")
        address = ipaddress.ip_address(host)
        if address not in ipaddress.ip_network("100.64.0.0/10"):
            raise ValueError("HSMIBOT_STREAM_HOST must be a Tailscale IPv4")
        port = int(os.environ.get("HSMIBOT_STREAM_PORT", "8081"))
        if not 1024 <= port <= 65535:
            raise ValueError("HSMIBOT_STREAM_PORT must be 1024..65535")
        return host, port

    def serve_stream(self):
        """Open the tailnet-only MJPEG listener without waiting for a frame.

        Every /stream and /health request must carry the X-Robot-Camera-Key shared secret, so a
        missing or too short secret refuses to open the listener. Viewers wait for frames; with
        none for 3 s the connection closes, so a stopped camera never serves a stale image.
        Returns the bound (host, port).
        """
        host, port = self._stream_address()
        secret = self._stream_secret()
        return self.serve_stream_at(host, secret, port)

    def serve_stream_at(self, host, secret, port):
        """Start an authenticated listener for this adapter's existing ROS topic."""
        with self._condition:
            if self._closed:
                raise RuntimeError("Camera adapter is closed")
        if self._stream_server is None:
            server = MjpegStreamServer(self, host, secret, port)
            try:
                server.start()
            except Exception:
                server.stop()
                raise
            self._stream_server = server
        return host, port

    def start_stream(self, timeout_seconds=5.0):
        """Start a tailnet-only MJPEG server after receiving a fresh frame."""
        host, port = self._stream_address()
        self._stream_secret()  # fail closed on bad auth config before waiting for a frame
        with self._condition:
            if self._closed:
                raise RuntimeError("Camera adapter is closed")
            sequence = self._sequence
            deadline = time.monotonic() + timeout_seconds
            while self._sequence == sequence and not self._closed:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Camera RGB frame timeout before STREAM")
                self._condition.wait(remaining)
            if self._closed:
                raise RuntimeError("Camera adapter is closed")
            message = self._latest_message
        frame = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        if frame is None or frame.size == 0:
            raise RuntimeError("Camera returned an empty STREAM frame")
        self.serve_stream()
        return {
            "stream_url": f"http://{host}:{port}/stream",
            "protocol": "MJPEG",
            "topic": self._topic,
            "width": int(frame.shape[1]),
            "height": int(frame.shape[0]),
        }

    def close(self):
        """Wake capture requests and stop the streaming HTTP listener."""
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        if self._stream_server is not None:
            self._stream_server.stop()
            self._stream_server = None
