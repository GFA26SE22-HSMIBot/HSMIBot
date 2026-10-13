"""Receive fresh ROS RGB frames and persist snapshots safely."""

from __future__ import annotations

import os
import re
import tempfile
import threading
import time
from pathlib import Path

import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


class RosCameraAdapter:
    """Bridge an existing ROS node subscription to blocking worker calls."""

    def __init__(self, node, topic="/aurora/rgb/image_raw", storage_dir=None):
        """Subscribe without creating another ROS executor or agent node."""
        self._bridge = CvBridge()
        self._condition = threading.Condition()
        self._latest_message = None
        self._sequence = 0
        self._closed = False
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
            self._condition.notify_all()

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

    def close(self):
        """Wake blocked capture requests during agent shutdown."""
        with self._condition:
            self._closed = True
            self._condition.notify_all()
