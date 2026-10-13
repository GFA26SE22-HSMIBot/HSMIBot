"""Receive validated, recent results from the independent Vision Worker."""

from __future__ import annotations

import json
import math
import threading
import time

from std_msgs.msg import String


class VisionResultAdapter:
    """Keep one newest validated vision result without queuing old frames."""

    TOPIC = "/robot_agent/vision/person_detections"

    def __init__(self, node, topic=TOPIC, clock=time.monotonic,
                 wall_clock=time.time):
        """Subscribe using the existing Robot Agent ROS executor."""
        self._condition = threading.Condition()
        self._clock = clock
        self._wall_clock = wall_clock
        self._latest = None
        self._latest_at = None
        self._closed = False
        self._topic = topic
        self._subscription = node.create_subscription(
            String, topic, self._on_result, 10
        )

    @staticmethod
    def _number(value, low=None, high=None):
        """Accept only finite real numbers within optional bounds."""
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return False
        if not math.isfinite(value):
            return False
        return ((low is None or value >= low)
                and (high is None or value <= high))

    def _on_result(self, message):
        """Reject malformed messages and old publisher timestamps."""
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict):
                return
            if data.get("status") not in ("SUCCEEDED", "FAILED"):
                return
            if data.get("model") not in (None, "yolo26n_ncnn"):
                return
            sent_ms = data.get("published_at_unix_ms")
            if not self._number(sent_ms, 0):
                return
            age = self._wall_clock() - sent_ms / 1000.0
            if age < -2 or age > 5:
                return
            if data["status"] == "FAILED":
                error = data.get("error")
                if not isinstance(error, str) or not error.strip():
                    return
                validated = {
                    "status": "FAILED", "error": error.strip(),
                    "published_at_unix_ms": sent_ms,
                }
            else:
                w, h = data.get("image_width"), data.get("image_height")
                latency = data.get("inference_ms")
                pipeline = data.get("pipeline_ms")
                count = data.get("person_count")
                detections = data.get("detections")
                if not (type(w) is int and w > 0 and type(h) is int
                        and h > 0 and self._number(latency, 0)
                        and self._number(pipeline, 0)
                        and type(count) is int and count >= 0
                        and isinstance(detections, list)
                        and len(detections) == count and count <= 100):
                    return
                clean = []
                for item in detections:
                    if not isinstance(item, dict):
                        return
                    score = item.get("confidence")
                    box = item.get("bbox")
                    if not (item.get("class") == "person"
                            and item.get("class_id") == 0
                            and self._number(score, 0, 1)
                            and isinstance(box, list) and len(box) == 4
                            and all(type(x) is int for x in box)):
                        return
                    x, y, bw, bh = box
                    if (x < 0 or y < 0 or bw <= 0 or bh <= 0
                            or x + bw > w or y + bh > h):
                        return
                    clean.append({
                        "class_id": 0, "class": "person",
                        "confidence": score, "bbox": list(box),
                    })
                validated = {
                    "status": "SUCCEEDED", "model": "yolo26n_ncnn",
                    "image_width": w, "image_height": h,
                    "inference_ms": latency, "pipeline_ms": pipeline,
                    "person_count": count, "detections": clean,
                    "published_at_unix_ms": sent_ms,
                    "source_topic": self._topic,
                }
                stamp = data.get("camera_stamp")
                if isinstance(stamp, dict) and type(stamp.get("sec")) is int \
                        and type(stamp.get("nanosec")) is int:
                    validated["camera_stamp"] = dict(stamp)
        except (ValueError, TypeError, KeyError, OverflowError):
            return
        with self._condition:
            if self._closed:
                return
            self._latest = validated
            self._latest_at = self._clock()
            self._condition.notify_all()

    def receive(self, timeout_seconds=5, max_age_seconds=1):
        """Return a fresh result or raise instead of returning stale data."""
        if not self._number(timeout_seconds, 0.01, 30):
            raise ValueError("timeout_seconds must be > 0 and <= 30")
        if not self._number(max_age_seconds, 0.01, 5):
            raise ValueError("max_age_seconds must be > 0 and <= 5")
        deadline = self._clock() + timeout_seconds
        with self._condition:
            while True:
                if self._closed:
                    raise RuntimeError("Vision result adapter is closed")
                if self._latest is not None:
                    age = self._clock() - self._latest_at
                    publisher_age = (
                        self._wall_clock()
                        - self._latest["published_at_unix_ms"] / 1000.0
                    )
                    if (0 <= age <= max_age_seconds
                            and -2 <= publisher_age <= max_age_seconds):
                        result = dict(self._latest)
                        if result["status"] == "FAILED":
                            raise RuntimeError(
                                "Vision Worker failed: " + result["error"]
                            )
                        return result
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise TimeoutError("No fresh vision result before timeout")
                self._condition.wait(remaining)

    def close(self):
        """Wake blocked consumers during Robot Agent shutdown."""
        with self._condition:
            self._closed = True
            self._condition.notify_all()
