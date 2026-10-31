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
                 wall_clock=time.time, model="yolo26n_ncnn",
                 detection_class="person", count_field="person_count"):
        """Subscribe using the existing Robot Agent ROS executor."""
        self._condition = threading.Condition()
        self._clock = clock
        self._wall_clock = wall_clock
        self._latest = None
        self._latest_at = None
        self._sequence = 0
        self._closed = False
        self._topic = topic
        self._model = model
        self._detection_class = detection_class
        self._count_field = count_field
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
            if data.get("model") not in (None, self._model):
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
                count = data.get(self._count_field)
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
                    if not (item.get("class") == self._detection_class
                            and item.get("class_id") == 0
                            and self._number(score, 0, 1)
                            and isinstance(box, list) and len(box) == 4
                            and all(type(x) is int for x in box)):
                        return
                    x, y, bw, bh = box
                    if (x < 0 or y < 0 or bw <= 0 or bh <= 0
                            or x + bw > w or y + bh > h):
                        return
                    face = {
                        "class_id": 0, "class": self._detection_class,
                        "confidence": score, "bbox": list(box),
                    }
                    if self._detection_class == "face":
                        points = item.get("landmarks")
                        if not (isinstance(points, list)
                                and len(points) == 5):
                            return
                        for point in points:
                            if not (isinstance(point, list)
                                    and len(point) == 2
                                    and self._number(point[0], 0, w)
                                    and self._number(point[1], 0, h)):
                                return
                        face["landmarks"] = [list(p) for p in points]
                    clean.append(face)
                validated = {
                    "status": "SUCCEEDED", "model": self._model,
                    "image_width": w, "image_height": h,
                    "inference_ms": latency, "pipeline_ms": pipeline,
                    self._count_field: count, "detections": clean,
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
            self._sequence += 1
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

    def wait_until(self, predicate, timeout_seconds=5, max_age_seconds=1):
        """First fresh result satisfying ``predicate`` within the timeout.

        At the deadline the newest fresh result is returned even if it does not match; with no
        fresh result at all this raises like ``receive``. A worker FAILED result raises.
        """
        if not self._number(timeout_seconds, 0.01, 30):
            raise ValueError("timeout_seconds must be > 0 and <= 30")
        if not self._number(max_age_seconds, 0.01, 5):
            raise ValueError("max_age_seconds must be > 0 and <= 5")
        deadline = self._clock() + timeout_seconds
        newest = None
        while True:
            remaining = deadline - self._clock()
            if remaining < 0.01:  # receive() accepts no shorter wait
                if newest is None:
                    raise TimeoutError("No fresh vision result before timeout")
                return newest
            try:
                result = self.receive(timeout_seconds=min(remaining, 30), max_age_seconds=max_age_seconds)
            except TimeoutError:
                continue
            newest = result
            if predicate(result):
                return result
            with self._condition:
                # Wait for the next published result instead of re-reading the same one.
                seen = self._sequence
                while not self._closed and self._sequence == seen:
                    left = deadline - self._clock()
                    if left <= 0:
                        break
                    self._condition.wait(left)

    def latest(self, max_age_seconds=1.5):
        """The newest fresh SUCCEEDED result without waiting, or None."""
        with self._condition:
            if self._closed or self._latest is None or self._latest["status"] != "SUCCEEDED":
                return None
            age = self._clock() - self._latest_at
            publisher_age = self._wall_clock() - self._latest["published_at_unix_ms"] / 1000.0
            if 0 <= age <= max_age_seconds and -2 <= publisher_age <= max_age_seconds:
                return dict(self._latest)
            return None

    def close(self):
        """Wake blocked consumers during Robot Agent shutdown."""
        with self._condition:
            self._closed = True
            self._condition.notify_all()
