"""Validate and consume fresh independent scene-motion observations."""
import json
import math
import threading
import time

from std_msgs.msg import String


class MotionResultAdapter:
    """Subscribe to motion observations with age and type validation."""

    TOPIC = '/robot_agent/vision/motion_detections'

    def __init__(self, node, clock=time.monotonic, wall_clock=time.time):
        self._condition = threading.Condition()
        self._clock = clock
        self._wall_clock = wall_clock
        self._last = None
        self._last_at = None
        self._closed = False
        self._subscription = node.create_subscription(
            String, self.TOPIC, self._on_result, 10)

    @staticmethod
    def _real(value, low=0.0, high=None):
        return (
            type(value) in (int, float)
            and math.isfinite(value)
            and value >= low
            and (high is None or value <= high)
        )

    def _on_result(self, message):
        try:
            d = json.loads(message.data)
            if not (
                isinstance(d, dict)
                and d.get('status') in ('SUCCEEDED', 'FAILED')
                and d.get('model') == 'frame_diff_v1'
            ):
                return
            stamp = d.get('published_at_unix_ms')
            if not self._real(stamp):
                return
            if not -2 <= self._wall_clock() - stamp / 1000 <= 5:
                return
            if d['status'] == 'FAILED':
                err = d.get('error')
                if not isinstance(err, str) or not err.strip():
                    return
                validated = {
                    'status': 'FAILED',
                    'error': err,
                    'published_at_unix_ms': stamp,
                }
            else:
                if not (
                    type(d.get('image_width')) is int
                    and d['image_width'] > 0
                    and type(d.get('image_height')) is int
                    and d['image_height'] > 0
                    and type(d.get('analysis_ready')) is bool
                    and type(d.get('motion_detected')) is bool
                    and self._real(d.get('motion_score'), 0, 1)
                    and self._real(d.get('inference_ms'))
                    and self._real(d.get('pipeline_ms'))
                    and d.get('reason') in ('WARMING_UP', 'FRAME_DIFFERENCE')
                    and type(d.get('camera_motion_sensitive')) is bool
                    and d['camera_motion_sensitive'] is True
                ):
                    return
                if not d['analysis_ready'] and d['motion_detected']:
                    return
                validated = {
                    k: d[k]
                    for k in (
                        'status', 'model', 'image_width', 'image_height',
                        'analysis_ready', 'motion_detected', 'motion_score',
                        'reason', 'camera_motion_sensitive', 'inference_ms',
                        'pipeline_ms', 'published_at_unix_ms',
                    )
                }
                validated['source_topic'] = self.TOPIC
        except (ValueError, TypeError, KeyError, OverflowError, ZeroDivisionError):
            return
        with self._condition:
            if not self._closed:
                self._last, self._last_at = validated, self._clock()
                self._condition.notify_all()

    def receive(self, timeout_seconds=5, max_age_seconds=2):
        if not self._real(timeout_seconds, 0.01, 30):
            raise ValueError('Invalid timeout_seconds')
        if not self._real(max_age_seconds, 0.01, 5):
            raise ValueError('Invalid max_age_seconds')
        deadline = self._clock() + timeout_seconds
        with self._condition:
            while True:
                if self._closed:
                    raise RuntimeError('Motion adapter closed')
                if (
                    self._last is not None
                    and 0 <= self._clock() - self._last_at <= max_age_seconds
                ):
                    pub_age = (
                        self._wall_clock()
                        - self._last['published_at_unix_ms'] / 1000
                    )
                    if -2 <= pub_age <= max_age_seconds:
                        v = dict(self._last)
                        if v['status'] == 'FAILED':
                            raise RuntimeError('Motion Worker failed: ' + v['error'])
                        return v
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise TimeoutError('No fresh motion result before timeout')
                self._condition.wait(remaining)

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify_all()
