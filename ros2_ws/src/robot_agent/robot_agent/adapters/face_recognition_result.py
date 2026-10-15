"""Validate fresh face-recognition metadata; never accept stale identities."""
from __future__ import annotations

import json
import math
import re
import threading
import time

from std_msgs.msg import String


class FaceRecognitionResultAdapter:
    """Subscribe to and validate recognition results from the worker."""

    TOPIC = '/robot_agent/vision/face_recognition'

    def __init__(self, node, clock=time.monotonic, wall_clock=time.time):
        self._clock, self._wall_clock = clock, wall_clock
        self._lock = threading.Condition()
        self._last, self._last_at = None, None
        self._closed = False
        self._subscription = node.create_subscription(
            String, self.TOPIC, self._on_result, 10)

    @staticmethod
    def _number(value, lower=None, upper=None):
        return (
            type(value) in (int, float)
            and math.isfinite(value)
            and (lower is None or value >= lower)
            and (upper is None or value <= upper)
        )

    def _on_result(self, msg):
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict) or value.get('model') != 'w600k_mbf':
                return
            if value.get('status') not in ('SUCCEEDED', 'FAILED'):
                return
            sent = value.get('published_at_unix_ms')
            if not self._number(sent, 0):
                return
            if not -2 <= self._wall_clock() - sent / 1000.0 <= 5:
                return

            if value['status'] == 'FAILED':
                if not isinstance(value.get('error'), str) or not value['error']:
                    return
                valid = {
                    'status': 'FAILED',
                    'error': value['error'],
                    'published_at_unix_ms': sent,
                }
            else:
                w, h = value.get('image_width'), value.get('image_height')
                count = value.get('face_count')
                decision = value.get('recognition_status')
                person_id = value.get('person_id')
                candidate = value.get('candidate_person_id')
                cosine = value.get('max_cosine')
                mean_cosine = value.get('mean_cosine')
                bbox = value.get('face_bbox')
                conf = value.get('face_confidence')
                if not (
                    type(w) is int and w > 0
                    and type(h) is int and h > 0
                    and type(count) is int and 0 <= count <= 100
                    and decision in ('KNOWN', 'UNKNOWN', 'UNVERIFIED')
                    and self._number(value.get('inference_ms'), 0)
                    and self._number(value.get('detection_ms'), 0)
                    and self._number(value.get('embedding_ms'), 0)
                    and self._number(value.get('pipeline_ms'), 0)
                    and type(value.get('experimental_decisions')) is bool
                    and value.get('liveness_verified') is False
                    and isinstance(value.get('reason'), str)
                    and value['reason']
                ):
                    return
                if person_id is not None and not (
                    isinstance(person_id, str)
                    and re.fullmatch(r'[a-z][a-z0-9_-]{1,39}', person_id)
                ):
                    return
                if candidate is not None and not (
                    isinstance(candidate, str)
                    and re.fullmatch(r'[a-z][a-z0-9_-]{1,39}', candidate)
                ):
                    return
                if (cosine is None) != (mean_cosine is None):
                    return
                if cosine is not None and not (
                    self._number(cosine, -1, 1)
                    and self._number(mean_cosine, -1, 1)
                    and count == 1
                ):
                    return
                if bbox is not None:
                    if not (
                        count == 1
                        and isinstance(bbox, list)
                        and len(bbox) == 4
                        and all(type(x) is int for x in bbox)
                    ):
                        return
                    x, y, bw, bh = bbox
                    if x < 0 or y < 0 or bw <= 0 or bh <= 0 or x + bw > w or y + bh > h:
                        return
                    if not self._number(conf, 0, 1):
                        return
                elif conf is not None:
                    return
                if decision == 'KNOWN' and (
                    person_id is None
                    or cosine is None
                    or not value['experimental_decisions']
                ):
                    return
                if decision == 'UNKNOWN' and (
                    person_id is not None
                    or cosine is None
                    or not value['experimental_decisions']
                ):
                    return
                if decision == 'UNVERIFIED' and person_id is not None:
                    return
                valid = {
                    'status': 'SUCCEEDED',
                    'model': 'w600k_mbf',
                    'image_width': w,
                    'image_height': h,
                    'face_count': count,
                    'face_bbox': bbox,
                    'face_confidence': conf,
                    'recognition_status': decision,
                    'person_id': person_id,
                    'candidate_person_id': candidate,
                    'max_cosine': cosine,
                    'mean_cosine': mean_cosine,
                    'reason': value['reason'],
                    'experimental_decisions': value['experimental_decisions'],
                    'liveness_verified': False,
                    'inference_ms': value['inference_ms'],
                    'detection_ms': value['detection_ms'],
                    'embedding_ms': value['embedding_ms'],
                    'pipeline_ms': value['pipeline_ms'],
                    'published_at_unix_ms': sent,
                    'source_topic': self.TOPIC,
                }
        except (ValueError, TypeError, OverflowError, KeyError):
            return
        with self._lock:
            if not self._closed:
                self._last, self._last_at = valid, self._clock()
                self._lock.notify_all()

    def receive(self, timeout_seconds=6, max_age_seconds=3):
        if not self._number(timeout_seconds, 0.01, 30):
            raise ValueError('Invalid timeout_seconds')
        if not self._number(max_age_seconds, 0.01, 5):
            raise ValueError('Invalid max_age_seconds')
        deadline = self._clock() + timeout_seconds
        with self._lock:
            while True:
                if self._closed:
                    raise RuntimeError('Face Recognition adapter closed')
                if self._last is not None:
                    age = self._clock() - self._last_at
                    sent_age = (
                        self._wall_clock()
                        - self._last['published_at_unix_ms'] / 1000
                    )
                    if 0 <= age <= max_age_seconds and -2 <= sent_age <= max_age_seconds:
                        if self._last['status'] == 'FAILED':
                            raise RuntimeError(
                                'Recognition worker failed: ' + self._last['error'])
                        return dict(self._last)
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise TimeoutError('No fresh face recognition result before timeout')
                self._lock.wait(remaining)

    def close(self):
        with self._lock:
            self._closed = True
            self._lock.notify_all()
