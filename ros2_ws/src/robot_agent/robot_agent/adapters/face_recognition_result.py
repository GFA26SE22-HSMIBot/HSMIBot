"""Validate fresh face-recognition metadata; never accept stale identities."""
from __future__ import annotations

import collections
import json
import math
import os
import re
import threading
import time

from std_msgs.msg import String

QUALITY_REASON = re.compile(r'[A-Z][A-Z_]{1,39}')
METRICS = {'face_px': (0, 100000), 'sharpness': (0, None), 'brightness': (0, 255),
           'contrast': (0, 255), 'yaw_ratio': (None, None), 'roll_deg': (-180, 180),
           'confidence': (0, 1)}


def _env_number(name, default, lower, upper):
    raw = os.environ.get(name, '').strip()
    if not raw:
        return default
    value = float(raw)
    if not math.isfinite(value) or not lower <= value <= upper:
        raise ValueError(f'{name} must be between {lower} and {upper}')
    return value


class FaceRecognitionResultAdapter:
    """Subscribe to and validate recognition results from the worker."""

    TOPIC = '/robot_agent/vision/face_recognition'
    # Recent results kept for one best-shot window: metadata only, about 1 KB each.
    HISTORY = 32

    def __init__(self, node, clock=time.monotonic, wall_clock=time.time,
                 window_seconds=None, max_frames=None):
        self._clock, self._wall_clock = clock, wall_clock
        self._lock = threading.Condition()
        self._last, self._last_at = None, None
        self._history = collections.deque(maxlen=self.HISTORY)
        self._sequence = 0
        self._closed = False
        self._collecting = False
        self._cancelled = False
        self.window_seconds = (window_seconds if window_seconds is not None else _env_number(
            'HSMIBOT_FACE_BEST_SHOT_WINDOW_SECONDS', 3.0, 0, 30))
        self.max_frames = int(max_frames if max_frames is not None else _env_number(
            'HSMIBOT_FACE_BEST_SHOT_MAX_FRAMES', 10, 1, self.HISTORY))
        if not (self._number(self.window_seconds, 0, 30) and 1 <= self.max_frames <= self.HISTORY):
            raise ValueError('Invalid best-shot window or frame limit')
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

    @classmethod
    def _quality(cls, value):
        """Per-face quality from the worker gate, or None; anything malformed is rejected."""
        if value is None:
            return None
        if not (isinstance(value, dict)
                and set(value) == {'passed', 'score', 'reasons', 'metrics', 'occlusion'}
                and type(value['passed']) is bool
                and cls._number(value['score'], 0, 1)
                and isinstance(value['reasons'], list) and len(value['reasons']) <= 16
                and all(isinstance(r, str) and QUALITY_REASON.fullmatch(r)
                        for r in value['reasons'])
                and value['passed'] == (not value['reasons'])
                and value['occlusion'] == 'NOT_ASSESSED'
                and isinstance(value['metrics'], dict) and set(value['metrics']) == set(METRICS)
                and all(cls._number(value['metrics'][k], *bounds)
                        for k, bounds in METRICS.items())):
            raise ValueError('Invalid face quality')
        return {**value, 'reasons': list(value['reasons']), 'metrics': dict(value['metrics'])}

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
                # Optional best-shot fields; workers without the quality gate omit them.
                quality = self._quality(value.get('quality'))
                gate = value.get('quality_gate', False)
                match = value.get('frame_match')
                seq = value.get('frame_seq')
                stamp = value.get('camera_stamp')
                if (type(gate) is not bool or (quality is not None and (bbox is None or not gate))
                        or match not in (None, 'KNOWN', 'UNKNOWN', 'AMBIGUOUS')
                        or (match is not None and cosine is None)
                        or (match == 'KNOWN' and candidate is None)
                        or (seq is not None and not (type(seq) is int and seq >= 0))):
                    return
                if stamp is not None:
                    if not (isinstance(stamp, dict) and set(stamp) == {'sec', 'nanosec'}
                            and type(stamp['sec']) is int and stamp['sec'] >= 0
                            and type(stamp['nanosec']) is int and 0 <= stamp['nanosec'] < 10**9):
                        return
                    stamp = dict(stamp)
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
                    'quality_gate': gate,
                    'quality': quality,
                    'frame_match': match,
                    'frame_seq': seq,
                    'camera_stamp': stamp,
                }
        except (ValueError, TypeError, OverflowError, KeyError):
            return
        with self._lock:
            if not self._closed:
                self._last, self._last_at = valid, self._clock()
                self._sequence += 1
                self._history.append((self._sequence, valid))
                self._lock.notify_all()

    def _fresh_last(self, max_age_seconds):
        if self._last is None:
            return False
        age = self._clock() - self._last_at
        sent_age = self._wall_clock() - self._last['published_at_unix_ms'] / 1000
        return 0 <= age <= max_age_seconds and -2 <= sent_age <= max_age_seconds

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
                if self._fresh_last(max_age_seconds):
                    if self._last['status'] == 'FAILED':
                        raise RuntimeError(
                            'Recognition worker failed: ' + self._last['error'])
                    return dict(self._last)
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise TimeoutError('No fresh face recognition result before timeout')
                self._lock.wait(remaining)

    def collect(self, timeout_seconds=6, max_age_seconds=3):
        """Fresh results over one bounded best-shot window, oldest first.

        Waits up to timeout_seconds for the first result (a still-fresh one counts), then keeps
        collecting until the window ends or max_frames arrive; the window never outlasts the
        timeout. A worker without the quality gate returns its first result alone, as receive()
        did. Worker failure, close and cancel_pending() fail the collection instead of returning
        a partial identity.
        """
        if not self._number(timeout_seconds, 0.01, 30):
            raise ValueError('Invalid timeout_seconds')
        if not self._number(max_age_seconds, 0.01, 5):
            raise ValueError('Invalid max_age_seconds')
        started = self._clock()
        deadline = started + timeout_seconds
        window_end = started + min(self.window_seconds, timeout_seconds)
        results = []
        with self._lock:
            if self._collecting:
                raise RuntimeError('Face Recognition capture already in progress')
            self._collecting, self._cancelled = True, False
            try:
                seen = self._sequence - 1 if self._fresh_last(max_age_seconds) else self._sequence
                while True:
                    if self._closed:
                        raise RuntimeError('Face Recognition adapter closed')
                    if self._cancelled:
                        raise RuntimeError('Face Recognition capture cancelled')
                    for sequence, item in self._history:
                        if sequence > seen:
                            seen = sequence
                            if item['status'] == 'FAILED':
                                raise RuntimeError('Recognition worker failed: ' + item['error'])
                            results.append(dict(item))
                    now = self._clock()
                    if results and (not results[0]['quality_gate']
                                    or len(results) >= self.max_frames or now >= window_end):
                        return results[:self.max_frames]
                    if now >= deadline:
                        if results:
                            return results
                        raise TimeoutError('No fresh face recognition result before timeout')
                    self._lock.wait((window_end if results else deadline) - now)
            finally:
                self._collecting = False

    def cancel_pending(self):
        """Stop an in-progress collect(); returns False when nothing is collecting."""
        with self._lock:
            if self._closed or not self._collecting or self._cancelled:
                return False
            self._cancelled = True
            self._lock.notify_all()
            return True

    def close(self):
        with self._lock:
            self._closed = True
            self._lock.notify_all()
