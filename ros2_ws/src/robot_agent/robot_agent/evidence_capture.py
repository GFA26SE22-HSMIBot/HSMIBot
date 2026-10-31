"""Shared evidence capture: person-triggered BEST_SHOT JPEGs uploaded to Backend-reserved media IDs.

Person detection triggers a capture; face detection only decides which frames are worth keeping.
Nothing here recognizes who a person is: identity is the Backend's job. Memory holds at most
``max_images`` JPEGs plus the frame being scored, and every wait, capture and upload is bounded.
"""

from __future__ import annotations

import math
import os
import tempfile
import threading
import time
from dataclasses import dataclass, field

CAPTURE_MODES = ('BEST_SHOT',)
MAX_SECONDS = 10
MAX_IMAGES = 3
MAX_ID = 2**63 - 1
# Frame tiers, best first: a usable face, any detected face, a person without a visible face.
USABLE_FACE, FACE, PERSON = 2, 1, 0


def evidence_parameters(value):
    """The Backend-reserved on_detect form; the Gateway applies the same rules before dispatch."""
    if not isinstance(value, dict) or set(value) != {'capture_mode', 'duration_seconds', 'max_images',
                                                     'media_ids'}:
        raise ValueError('Invalid on_detect fields')
    if value['capture_mode'] not in CAPTURE_MODES:
        raise ValueError('on_detect capture_mode must be BEST_SHOT')
    if type(value['duration_seconds']) is not int or not 1 <= value['duration_seconds'] <= MAX_SECONDS:
        raise ValueError('on_detect duration_seconds must be an integer from 1 to 10')
    if type(value['max_images']) is not int or not 1 <= value['max_images'] <= MAX_IMAGES:
        raise ValueError('on_detect max_images must be an integer from 1 to 3')
    ids = value['media_ids']
    if (not isinstance(ids, list) or len(ids) != value['max_images'] or len(set(ids)) != len(ids)
            or any(type(i) is not int or not 1 <= i <= MAX_ID for i in ids)):
        raise ValueError('on_detect media_ids must be max_images distinct positive integers')
    return value


def _env_number(environ, name, default, low, high):
    raw = environ.get(name)
    if raw is None or not raw.strip():
        return default
    try:
        value = float(raw)
    except ValueError:
        raise ValueError(f'{name} must be a number') from None
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{name} must be between {low} and {high}')
    return value


@dataclass(frozen=True)
class EvidencePolicy:
    """Capture pacing and bounds; the window length and image count come from the command."""

    fps: float = 3.0
    min_gap_seconds: float = 0.5        # kept frames differ in time (and usually view)
    frame_timeout_seconds: float = 2.0
    face_timeout_seconds: float = 5.0   # includes the detector's first model load
    upload_seconds: float = 30.0        # one budget shared by every selected JPEG
    person_max_age_seconds: float = 1.5
    jpeg_quality: int = 90

    @classmethod
    def from_env(cls, environ=None):
        environ = os.environ if environ is None else environ
        return cls(
            fps=_env_number(environ, 'HSMIBOT_EVIDENCE_FPS', cls.fps, 0.5, 5),
            min_gap_seconds=_env_number(environ, 'HSMIBOT_EVIDENCE_MIN_GAP_SECONDS',
                                        cls.min_gap_seconds, 0, 5),
            # Must fit the Gateway's 40 s evidence allowance after the last frame is scored.
            upload_seconds=_env_number(environ, 'HSMIBOT_EVIDENCE_UPLOAD_SECONDS',
                                       cls.upload_seconds, 5, 30),
        )


@dataclass
class Candidate:
    at: float
    tier: int
    score: float
    face_count: int
    face_score: float | None
    jpeg: bytes = field(repr=False)

    @property
    def key(self):
        return (self.tier, self.score)


class BestShotSelector:
    """Keep the best ``max_images`` frames at least ``min_gap`` apart, streaming and bounded."""

    def __init__(self, max_images, min_gap):
        self._max = max_images
        self._gap = min_gap
        self.kept = []

    def offer(self, candidate):
        near = [k for k in self.kept if abs(k.at - candidate.at) < self._gap]
        if any(k.key >= candidate.key for k in near):
            return  # a nearly identical moment is already kept and at least as good
        self.kept = [k for k in self.kept if k not in near] + [candidate]
        if len(self.kept) > self._max:
            self.kept.remove(min(self.kept, key=lambda k: k.key))

    def result(self):
        """Face frames if any (a back-turned frame never displaces a visible face), else the best person frame."""
        ranked = sorted(self.kept, key=lambda k: k.key, reverse=True)
        faces = [k for k in ranked if k.tier >= FACE]
        return faces if faces else ranked[:1]


def score_frame(faces, person_present, person_confidence):
    """Tier and score for one frame; None when it shows neither a face nor a detected person."""
    measured = [f for f in faces if isinstance(f.get('quality'), dict)]
    if measured:
        best = max(measured, key=lambda f: f['quality']['score'])
        tier = USABLE_FACE if best['quality']['passed'] else FACE
        return tier, float(best['quality']['score']), float(best['quality']['score'])
    if faces:
        return FACE, 0.0, None
    if person_present:
        return PERSON, float(person_confidence), None
    return None


class EvidenceCapture:
    """One capture session at a time; ``cancel`` stops sampling and any upload not yet started."""

    def __init__(self, camera, vision, faces, uploader, policy=None, storage_dir=None,
                 clock=time.monotonic):
        self._camera = camera
        self._vision = vision
        self._faces = faces
        self._uploader = uploader
        self.policy = policy or EvidencePolicy()
        self._storage_dir = storage_dir or os.environ.get('HSMIBOT_MEDIA_DIR', '/home/ubuntu/ros2_ws/media')
        self._clock = clock
        self._busy = threading.Lock()
        self._guard = threading.Lock()
        self._active = None

    def prepare(self):
        """Fail fast without an uploader; start the face detector early (its failure only skips face ranking)."""
        if self._uploader is None:
            raise RuntimeError('MEDIA_UPLOAD_NOT_CONFIGURED')
        if self._faces is not None:
            try:
                self._faces.start()
            except (OSError, ValueError, RuntimeError):
                pass

    def cancel(self, step_id):
        with self._guard:
            if self._active is None or self._active[0] != step_id:
                return False
            self._active[1].set()
            return True

    def best_shot(self, step_id, on_detect, min_confidence):
        """Capture for duration_seconds, upload the selected JPEGs and return the evidence summary."""
        evidence_parameters(on_detect)
        if self._uploader is None:
            raise RuntimeError('MEDIA_UPLOAD_NOT_CONFIGURED')
        if not self._busy.acquire(blocking=False):
            raise RuntimeError('EVIDENCE_CAPTURE_BUSY')
        stop = threading.Event()
        with self._guard:
            self._active = (step_id, stop)
        try:
            selected, frames, face_status = self._collect(on_detect, min_confidence, stop)
            if not selected:
                raise RuntimeError('EVIDENCE_NO_PERSON_FRAME')
            media = self._upload(selected, on_detect['media_ids'], stop)
            return {'capture_mode': on_detect['capture_mode'], 'face_status': face_status,
                    'frames': frames, 'media': media}
        finally:
            with self._guard:
                self._active = None
            self._busy.release()

    def _collect(self, on_detect, min_confidence, stop):
        policy = self.policy
        selector = BestShotSelector(on_detect['max_images'], policy.min_gap_seconds)
        window_end = self._clock() + on_detect['duration_seconds']
        max_frames = max(1, math.ceil(on_detect['duration_seconds'] * policy.fps))
        sequence, frames = None, 0
        detector_ok, detector_failed = False, self._faces is None
        while frames < max_frames and not stop.is_set():
            if frames and self._clock() >= window_end:
                break
            frame = self._camera.fresh_jpeg(after_sequence=sequence, timeout_seconds=policy.frame_timeout_seconds,
                                            quality=policy.jpeg_quality)
            sequence, taken = frame['sequence'], self._clock()
            faces = []
            if not detector_failed:
                try:
                    faces = self._faces.detect(frame['jpeg'], timeout_seconds=policy.face_timeout_seconds)
                    detector_ok = True
                except (OSError, ValueError, RuntimeError):
                    detector_failed = True  # keep capturing person frames; Backend re-detects faces
            person = self._vision.latest(policy.person_max_age_seconds)
            confidences = [d['confidence'] for d in (person or {}).get('detections', [])
                           if d['confidence'] >= min_confidence]
            frames += 1
            scored = score_frame(faces, bool(confidences), max(confidences, default=0.0))
            if scored is not None:
                tier, value, face_score = scored
                selector.offer(Candidate(taken, tier, value, len(faces), face_score, frame['jpeg']))
            del frame
            if frames < max_frames:
                stop.wait(max(0.0, min(taken + 1 / policy.fps, window_end) - self._clock()))
        if stop.is_set():
            raise RuntimeError('EVIDENCE_CAPTURE_CANCELED')
        selected = selector.result()
        if any(c.tier == USABLE_FACE for c in selected):
            status = 'USABLE_FACE'
        else:
            status = 'NO_USABLE_FACE' if detector_ok and not detector_failed else 'NOT_ASSESSED'
        return selected, frames, status

    def _upload(self, selected, media_ids, stop):
        deadline = self._clock() + self.policy.upload_seconds
        os.makedirs(self._storage_dir, exist_ok=True)
        media = []
        for candidate, media_id in zip(selected, media_ids):
            if stop.is_set():
                raise RuntimeError('EVIDENCE_CAPTURE_CANCELED')
            descriptor, path = tempfile.mkstemp(prefix='evidence_', suffix='.jpg', dir=self._storage_dir)
            try:
                with os.fdopen(descriptor, 'wb') as stream:
                    stream.write(candidate.jpeg)
                uploaded = self._uploader.upload(media_id, path, 'image/jpeg', deadline=deadline)
                if uploaded.get('upload_status') != 'AVAILABLE':
                    raise RuntimeError('MEDIA_UPLOAD_NOT_AVAILABLE')
            finally:
                try:
                    os.unlink(path)
                except OSError:
                    pass
            media.append({'media_id': media_id, 'size_bytes': len(candidate.jpeg),
                          'face_count': candidate.face_count,
                          'face_score': None if candidate.face_score is None else round(candidate.face_score, 4)})
        return media
