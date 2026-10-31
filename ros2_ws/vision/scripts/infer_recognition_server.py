#!/usr/bin/env python3
"""Isolated ArcFace matching worker. JSONL IPC; no raw biometric data published.

Experimental identity decisions are OFF by default. Not liveness/security verification.
Requires the existing InsightFace model and local, consented gallery.
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

import benchmark_recognition as br
import face_enrollment as fe
import face_image_quality as fq


def load_gallery(gallery_dir: Path):
    """Require compatible model fingerprints and reject corrupt galleries."""
    if not gallery_dir.is_dir():
        return {}
    reco_hash = fe.sha256_file(br.RECO_MODEL)
    det_hash = fe.sha256_file(br.FACE_MODEL)
    gallery = {}
    for file in sorted(gallery_dir.glob('*.npz')):
        fe.validate_person_id(file.stem)
        if file.is_symlink():
            raise ValueError('Biometric gallery must not contain symlinks')
        gallery[file.stem] = fe.read_record(file, reco_hash, det_hash)
    return gallery


def embedding_of_face(image, face, session):
    points = np.asarray(face['landmarks'], dtype=np.float32)
    h, w = image.shape[:2]
    if (points.shape != (5, 2) or not np.isfinite(points).all()
            or not (0 <= points[:, 0].min() and points[:, 0].max() < w
                    and 0 <= points[:, 1].min() and points[:, 1].max() < h)
            or not (points[0, 0] < points[1, 0]
                    and points[3, 0] < points[4, 0]
                    and points[:2, 1].mean() < points[3:, 1].mean())):
        raise ValueError('Invalid face landmarks')
    aligned = br.align_face(image, points)
    blob = cv2.dnn.blobFromImage(
        aligned, 1.0/127.5, (112, 112),
        (127.5, 127.5, 127.5), swapRB=True, crop=False)
    name = session.get_inputs()[0].name
    start = time.perf_counter()
    vector = session.run(None, {name: blob})[0]
    inference_ms = round((time.perf_counter() - start)*1000, 2)
    vector = np.asarray(vector, dtype=np.float32).reshape(-1)
    if vector.size != 512 or not np.isfinite(vector).all():
        raise ValueError('Invalid 512-D embedding')
    norm = float(np.linalg.norm(vector))
    if norm <= 1e-12:
        raise ValueError('Invalid zero-norm embedding')
    return vector/norm, inference_ms


class Matcher:
    """Apply strict face quality gate and optional temporal experimental decisions."""

    def __init__(self, detector, recognizer, gallery, *, input_size=320,
                 confidence=0.7, min_width=80, min_height=80,
                 experimental=False, known_threshold=0.70,
                 unknown_threshold=0.20, stable_frames=3, quality_policy=None):
        if not 0 < unknown_threshold < known_threshold <= 1:
            raise ValueError('Invalid thresholds')
        if stable_frames < 2 or min_width < 80 or min_height < 80:
            raise ValueError('Invalid quality/temporal policy')
        self.detector = detector
        self.recognizer = recognizer
        self.gallery = gallery
        self.input_size = input_size
        self.confidence = confidence
        self.min_width = min_width
        self.min_height = min_height
        self.experimental = experimental
        self.known_threshold = known_threshold
        self.unknown_threshold = unknown_threshold
        self.stable_frames = stable_frames
        # None keeps the size/border-only gate; a policy also rejects blur, bad light and pose.
        self.quality_policy = quality_policy
        self.frame_seq = 0
        self.last_label = None
        self.streak = 0
        self.last_at = 0.0

    def decide(self, suggested, now):
        """Never emit confirmed labels unless explicitly enabled and stable."""
        if suggested is None:
            self.last_label, self.streak = None, 0
            self.last_at = now
            return 'UNVERIFIED'
        if suggested != self.last_label or now - self.last_at > 3.0:
            self.last_label, self.streak = suggested, 1
        else:
            self.streak += 1
        self.last_at = now
        return suggested if self.experimental and self.streak >= self.stable_frames else 'UNVERIFIED'

    def process(self, image):
        start = time.perf_counter()
        self.frame_seq += 1
        faces, detection_ms = br.detect_faces(
            image, self.detector, self.input_size, self.confidence)
        h, w = image.shape[:2]
        payload = {
            'status': 'SUCCEEDED', 'model': 'w600k_mbf',
            'image_width': int(w), 'image_height': int(h),
            'face_count': len(faces), 'recognition_status': 'UNVERIFIED',
            'person_id': None, 'candidate_person_id': None,
            'max_cosine': None, 'mean_cosine': None,
            'face_bbox': None, 'face_confidence': None,
            'reason': 'NO_FACE' if not faces else 'MULTIPLE_FACES',
            'detection_ms': round(float(detection_ms), 2),
            'embedding_ms': 0.0,
            'experimental_decisions': bool(self.experimental),
            'liveness_verified': False,
            # Best-shot metadata for the Agent: per-frame quality and this frame's own match.
            'frame_seq': self.frame_seq,
            'quality_gate': self.quality_policy is not None,
            'quality': None,
            'frame_match': None,
        }
        suggested = None
        if len(faces) == 1:
            face = faces[0]
            x,y,bw,bh = face['bbox']
            payload['face_bbox'] = [int(x),int(y),int(bw),int(bh)]
            payload['face_confidence'] = round(float(face['confidence']), 4)
            if self.quality_policy is not None:
                try:
                    payload['quality'] = fq.assess_face(image, face, self.quality_policy)
                except (ValueError, cv2.error):
                    payload['quality'] = None
            if (bw < self.min_width or bh < self.min_height):
                payload['reason'] = 'LOW_RESOLUTION'
            elif (x <= 4 or y <= 4 or x+bw >= w-4 or y+bh >= h-4):
                payload['reason'] = 'BORDER_CLIPPED'
            elif self.quality_policy is not None and not (payload['quality'] or {}).get('passed'):
                # Never embed or match a face the quality gate rejected; no identity guess.
                payload['reason'] = 'INSUFFICIENT_QUALITY'
            elif not self.gallery:
                payload['reason'] = 'GALLERY_EMPTY'
            else:
                try:
                    vector, ms = embedding_of_face(image, face, self.recognizer)
                    payload['embedding_ms'] = ms
                    scores = []
                    for person_id, templates in self.gallery.items():
                        similarities = templates @ vector
                        scores.append((float(similarities.max()),
                                       float(similarities.mean()), person_id))
                    scores.sort(reverse=True)
                    best, avg, candidate = scores[0]
                    payload['candidate_person_id'] = candidate
                    payload['max_cosine'] = round(best, 4)
                    payload['mean_cosine'] = round(avg, 4)
                    if (best >= self.known_threshold
                            and (len(scores) == 1 or best - scores[1][0] >= 0.10)):
                        suggested = 'KNOWN:' + candidate
                    elif best <= self.unknown_threshold:
                        suggested = 'UNKNOWN'
                    payload['frame_match'] = (
                        'AMBIGUOUS' if suggested is None
                        else 'UNKNOWN' if suggested == 'UNKNOWN' else 'KNOWN')
                    payload['reason'] = ('TEMPORAL_CONFIRMATION_REQUIRED'
                                         if suggested else 'AMBIGUOUS_SCORE')
                except (ValueError, RuntimeError, cv2.error) as exc:
                    payload['reason'] = 'ALIGNMENT_OR_EMBEDDING_INVALID'
        decision = self.decide(suggested, time.monotonic())
        if decision.startswith('KNOWN:'):
            payload['recognition_status'] = 'KNOWN'
            payload['person_id'] = decision.split(':', 1)[1]
            payload['reason'] = 'EXPERIMENTAL_TEMPORAL_MATCH'
        elif decision == 'UNKNOWN':
            payload['recognition_status'] = 'UNKNOWN'
            payload['reason'] = 'EXPERIMENTAL_TEMPORAL_NONMATCH'
        payload['inference_ms'] = round((time.perf_counter()-start)*1000, 2)
        return payload


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--threads', type=int, default=2)
    p.add_argument('--input-size', type=int, choices=(320, 640), default=320)
    p.add_argument('--confidence', type=float, default=0.7)
    p.add_argument('--min-width', type=int, default=80)
    p.add_argument('--min-height', type=int, default=80)
    p.add_argument('--gallery', type=Path, default=fe.GALLERY)
    p.add_argument('--experimental-decisions', action='store_true')
    p.add_argument('--known-threshold', type=float, default=0.70)
    p.add_argument('--unknown-threshold', type=float, default=0.20)
    p.add_argument('--stable-frames', type=int, default=3)
    p.add_argument('--no-quality-gate', action='store_true',
                   help='Embed every single in-bounds face (pre-best-shot behavior)')
    p.add_argument('--min-sharpness', type=float, default=fq.FaceImagePolicy.min_sharpness)
    p.add_argument('--min-brightness', type=float, default=fq.FaceImagePolicy.min_brightness)
    p.add_argument('--max-brightness', type=float, default=fq.FaceImagePolicy.max_brightness)
    p.add_argument('--max-yaw-ratio', type=float, default=fq.FaceImagePolicy.max_yaw_ratio)
    p.add_argument('--max-roll-deg', type=float, default=fq.FaceImagePolicy.max_roll_deg)
    args = p.parse_args()
    if not 1 <= args.threads <= 4 or not 0 < args.confidence <= 1:
        p.error('Invalid ONNX worker configuration')
    try:
        quality_policy = None if args.no_quality_gate else fq.FaceImagePolicy(
            min_width=args.min_width, min_height=args.min_height,
            min_confidence=args.confidence, min_sharpness=args.min_sharpness,
            min_brightness=args.min_brightness, max_brightness=args.max_brightness,
            max_yaw_ratio=args.max_yaw_ratio, max_roll_deg=args.max_roll_deg)
    except ValueError as exc:
        p.error(str(exc))
    # Fail startup rather than running with an incorrect gallery/model.
    detector = br.session(br.FACE_MODEL, args.threads)
    recognizer = br.session(br.RECO_MODEL, args.threads)
    gallery = load_gallery(args.gallery)
    matcher = Matcher(detector, recognizer, gallery,
                      input_size=args.input_size, confidence=args.confidence,
                      min_width=args.min_width, min_height=args.min_height,
                      experimental=args.experimental_decisions,
                      known_threshold=args.known_threshold,
                      unknown_threshold=args.unknown_threshold,
                      stable_frames=args.stable_frames,
                      quality_policy=quality_policy)
    for line in sys.stdin:
        try:
            request = json.loads(line)
            jpeg = base64.b64decode(request['jpeg_base64'], validate=True)
            image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError('Unable to decode JPEG')
            result = matcher.process(image)
        except Exception as exc:
            matcher.decide(None, time.monotonic())
            result = {'status': 'FAILED', 'model': 'w600k_mbf', 'error': str(exc)}
        print(json.dumps(result, separators=(',', ':')), flush=True)


if __name__ == '__main__':
    main()
