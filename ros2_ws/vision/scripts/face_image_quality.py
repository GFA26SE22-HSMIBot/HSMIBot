"""Per-face image quality for best-shot selection: size, sharpness, light and pose.

This is a capture-quality score, not identity, liveness or occlusion verification.
Metrics use a fixed 112x112 grayscale crop, so cost and memory do not grow with the
camera resolution and sharpness measures blur rather than face size. No ROS or ONNX.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

METRIC_SIZE = 112


@dataclass(frozen=True)
class FaceImagePolicy:
    """Thresholds a face must meet before it is embedded; uncalibrated defaults."""

    min_width: int = 80
    min_height: int = 80
    min_confidence: float = 0.7
    margin: int = 4
    min_sharpness: float = 30.0      # variance of Laplacian on the 112x112 crop
    min_brightness: float = 50.0     # mean gray level, 0..255
    max_brightness: float = 210.0
    min_contrast: float = 15.0       # gray standard deviation
    max_yaw_ratio: float = 0.35      # nose offset along the eye line / eye distance
    max_roll_deg: float = 25.0
    target_face_px: int = 160        # size and sharpness that earn a full score term
    target_sharpness: float = 150.0

    def __post_init__(self):
        if (self.min_width < 1 or self.min_height < 1 or not 0 <= self.min_confidence <= 1
                or self.margin < 0 or self.min_sharpness < 0
                or not 0 <= self.min_brightness < self.max_brightness <= 255
                or self.min_contrast < 0 or not 0 < self.max_yaw_ratio <= 1
                or not 0 < self.max_roll_deg <= 90 or self.target_face_px < 1
                or self.target_sharpness <= 0):
            raise ValueError('Invalid face image quality policy')


def _clip01(value):
    return max(0.0, min(1.0, value))


def assess_face(image, face, policy):
    """Quality of one detected face: passed, score in [0, 1], rejection reasons and metrics."""
    image_h, image_w = image.shape[:2]
    x, y, w, h = (int(v) for v in face['bbox'])
    confidence = float(face['confidence'])
    points = np.asarray(face['landmarks'], dtype=np.float64)
    if points.shape != (5, 2) or not np.isfinite(points).all():
        raise ValueError('Invalid face landmarks')
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(image_w, x + w), min(image_h, y + h)
    if x1 <= x0 or y1 <= y0:
        raise ValueError('Face box is outside the image')
    crop = image[y0:y1, x0:x1]
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY) if crop.ndim == 3 else crop
    small = cv2.resize(gray, (METRIC_SIZE, METRIC_SIZE), interpolation=cv2.INTER_AREA)
    sharpness = float(cv2.Laplacian(small, cv2.CV_64F).var())
    brightness = float(small.mean())
    contrast = float(small.std())

    # SCRFD order: left eye, right eye, nose, left mouth, right mouth.
    left_eye, right_eye, nose = points[0], points[1], points[2]
    eye_vector = right_eye - left_eye
    eye_distance = float(np.hypot(*eye_vector))
    reasons = []
    if eye_distance < 1:
        roll_deg, yaw_ratio = 0.0, 1.0
        reasons.append('POSE_UNKNOWN')
    else:
        roll_deg = math.degrees(math.atan2(eye_vector[1], eye_vector[0]))
        # Offset along the eye line, so in-plane roll does not read as yaw.
        yaw_ratio = float(np.dot(nose - (left_eye + right_eye) / 2, eye_vector / eye_distance)
                          / eye_distance)

    if w < policy.min_width or h < policy.min_height:
        reasons.append('TOO_SMALL')
    if (x <= policy.margin or y <= policy.margin
            or x + w >= image_w - policy.margin or y + h >= image_h - policy.margin):
        reasons.append('BORDER_CLIPPED')
    if confidence < policy.min_confidence:
        reasons.append('LOW_CONFIDENCE')
    if sharpness < policy.min_sharpness:
        reasons.append('BLURRY')
    if brightness < policy.min_brightness:
        reasons.append('TOO_DARK')
    elif brightness > policy.max_brightness:
        reasons.append('TOO_BRIGHT')
    if contrast < policy.min_contrast:
        reasons.append('LOW_CONTRAST')
    if abs(yaw_ratio) > policy.max_yaw_ratio:
        reasons.append('POSE_YAW')
    if abs(roll_deg) > policy.max_roll_deg:
        reasons.append('POSE_ROLL')

    pose_term = 1 - max(abs(yaw_ratio) / policy.max_yaw_ratio, abs(roll_deg) / policy.max_roll_deg)
    score = (0.30 * _clip01(sharpness / policy.target_sharpness)
             + 0.25 * _clip01(min(w, h) / policy.target_face_px)
             + 0.20 * _clip01(pose_term)
             + 0.15 * _clip01(1 - abs(brightness - 128) / 128)
             + 0.10 * _clip01(confidence))
    return {
        'passed': not reasons,
        'score': round(score, 4),
        'reasons': reasons,
        'metrics': {
            'face_px': int(min(w, h)),
            'sharpness': round(sharpness, 2),
            'brightness': round(brightness, 2),
            'contrast': round(contrast, 2),
            'yaw_ratio': round(yaw_ratio, 3),
            'roll_deg': round(roll_deg, 2),
            'confidence': round(confidence, 4),
        },
        # SCRFD-500M gives no occlusion signal; do not claim one.
        'occlusion': 'NOT_ASSESSED',
    }
