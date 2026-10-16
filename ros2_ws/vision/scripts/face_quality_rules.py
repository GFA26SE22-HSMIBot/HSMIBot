"""Pure quality checks for a single SCRFD face-detection frame.

This is a *capture gate*, not a biometric identity/liveness guarantee.
No ROS, OpenCV, or ONNX dependencies are required.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class QualityPolicy:
    min_width: int = 100
    min_height: int = 100
    min_confidence: float = 0.7
    margin: int = 4


def assess_frame(data: dict[str, Any], policy: QualityPolicy) -> tuple[bool, str]:
    if not isinstance(data, dict) or data.get("status") != "SUCCEEDED":
        return False, "face detector unavailable"
    faces = data.get("detections")
    if not isinstance(faces, list) or len(faces) != 1 or data.get("face_count") != 1:
        return False, f"expected one face, detected {len(faces) if isinstance(faces, list) else '?'}"
    face = faces[0]
    bbox = face.get("bbox") if isinstance(face, dict) else None
    try:
        if not isinstance(bbox, list) or len(bbox) != 4:
            return False, "invalid bounding box"
        x, y, w, h = (float(v) for v in bbox)
        score = float(face["confidence"])
        im_w = int(data["image_width"])
        im_h = int(data["image_height"])
    except (TypeError, ValueError, KeyError, OverflowError):
        return False, "invalid face metadata"
    import math
    if not all(math.isfinite(v) for v in (x, y, w, h, score)):
        return False, "nonfinite metadata"
    if im_w < 1 or im_h < 1 or w <= 0 or h <= 0 or not (0 <= score <= 1):
        return False, "invalid geometry or confidence"
    description = f"face {int(w)}x{int(h)} px, confidence {score:.3f}"
    if w < policy.min_width or h < policy.min_height:
        return False, f"{description}: too small"
    if score < policy.min_confidence:
        return False, f"{description}: confidence too low"
    if (x <= policy.margin or y <= policy.margin or
            x + w >= im_w - policy.margin or
            y + h >= im_h - policy.margin):
        return False, f"{description}: too close to image border"
    return True, description
