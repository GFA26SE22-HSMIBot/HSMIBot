"""Unit tests for pure quality rules, no ROS/AI/model required."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'scripts'))

from face_quality_rules import QualityPolicy, assess_frame


def sample(bbox=None, confidence=0.85, face_count=1):
    return dict(status='SUCCEEDED', face_count=face_count,
                image_width=640, image_height=400,
                detections=[dict(bbox=bbox or [230, 80, 120, 150],
                                 confidence=confidence)])


def test_good():
    assert assess_frame(sample(), QualityPolicy())[0]


def test_too_small():
    assert not assess_frame(sample([230, 80, 41, 72]), QualityPolicy())[0]


def test_near_border():
    assert not assess_frame(sample([1, 80, 120, 150]), QualityPolicy())[0]


def test_low_confidence():
    assert not assess_frame(sample(confidence=0.6), QualityPolicy())[0]


def test_not_one_face():
    assert not assess_frame(sample(face_count=0), QualityPolicy())[0]


def test_nonfinite():
    assert not assess_frame(sample([float('nan'), 80, 120, 150]), QualityPolicy())[0]


def test_invalid_message():
    assert not assess_frame({'status': 'FAILED'}, QualityPolicy())[0]
