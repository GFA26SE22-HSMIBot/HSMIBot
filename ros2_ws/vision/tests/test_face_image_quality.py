"""Synthetic frames only: quality metrics and gate for best-shot selection."""
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import face_image_quality as fq  # noqa: E402

POLICY = fq.FaceImagePolicy()


def landmarks(x, y, w, h, yaw=0.0, roll_deg=0.0):
    """Frontal five-point layout inside a box; yaw shifts the nose, roll rotates all points."""
    pts = np.array([[.30, .38], [.70, .38], [.50 + yaw * .40, .55], [.35, .78], [.65, .78]])
    pts = pts * [w, h] + [x, y]
    centre = np.array([x + w / 2, y + h / 2])
    a = np.radians(roll_deg)
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    return ((pts - centre) @ rot.T + centre).tolist()


def scene(face_px=140, size=(480, 640), level=128, blur=0, x=200, y=150, seed=1):
    """Gray background with a textured face patch whose detail scales with the face, like features do."""
    image = np.full((*size, 3), 90, dtype=np.uint8)
    rng = np.random.default_rng(seed)
    patch = np.clip(rng.normal(level, 40, (35, 35)), 0, 255).astype(np.uint8)
    patch = cv2.resize(patch, (face_px, face_px), interpolation=cv2.INTER_NEAREST)
    image[y:y + face_px, x:x + face_px] = patch[..., None]
    if blur:
        image = cv2.GaussianBlur(image, (0, 0), blur)
    return image, {'bbox': [x, y, face_px, face_px], 'confidence': 0.9,
                   'landmarks': landmarks(x, y, face_px, face_px)}


def test_sharp_face_passes_and_beats_the_blurred_copy():
    sharp_image, face = scene()
    blurred_image, _ = scene(blur=4)
    sharp, blurred = fq.assess_face(sharp_image, face, POLICY), fq.assess_face(blurred_image, face, POLICY)
    assert sharp['passed'] and sharp['reasons'] == []
    assert 'BLURRY' in blurred['reasons'] and not blurred['passed']
    assert sharp['score'] > blurred['score']
    assert sharp['metrics']['sharpness'] > 5 * blurred['metrics']['sharpness']
    assert sharp['occlusion'] == 'NOT_ASSESSED'


def test_larger_face_scores_higher_and_small_face_is_rejected():
    small = fq.assess_face(*scene(face_px=60), POLICY)
    medium = fq.assess_face(*scene(face_px=100), POLICY)
    large = fq.assess_face(*scene(face_px=200), POLICY)
    assert 'TOO_SMALL' in small['reasons']
    assert medium['passed'] and large['passed']
    assert large['score'] > medium['score']


@pytest.mark.parametrize('level, reason', [(25, 'TOO_DARK'), (235, 'TOO_BRIGHT')])
def test_bad_exposure_is_rejected(level, reason):
    image, face = scene(level=level)
    assert reason in fq.assess_face(image, face, POLICY)['reasons']


def test_pose_from_landmarks_and_roll_is_not_mistaken_for_yaw():
    image, face = scene()
    turned = dict(face, landmarks=landmarks(*face['bbox'], yaw=0.6))
    tilted = dict(face, landmarks=landmarks(*face['bbox'], roll_deg=40))
    level = dict(face, landmarks=landmarks(*face['bbox'], roll_deg=15))
    assert 'POSE_YAW' in fq.assess_face(image, turned, POLICY)['reasons']
    tilted_quality = fq.assess_face(image, tilted, POLICY)
    assert tilted_quality['reasons'] == ['POSE_ROLL']
    assert abs(tilted_quality['metrics']['yaw_ratio']) < 0.05
    assert fq.assess_face(image, level, POLICY)['passed']


def test_border_and_low_confidence_are_rejected():
    image, face = scene(x=2)
    assert 'BORDER_CLIPPED' in fq.assess_face(image, face, POLICY)['reasons']
    image, face = scene()
    assert 'LOW_CONFIDENCE' in fq.assess_face(image, dict(face, confidence=0.5), POLICY)['reasons']


def test_metrics_cost_does_not_grow_with_resolution():
    # A 4K frame is measured on the same 112x112 crop; sharpness tracks blur, not pixel count.
    big_image, big_face = scene(face_px=560, size=(2160, 3840), x=1600, y=800)
    small_image, small_face = scene(face_px=140)
    big, small = fq.assess_face(big_image, big_face, POLICY), fq.assess_face(small_image, small_face, POLICY)
    assert big['passed'] and small['passed']
    assert 0.5 < big['metrics']['sharpness'] / small['metrics']['sharpness'] < 2


def test_invalid_input_and_policy_raise():
    image, face = scene()
    with pytest.raises(ValueError):
        fq.assess_face(image, dict(face, landmarks=[[0, 0]] * 4), POLICY)
    with pytest.raises(ValueError):
        fq.assess_face(image, dict(face, bbox=[700, 500, 50, 50]), POLICY)
    with pytest.raises(ValueError):
        fq.FaceImagePolicy(min_brightness=200, max_brightness=100)
