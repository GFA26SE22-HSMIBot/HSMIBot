"""SCRFD server --quality: evidence ranking only; importable without onnxruntime or models."""
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import infer_face_server as server  # noqa: E402


def scene(face_px, blur=0, x=200, y=150):
    image = np.full((480, 640, 3), 90, dtype=np.uint8)
    patch = np.clip(np.random.default_rng(3).normal(128, 40, (35, 35)), 0, 255).astype(np.uint8)
    image[y:y + face_px, x:x + face_px] = cv2.resize(patch, (face_px, face_px),
                                                     interpolation=cv2.INTER_NEAREST)[..., None]
    if blur:
        image = cv2.GaussianBlur(image, (0, 0), blur)
    points = (np.array([[.30, .38], [.70, .38], [.50, .55], [.35, .78], [.65, .78]]) * face_px + [x, y])
    return image, {'class_id': 0, 'class': 'face', 'confidence': 0.8, 'bbox': [x, y, face_px, face_px],
                   'landmarks': points.tolist()}


def test_server_imports_without_onnxruntime():
    # The model runtime loads only inside run(); quality annotation needs numpy/OpenCV alone.
    scripts = Path(__file__).resolve().parents[1] / 'scripts'
    code = 'import sys, infer_face_server; print("onnxruntime" in sys.modules)'
    out = subprocess.run([sys.executable, '-c', code], cwd=str(scripts), capture_output=True, text=True, check=True)
    assert out.stdout.strip() == 'False'
    assert callable(server.annotate_quality)


def test_distant_face_stays_usable_for_evidence_but_blur_is_ranked_lower():
    policy = server.evidence_policy(24, 15.0)
    image, distant = scene(40)
    faces = server.annotate_quality(image, [distant], policy)
    assert faces[0]['quality']['passed'] and 'embedding' not in faces[0]
    blurred_image, blurred = scene(40, blur=4)
    server.annotate_quality(blurred_image, [blurred], policy)
    assert not blurred['quality']['passed'] and 'BLURRY' in blurred['quality']['reasons']
    assert faces[0]['quality']['score'] > blurred['quality']['score']
    _, tiny = scene(16)
    server.annotate_quality(image, [tiny], policy)
    assert 'TOO_SMALL' in tiny['quality']['reasons']


def test_unmeasurable_face_gets_no_quality_instead_of_a_guess():
    image, face = scene(60)
    face['landmarks'] = face['landmarks'][:3]
    assert server.annotate_quality(image, [face], server.evidence_policy(24, 15.0))[0]['quality'] is None
