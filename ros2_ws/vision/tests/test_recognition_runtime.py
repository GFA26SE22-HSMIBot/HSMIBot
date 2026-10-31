"""No model or image data: exercise safe decision policies with synthetic vectors."""
import sys
import types
from pathlib import Path

import numpy as np

# ONNX Runtime is available on Pi in vision/.venv, not necessarily on this host.
try:
    import onnxruntime  # noqa
except ImportError:
    sys.modules['onnxruntime'] = types.ModuleType('onnxruntime')

SCRIPTS = str(Path(__file__).resolve().parents[1] / 'scripts')
sys.path.insert(0, SCRIPTS)
import infer_recognition_server as server


class StubSession:
    pass


def synthetic_face(w=120, h=150, x=30, y=30):
    return {'bbox':[x,y,w,h], 'confidence':.9, 'landmarks': [[40,50],[95,50],[65,70],[42,100],[90,100]]}


def matcher(monkeypatch, scores=(.85,), experimental=False, stable=3, minwidth=80):
    import benchmark_recognition as br
    v = np.zeros(512, dtype=np.float32)
    v[0] = 1
    monkeypatch.setattr(br, 'detect_faces', lambda image, detector, size, confidence: ([synthetic_face()], 2.0))
    monkeypatch.setattr(server, 'embedding_of_face', lambda image, face, session: (v, 3.0))
    gallery = {}
    for i, score in enumerate(scores):
        exemplar = np.zeros(512, dtype=np.float32)
        exemplar[0] = score
        exemplar[1] = (1-score**2)**.5
        gallery[f'person_00{i+1}'] = np.array([exemplar]*5, dtype=np.float32)
    return server.Matcher(StubSession(), StubSession(), gallery,
                          experimental=experimental, stable_frames=stable,
                          min_width=minwidth)


def test_default_never_claims_identity(monkeypatch):
    m = matcher(monkeypatch, experimental=False)
    for _ in range(5):
        r = m.process(np.zeros((240,320,3),dtype=np.uint8))
        assert r['recognition_status']=='UNVERIFIED'
        assert r['max_cosine']==.85
        assert r['person_id'] is None
        assert r['liveness_verified'] is False


def test_experimental_known_requires_stable_frames(monkeypatch):
    m = matcher(monkeypatch, experimental=True)
    img=np.zeros((240,320,3),dtype=np.uint8)
    assert m.process(img)['recognition_status']=='UNVERIFIED'
    assert m.process(img)['recognition_status']=='UNVERIFIED'
    r=m.process(img)
    assert r['recognition_status']=='KNOWN'
    assert r['person_id']=='person_001'


def test_experimental_unknown_requires_stability(monkeypatch):
    m = matcher(monkeypatch, scores=(.05,),experimental=True)
    img=np.zeros((240,320,3),dtype=np.uint8)
    assert m.process(img)['recognition_status']=='UNVERIFIED'
    assert m.process(img)['recognition_status']=='UNVERIFIED'
    assert m.process(img)['recognition_status']=='UNKNOWN'


def test_ambiguous_remains_unverified(monkeypatch):
    m=matcher(monkeypatch,scores=(.55,),experimental=True)
    for _ in range(5):
        r=m.process(np.zeros((240,320,3),dtype=np.uint8))
        assert r['recognition_status']=='UNVERIFIED'
        assert r['reason']=='AMBIGUOUS_SCORE'


def test_too_small_clears_consecutive_match(monkeypatch):
    m=matcher(monkeypatch,experimental=True)
    img=np.zeros((240,320,3),dtype=np.uint8)
    m.process(img)
    import benchmark_recognition as br
    monkeypatch.setattr(br,'detect_faces', lambda *a: ([synthetic_face(w=50)], 2.0))
    r=m.process(img)
    assert r['recognition_status']=='UNVERIFIED'
    assert r['reason']=='LOW_RESOLUTION'
    monkeypatch.setattr(br,'detect_faces', lambda *a: ([synthetic_face()],2.0))
    assert m.process(img)['recognition_status']=='UNVERIFIED'


def test_gallery_empty_is_unverified(monkeypatch):
    m=matcher(monkeypatch,scores=(), experimental=True)
    r=m.process(np.zeros((240,320,3),dtype=np.uint8))
    assert r['reason']=='GALLERY_EMPTY'
    assert r['recognition_status']=='UNVERIFIED'


def test_no_face_is_unverified(monkeypatch):
    m=matcher(monkeypatch,experimental=True)
    import benchmark_recognition as br
    monkeypatch.setattr(br,'detect_faces', lambda *a: ([], 3.0))
    r=m.process(np.zeros((240,320,3),dtype=np.uint8))
    assert r['face_count']==0
    assert r['reason']=='NO_FACE'
    assert r['max_cosine'] is None


def test_weak_best_second_margin_remains_unverified(monkeypatch):
    m=matcher(monkeypatch,scores=(.82,.81),experimental=True)
    for _ in range(4):
        r=m.process(np.zeros((240,320,3),dtype=np.uint8))
    assert r['reason']=='AMBIGUOUS_SCORE'
    assert r['recognition_status']=='UNVERIFIED'


def textured(blur=0):
    """Frame with detail inside synthetic_face()'s box, optionally blurred."""
    import cv2
    rng = np.random.default_rng(3)
    image = np.full((240, 320, 3), 90, dtype=np.uint8)
    patch = cv2.resize(np.clip(rng.normal(128, 40, (30, 24)), 0, 255).astype(np.uint8), (120, 150),
                       interpolation=cv2.INTER_NEAREST)
    image[30:180, 30:150] = patch[..., None]
    return cv2.GaussianBlur(image, (0, 0), blur) if blur else image


def gated(monkeypatch, experimental=True):
    import face_image_quality as fq
    m = matcher(monkeypatch, experimental=experimental)
    m.quality_policy = fq.FaceImagePolicy()
    return m


def test_quality_gate_never_embeds_a_rejected_face(monkeypatch):
    m = gated(monkeypatch)

    def no_embedding(*args):
        raise AssertionError('a face rejected by the quality gate must not be embedded')
    monkeypatch.setattr(server, 'embedding_of_face', no_embedding)
    r = m.process(textured(blur=4))
    assert r['quality_gate'] is True
    assert r['reason'] == 'INSUFFICIENT_QUALITY'
    assert 'BLURRY' in r['quality']['reasons'] and r['quality']['passed'] is False
    assert r['recognition_status'] == 'UNVERIFIED' and r['person_id'] is None
    assert r['max_cosine'] is None and r['candidate_person_id'] is None and r['frame_match'] is None


def test_quality_gate_passes_sharp_face_with_its_own_frame_match(monkeypatch):
    m = gated(monkeypatch)
    r = m.process(textured())
    assert r['quality']['passed'] and r['frame_match'] == 'KNOWN'
    assert r['candidate_person_id'] == 'person_001' and r['frame_seq'] == 1


def test_blurred_frame_breaks_the_temporal_streak(monkeypatch):
    m = gated(monkeypatch)
    sharp, blurred = textured(), textured(blur=4)
    assert [m.process(i)['recognition_status'] for i in (sharp, sharp, blurred, sharp, sharp)] == ['UNVERIFIED'] * 5
    assert m.process(sharp)['recognition_status'] == 'KNOWN'


def test_without_policy_payload_marks_gate_off(monkeypatch):
    r = matcher(monkeypatch).process(np.zeros((240, 320, 3), dtype=np.uint8))
    assert r['quality_gate'] is False and r['quality'] is None
    assert r['max_cosine'] == .85
