"""Unit tests for Face Enrollment V1 storage and matching (no models needed)."""
from __future__ import annotations

import argparse
import importlib.util
import sys
import types
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "scripts"))
# Pure storage tests do not need native ONNXRuntime on a development computer.
if "onnxruntime" not in sys.modules:
    try:
        import onnxruntime  # noqa: F401
    except ImportError:
        sys.modules["onnxruntime"] = types.ModuleType("onnxruntime")

import face_enrollment as fe


def setup_fake(tmp_path, monkeypatch):
    monkeypatch.setattr(fe, "GALLERY", tmp_path / "private/face_gallery")
    dummy = tmp_path / "fake_model.onnx"
    dummy.write_bytes(b"test-only-model")
    monkeypatch.setattr(fe.br, "FACE_MODEL", dummy)
    monkeypatch.setattr(fe.br, "RECO_MODEL", dummy)
    monkeypatch.setattr(fe, "build_sessions", lambda _: (object(), object()))
    monkeypatch.setattr(fe, "extract_embedding", lambda *args: (
        np.ones(512, dtype=np.float32) / np.sqrt(512),
        {"file": args[0].name, "face_bbox": [0, 0, 120, 140]},
    ))
    images = []
    for i in range(5):
        path = tmp_path / f"image{i}.jpg"
        path.write_bytes(f"fake-photo-{i}".encode())
        images.append(path)
    return images


def test_enrollment_and_probe(tmp_path, monkeypatch):
    images = setup_fake(tmp_path, monkeypatch)
    args = argparse.Namespace(person_id="person_001", images=images,
                              consent_confirmed=True, same_person_confirmed=True,
                              threads=2, face_input_size=320, face_confidence=0.7)
    res = fe.enroll(args)
    assert res["status"] == "ENROLLED_NOT_VERIFIED"
    assert res["sample_count"] == 5
    target = fe.GALLERY / "person_001.npz"
    assert target.exists()
    assert (target.stat().st_mode & 0o777) == 0o600
    assert (fe.GALLERY.stat().st_mode & 0o777) == 0o700
    candidates = fe.probe(argparse.Namespace(
        image=images[0], threads=2, face_input_size=320,
        face_confidence=0.7))
    assert candidates["status"] == "UNVERIFIED"
    assert candidates["candidates"][0]["person_id"] == "person_001"
    assert candidates["candidates"][0]["max_cosine"] == pytest.approx(1.0)
    assert fe.list_gallery(None)["gallery"] == [
        {"person_id": "person_001", "samples": 5}]


def test_requires_consent(tmp_path, monkeypatch):
    images = setup_fake(tmp_path, monkeypatch)
    with pytest.raises(ValueError, match="consent"):
        fe.enroll(argparse.Namespace(person_id="person_001", images=images,
                                    consent_confirmed=False,
                                    same_person_confirmed=True))
    assert not fe.GALLERY.exists()


def test_duplicate_images_rejected(tmp_path, monkeypatch):
    images = setup_fake(tmp_path, monkeypatch)
    images[4].write_bytes(images[0].read_bytes())
    with pytest.raises(ValueError, match="Duplicate"):
        fe.enroll(argparse.Namespace(person_id="person_001", images=images,
                                    consent_confirmed=True,
                                    same_person_confirmed=True))
    assert not fe.GALLERY.exists()


def test_existing_record_not_overwritten(tmp_path, monkeypatch):
    images = setup_fake(tmp_path, monkeypatch)
    fe.GALLERY.mkdir(parents=True)
    dest = fe.GALLERY / "person_001.npz"
    dest.write_bytes(b"pre-existing")
    with pytest.raises(FileExistsError):
        fe.enroll(argparse.Namespace(person_id="person_001", images=images,
                                    consent_confirmed=True,
                                    same_person_confirmed=True,
                                    threads=2, face_input_size=320,
                                    face_confidence=0.7))
    assert dest.read_bytes() == b"pre-existing"


def test_delete_requires_confirmation(tmp_path, monkeypatch):
    images = setup_fake(tmp_path, monkeypatch)
    fe.GALLERY.mkdir(parents=True)
    (fe.GALLERY / "person_001.npz").write_bytes(b"test")
    with pytest.raises(ValueError, match="confirm-delete"):
        fe.remove(argparse.Namespace(person_id="person_001", confirm_delete=False))
    assert (fe.GALLERY / "person_001.npz").exists()
    result = fe.remove(argparse.Namespace(person_id="person_001", confirm_delete=True))
    assert result["deleted"] is True
    assert not (fe.GALLERY / "person_001.npz").exists()


def test_reject_path_traversal():
    for val in ("../private", "a/../../x", "a b", ".", "a"):
        with pytest.raises(ValueError):
            fe.validate_person_id(val)
