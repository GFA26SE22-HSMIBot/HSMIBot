"""Local, research-only face enrollment and comparison for GFA26SE22-HSMIBot.

Requires the adjacent benchmark_recognition.py and existing AI venv.  Stores
only embeddings and model fingerprints, not source photos.  Does not claim
identity: no KNOWN/UNKNOWN threshold is configured or calibrated.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
from pathlib import Path

import cv2
import numpy as np

import benchmark_recognition as br

GALLERY = br.VISION / "private/face_gallery"
PERSON_ID_RE = re.compile(r"^[a-z][a-z0-9_-]{1,39}$")
PIPELINE_VERSION = 1
MIN_IMAGES = 5
MAX_IMAGES = 20
MIN_FACE_W = 80
MIN_FACE_H = 80


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def validate_person_id(person_id: str) -> None:
    if not PERSON_ID_RE.fullmatch(person_id):
        raise ValueError(
            "person-id must be a pseudonym with 2-40 lowercase letters, "
            "numbers, _ or -, starting with a letter"
        )


def private_gallery() -> Path:
    GALLERY.mkdir(parents=True, exist_ok=True, mode=0o700)
    os.chmod(GALLERY, 0o700)
    return GALLERY


def extract_embedding(
    image_path: Path,
    detector,
    recognizer,
    face_input_size: int,
    face_confidence: float,
) -> tuple[np.ndarray, dict]:
    if not image_path.is_file():
        raise FileNotFoundError(str(image_path))
    image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError(f"Cannot decode image: {image_path}")
    faces, detection_ms = br.detect_faces(
        image, detector, face_input_size, face_confidence
    )
    if len(faces) != 1:
        raise ValueError(
            f"Image {image_path.name}: exactly one face required, got {len(faces)}"
        )
    face = faces[0]
    x, y, width, height = face["bbox"]
    if width < MIN_FACE_W or height < MIN_FACE_H:
        raise ValueError(
            f"Image {image_path.name}: face {width}x{height} too small "
            f"(minimum {MIN_FACE_W}x{MIN_FACE_H})"
        )
    landmarks = np.asarray(face["landmarks"], dtype=np.float32)
    if landmarks.shape != (5, 2) or not np.isfinite(landmarks).all():
        raise ValueError(f"Image {image_path.name}: invalid face landmarks")
    if not (
        0 <= landmarks[:, 0].min()
        and landmarks[:, 0].max() < image.shape[1]
        and 0 <= landmarks[:, 1].min()
        and landmarks[:, 1].max() < image.shape[0]
    ):
        raise ValueError(f"Image {image_path.name}: face landmarks outside image")
    # These geometry checks are limited safeguards, NOT liveness or pose tests.
    if not (
        landmarks[0, 0] < landmarks[1, 0]
        and landmarks[3, 0] < landmarks[4, 0]
        and landmarks[:2, 1].mean() < landmarks[3:, 1].mean()
    ):
        raise ValueError(f"Image {image_path.name}: inconsistent landmarks")
    aligned = br.align_face(image, landmarks)
    embedding, timings = br.embed(aligned, recognizer, runs=1)
    return embedding, {
        "file": image_path.name,
        "face_bbox": [int(x), int(y), int(width), int(height)],
        "face_confidence": round(float(face["confidence"]), 4),
        "detection_ms": round(float(detection_ms), 2),
        "embedding_ms": round(float(np.mean(timings)), 2),
    }


def analyze_matrix(embeddings: np.ndarray) -> dict:
    similarity = embeddings @ embeddings.T
    upper = similarity[np.triu_indices(embeddings.shape[0], k=1)]
    if not len(upper):
        return {"pair_count": 0}
    return {
        "pair_count": int(len(upper)),
        "min_cosine": round(float(upper.min()), 4),
        "mean_cosine": round(float(upper.mean()), 4),
        "max_cosine": round(float(upper.max()), 4),
    }


def build_sessions(threads: int):
    return br.session(br.FACE_MODEL, threads), br.session(br.RECO_MODEL, threads)


def enroll(args) -> dict:
    validate_person_id(args.person_id)
    if not (args.consent_confirmed and args.same_person_confirmed):
        raise ValueError(
            "Enrollment requires explicit consent and confirmation that "
            "all images show the same person"
        )
    images = [Path(image) for image in args.images]
    if not MIN_IMAGES <= len(images) <= MAX_IMAGES:
        raise ValueError(f"Enrollment requires {MIN_IMAGES}-{MAX_IMAGES} images")

    # Reject duplicate contents even if filenames differ.
    digests = [sha256_file(path) for path in images]
    if len(digests) != len(set(digests)):
        raise ValueError("Duplicate image content detected")

    target = GALLERY / f"{args.person_id}.npz"
    if target.exists():
        raise FileExistsError(f"Enrollment exists; refusing to overwrite: {target}")
    detector, recognizer = build_sessions(args.threads)
    vectors, details = [], []
    for image in images:
        vector, info = extract_embedding(
            image, detector, recognizer, args.face_input_size,
            args.face_confidence
        )
        vectors.append(vector)
        details.append(info)
    vectors = np.stack(vectors).astype(np.float32)
    if not np.isfinite(vectors).all() or vectors.shape != (len(images), 512):
        raise RuntimeError("Invalid enrollment embeddings")
    quality_summary = analyze_matrix(vectors)
    model_hash = sha256_file(br.RECO_MODEL)
    detector_hash = sha256_file(br.FACE_MODEL)

    private_gallery()
    # O_EXCL avoids overwriting existing biometric records.
    old_umask = os.umask(0o077)
    fd = None
    created = False
    try:
        fd = os.open(str(target), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        created = True
        with os.fdopen(fd, "wb") as dst:
            fd = None
            np.savez_compressed(
                dst,
                embeddings=vectors,
                recognizer_sha256=np.array(model_hash),
                detector_sha256=np.array(detector_hash),
                pipeline_version=np.array(PIPELINE_VERSION, dtype=np.int32),
            )
    except BaseException:
        if fd is not None:
            os.close(fd)
        if created and target.exists():
            target.unlink()
        raise
    finally:
        os.umask(old_umask)

    return {
        "operation": "enroll",
        "person_id": args.person_id,
        "status": "ENROLLED_NOT_VERIFIED",
        "sample_count": len(images),
        "individual_sample_quality": details,
        "within_person_similarity": quality_summary,
        "gallery_file": str(target),
        "model_sha256": model_hash,
        "privacy": "Only embeddings stored; source photos remain at their original locations",
        "warning": "No identity threshold, liveness, or cross-person testing has been completed",
    }


def read_record(path: Path, recognizer_hash: str, detector_hash: str):
    with np.load(str(path), allow_pickle=False) as record:
        vectors = np.array(record["embeddings"], dtype=np.float32)
        reco = str(record["recognizer_sha256"].item())
        det = str(record["detector_sha256"].item())
        version = int(record["pipeline_version"].item())
    if (version != PIPELINE_VERSION or reco != recognizer_hash
            or det != detector_hash):
        raise ValueError(f"Incompatible model/pipeline fingerprint: {path.name}")
    if (vectors.ndim != 2 or vectors.shape[1] != 512
            or len(vectors) < MIN_IMAGES or not np.isfinite(vectors).all()):
        raise ValueError(f"Invalid gallery embedding matrix: {path.name}")
    norms = np.linalg.norm(vectors, axis=1)
    if not np.allclose(norms, 1.0, atol=1e-3):
        raise ValueError(f"Invalid gallery embedding norms: {path.name}")
    return vectors


def probe(args) -> dict:
    gallery = GALLERY
    files = sorted(gallery.glob("*.npz")) if gallery.is_dir() else []
    if not files:
        raise RuntimeError("Gallery is empty; enroll a consented person first")
    detector, recognizer = build_sessions(args.threads)
    query, details = extract_embedding(
        args.image, detector, recognizer, args.face_input_size,
        args.face_confidence
    )
    reco_hash = sha256_file(br.RECO_MODEL)
    det_hash = sha256_file(br.FACE_MODEL)
    scores = []
    for record in files:
        vectors = read_record(record, reco_hash, det_hash)
        sims = vectors @ query
        scores.append({
            "person_id": record.stem,
            "max_cosine": round(float(sims.max()), 4),
            "mean_cosine": round(float(sims.mean()), 4),
            "template_count": len(vectors),
        })
    scores.sort(key=lambda x: x["max_cosine"], reverse=True)
    return {
        "operation": "probe", "status": "UNVERIFIED",
        "probe_face": details,
        "candidates": scores,
        "warning": "Similarity is for calibration only; no KNOWN/UNKNOWN decision",
    }


def list_gallery(args) -> dict:
    items = []
    for path in sorted(GALLERY.glob("*.npz")) if GALLERY.is_dir() else []:
        with np.load(str(path), allow_pickle=False) as record:
            samples = int(record["embeddings"].shape[0])
        items.append({"person_id": path.stem, "samples": samples})
    return {"operation": "list", "gallery": items}


def remove(args) -> dict:
    validate_person_id(args.person_id)
    if not args.confirm_delete:
        raise ValueError("Pass --confirm-delete to delete the biometric record")
    target = GALLERY / f"{args.person_id}.npz"
    if not target.is_file():
        raise FileNotFoundError(str(target))
    target.unlink()
    return {"operation": "delete", "person_id": args.person_id, "deleted": True}


def add_common_flags(parser):
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--face-input-size", type=int, choices=(320, 640), default=320)
    parser.add_argument("--face-confidence", type=float, default=0.7)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    enroll_parser = sub.add_parser("enroll", help="Enroll 5-20 consented photos")
    enroll_parser.add_argument("--person-id", required=True)
    enroll_parser.add_argument("--images", nargs="+", required=True)
    enroll_parser.add_argument("--consent-confirmed", action="store_true")
    enroll_parser.add_argument("--same-person-confirmed", action="store_true")
    add_common_flags(enroll_parser)
    probe_parser = sub.add_parser("probe", help="Compare without deciding identity")
    probe_parser.add_argument("--image", type=Path, required=True)
    add_common_flags(probe_parser)
    sub.add_parser("list", help="List local pseudonym records")
    remove_parser = sub.add_parser("delete", help="Delete one enrollment record")
    remove_parser.add_argument("--person-id", required=True)
    remove_parser.add_argument("--confirm-delete", action="store_true")
    args = parser.parse_args()
    if getattr(args, "threads", 2) < 1:
        parser.error("--threads must be >= 1")
    if not 0 < getattr(args, "face_confidence", 0.7) <= 1:
        parser.error("--face-confidence must be in (0, 1]")
    os.umask(0o077)
    commands = {"enroll": enroll, "probe": probe,
                "list": list_gallery, "delete": remove}
    try:
        result = commands[args.command](args)
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        parser.exit(2, f"ERROR: {exc}\n")
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
