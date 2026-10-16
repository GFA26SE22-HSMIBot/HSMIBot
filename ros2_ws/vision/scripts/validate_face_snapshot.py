"""Validate the actual saved SNAPSHOT using the isolated AI Python environment.

This subprocess never writes biometric embeddings or modifies the gallery.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import face_enrollment as fe


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", required=True, type=Path)
    parser.add_argument("--min-face-width", type=int, default=100)
    parser.add_argument("--min-face-height", type=int, default=100)
    parser.add_argument("--min-confidence", type=float, default=0.7)
    parser.add_argument("--face-input-size", type=int, choices=[320, 640], default=320)
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args()
    try:
        detector, recognizer = fe.build_sessions(args.threads)
        # extract_embedding already checks one face, >= 80x80, landmarks, and confidence.
        embedding, info = fe.extract_embedding(
            args.image, detector, recognizer,
            args.face_input_size, args.min_confidence,
        )
        x, y, w, h = info["face_bbox"]
        if w < args.min_face_width or h < args.min_face_height:
            raise ValueError(
                f"snapshot face {w}x{h} below target "
                f"{args.min_face_width}x{args.min_face_height}"
            )
        if embedding.shape != (512,):
            raise ValueError("invalid embedding dimensions")
        output = {"passed": True, "face_bbox": [x, y, w, h],
                  "face_confidence": info["face_confidence"],
                  "embedding_dimensions": 512}
        print(json.dumps(output, ensure_ascii=False))
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(json.dumps({"passed": False, "reason": str(exc)}, ensure_ascii=False))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
