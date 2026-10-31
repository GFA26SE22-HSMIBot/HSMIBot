"""SCRFD face detection for evidence selection, in the Vision venv over newline JSON.

The subprocess is infer_face_server.py with --quality: face boxes, landmarks and capture
quality only. It never loads the recognition model or a gallery and returns no embedding.
"""

from __future__ import annotations

import base64
import json
import os
import select
import subprocess
import threading

VISION = "/home/ubuntu/ros2_ws/vision"


class FaceDetectorClient:
    """One lazily started detector process; any failure kills it and the next call restarts it."""

    def __init__(self, python=None, script=None, model=None, input_size=None,
                 min_face_px=None, threads=2, popen=subprocess.Popen, environ=None):
        environ = os.environ if environ is None else environ
        self._command = [
            python or environ.get("HSMIBOT_VISION_PYTHON", f"{VISION}/.venv/bin/python"), "-u",
            script or environ.get("HSMIBOT_FACE_SERVER_SCRIPT", f"{VISION}/scripts/infer_face_server.py"),
            "--model", model or environ.get("HSMIBOT_FACE_MODEL", f"{VISION}/models/face/scrfd_500m/scrfd_500m.onnx"),
            "--threads", str(threads), "--confidence", "0.5",
            "--input-size", str(input_size or int(environ.get("HSMIBOT_EVIDENCE_FACE_INPUT_SIZE", "640"))),
            "--quality", "--quality-min-face-px",
            str(min_face_px or int(environ.get("HSMIBOT_EVIDENCE_MIN_FACE_PX", "24"))),
        ]
        if self._command[self._command.index("--input-size") + 1] not in ("320", "640"):
            raise ValueError("HSMIBOT_EVIDENCE_FACE_INPUT_SIZE must be 320 or 640")
        self._popen = popen
        self._child = None
        self._lock = threading.Lock()

    @property
    def command(self):
        return list(self._command)

    def start(self):
        """Start the detector early so its model loads while the step waits for a person."""
        with self._lock:
            self._ensure()

    def _ensure(self):
        if self._child is None or self._child.poll() is not None:
            self._child = self._popen(
                self._command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                bufsize=0, env={**os.environ, "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "2"})

    def detect(self, jpeg, timeout_seconds=5.0):
        """Faces in one JPEG: [{bbox, confidence, landmarks, quality}]; raises on any failure."""
        with self._lock:
            try:
                self._ensure()
                request = json.dumps({"jpeg_base64": base64.b64encode(jpeg).decode("ascii")}) + "\n"
                self._child.stdin.write(request.encode("ascii"))
                if not select.select([self._child.stdout], [], [], timeout_seconds)[0]:
                    raise RuntimeError("Face detector response timeout")
                line = self._child.stdout.readline()
                if not line:
                    raise RuntimeError("Face detector terminated")
                answer = json.loads(line.decode("utf-8"))
                if answer.get("status") != "SUCCEEDED" or not isinstance(answer.get("detections"), list):
                    raise RuntimeError("Face detector failed")
                return answer["detections"]
            except Exception:
                self._kill()
                raise

    def _kill(self):
        child, self._child = self._child, None
        if child is not None and child.poll() is None:
            child.kill()
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                pass

    def close(self):
        with self._lock:
            self._kill()
