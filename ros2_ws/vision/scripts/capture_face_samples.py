"""Capture face snapshots via Robot Agent, optionally gated by live SCRFD and saved-image verification.

Run with /usr/bin/python3 inside ROS 2 Humble Docker, NOT AI .venv.
Legacy --count / --output behavior is unchanged unless --quality-gate is set.
No identity decision, gallery edit, or liveness assessment is performed.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import time
import uuid
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from face_quality_rules import QualityPolicy, assess_frame

VISION = Path("/home/ubuntu/ros2_ws/vision")
AI_PYTHON = VISION / ".venv/bin/python"
SNAPSHOT_CHECKER = VISION / "scripts/validate_face_snapshot.py"


class SnapshotClient(Node):
    def __init__(self, quality_gate: bool = False):
        super().__init__("face_enrollment_snapshot_client")
        self.publisher = self.create_publisher(String, "/robot_agent/step_request", 10)
        self.subscription = self.create_subscription(
            String, "/robot_agent/step_result", self.on_result, 10
        )
        self._pending_key = None
        self._pending_result = None
        self._face = None
        self._frame_seq = 0
        self._last_stamp = None
        if quality_gate:
            self.vision_subscription = self.create_subscription(
                String, "/robot_agent/vision/face_detections", self.on_face, 10
            )

    def on_result(self, message):
        try:
            data = json.loads(message.data)
            if (isinstance(data, dict) and
                    (data.get("workflow_id"), data.get("step_id")) == self._pending_key):
                self._pending_result = data
        except (json.JSONDecodeError, TypeError):
            pass

    def on_face(self, message):
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict):
                return
            stamp = data.get("camera_stamp")
            if not isinstance(stamp, dict):
                return  # Never count unidentifiable frames toward a stable streak.
            key = (stamp.get("sec"), stamp.get("nanosec"))
            if key[0] is None or key[1] is None or key == self._last_stamp:
                return
            self._last_stamp = key
            self._frame_seq += 1
            self._face = data
        except (json.JSONDecodeError, TypeError):
            pass

    def wait_quality(self, policy: QualityPolicy, stable_frames: int, timeout: float):
        deadline = time.monotonic() + timeout
        last_seq = self._frame_seq
        consecutive = 0
        last_note = 0.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.25)
            if self._frame_seq != last_seq:
                last_seq = self._frame_seq
                good, reason = assess_frame(self._face, policy)
                consecutive = consecutive + 1 if good else 0
                print(
                    f"FACE QUALITY: {'PASS' if good else 'WAIT'} "
                    f"({consecutive}/{stable_frames}) — {reason}",
                    flush=True,
                )
                if consecutive >= stable_frames:
                    return
                last_note = time.monotonic()
            elif time.monotonic() - last_note > 5:
                print("WAIT: no new SCRFD frames yet", flush=True)
                last_note = time.monotonic()
        raise TimeoutError("Quality gate timeout; adjust distance or face pose")

    def capture(self, timeout_seconds: float) -> str:
        deadline = time.monotonic() + timeout_seconds
        while self.publisher.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise TimeoutError("Robot Agent not subscribed to /step_request")
            rclpy.spin_once(self, timeout_sec=0.2)

        nonce = uuid.uuid4().hex[:16]
        workflow_id = f"wf-face-enroll-{nonce}"
        step_id = f"snapshot-{nonce}"
        request = {
            "workflow_id": workflow_id,
            "step_id": step_id,
            "type": "EXECUTE_ACTION",
            "action": "CAPTURE_MEDIA",
            "params": {"mode": "SNAPSHOT"},
        }
        self._pending_key = (workflow_id, step_id)
        self._pending_result = None
        try:
            self.publisher.publish(String(data=json.dumps(request)))
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.2)
                result = self._pending_result
                if result is None:
                    continue
                if result.get("status") != "SUCCEEDED":
                    raise RuntimeError(f"Snapshot failed: {result.get('error')}")
                output = result.get("output") or {}
                path = output.get("file_path")
                if not isinstance(path, str) or not Path(path).is_file():
                    raise RuntimeError(f"Snapshot output invalid: {output}")
                return path
            raise TimeoutError(f"Timed out waiting for snapshot {workflow_id}")
        finally:
            self._pending_key = None
            self._pending_result = None


def validate_snapshot(path: str, args) -> tuple[bool, str]:
    command = [
        str(AI_PYTHON), str(SNAPSHOT_CHECKER),
        "--image", path,
        "--min-face-width", str(args.min_face_width),
        "--min-face-height", str(args.min_face_height),
        "--min-confidence", str(args.min_confidence),
        "--face-input-size", str(args.face_input_size),
        "--threads", str(args.threads),
    ]
    completed = subprocess.run(
        command, capture_output=True, text=True, timeout=60, check=False,
    )
    try:
        record = json.loads(completed.stdout.strip())
    except json.JSONDecodeError:
        raise RuntimeError(
            f"Snapshot validator failed (exit {completed.returncode}): "
            f"{completed.stderr.strip()[-500:]}"
        ) from None
    return completed.returncode == 0 and record.get("passed") is True, str(record)


def save_manifest(path: Path, files: list[str]):
    path.parent.mkdir(parents=True, exist_ok=True)
    old_umask = os.umask(0o077)
    try:
        path.write_text("\n".join(files) + "\n", encoding="utf-8")
        os.chmod(path, 0o600)
    finally:
        os.umask(old_umask)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--timeout-seconds", type=float, default=12)
    parser.add_argument("--output", type=Path, default=Path("/tmp/hsmibot-face-samples.txt"))
    parser.add_argument("--quality-gate", action="store_true")
    parser.add_argument("--gate-timeout", type=float, default=45)
    parser.add_argument("--stable-frames", type=int, default=3)
    parser.add_argument("--min-face-width", type=int, default=100)
    parser.add_argument("--min-face-height", type=int, default=100)
    parser.add_argument("--min-confidence", type=float, default=0.7)
    parser.add_argument("--margin", type=int, default=4)
    parser.add_argument("--max-capture-retries", type=int, default=3)
    parser.add_argument("--face-input-size", type=int, choices=[320, 640], default=320)
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args()
    if not (1 <= args.count <= 20 and args.timeout_seconds > 0 and
            args.gate_timeout > 0 and args.stable_frames >= 1 and
            args.min_face_width >= 80 and args.min_face_height >= 80 and
            0 < args.min_confidence <= 1 and args.margin >= 0 and
            args.max_capture_retries >= 1 and 1 <= args.threads <= 4):
        parser.error("Invalid capture/quality arguments")
    if args.quality_gate and (not AI_PYTHON.is_file() or not SNAPSHOT_CHECKER.is_file()):
        parser.error(f"AI Python or snapshot checker missing under {VISION}")

    policy = QualityPolicy(args.min_face_width, args.min_face_height,
                           args.min_confidence, args.margin)
    rclpy.init()
    node = SnapshotClient(args.quality_gate)
    files = []
    try:
        for i in range(args.count):
            input(
                f"[{i + 1}/{args.count}] Position one consented face "
                "and press Enter to start capture..."
            )
            for attempt in range(1, args.max_capture_retries + 1):
                if args.quality_gate:
                    print(f"WAITING for {args.stable_frames} stable SCRFD frames", flush=True)
                    node.wait_quality(policy, args.stable_frames, args.gate_timeout)
                photo = node.capture(args.timeout_seconds)
                if not args.quality_gate:
                    files.append(photo)
                    print("CAPTURED:", photo, flush=True)
                    break
                passed, detail = validate_snapshot(photo, args)
                if passed:
                    files.append(photo)
                    print("ACCEPTED:", photo, detail, flush=True)
                    break
                print(
                    f"REJECTED SNAPSHOT (attempt {attempt}/{args.max_capture_retries}): "
                    f"{detail}", flush=True,
                )
                if attempt == args.max_capture_retries:
                    raise RuntimeError("Capture retries exhausted; no bad image added to manifest")
        save_manifest(args.output, files)
        print("SAVED IMAGE PATHS:", args.output, flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
