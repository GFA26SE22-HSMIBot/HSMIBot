"""Opt-in stationary camera acceptance: local AI -> SSD JPEG -> VPS Media.

Does not publish motion, Mission, StepResult or navigation commands.
"""

import argparse
import json
import math
from pathlib import Path
import signal
import threading
import time
import urllib.request

from robot_agent.adapters.media_upload import MediaUploader, _NoRedirect
from robot_agent.media.capture_api_client import CaptureApiClient
from robot_agent.media.face_capture import FaceCapture
from robot_agent.media.local_media_store import LocalMediaStore, StorageRootLock, validate_ssd
from robot_agent.media.media_journal import MediaJournal


class LocalAi:
    def __init__(self, token):
        if not isinstance(token, str) or not token.strip() or any(c in token for c in '\r\n'):
            raise ValueError('AI service token required')
        self.token = token
        self.open = urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoRedirect()).open

    def count(self, jpeg):
        request = urllib.request.Request('http://127.0.0.1:8100/v1/faces/analyze', data=jpeg,
                                         headers={'Authorization': 'Bearer ' + self.token,
                                                  'Content-Type': 'image/jpeg'})
        with self.open(request, timeout=10) as response:
            raw = response.read(1048577)
        if len(raw) > 1048576:
            raise ValueError('AI response too large')
        faces = json.loads(raw)['faces']
        if not isinstance(faces, list):
            raise ValueError('Invalid AI response')
        count = 0
        for face in faces:
            score = float(face['det_score'])
            if not math.isfinite(score) or not 0 <= score <= 1:
                raise ValueError('Invalid detection score')
            count += score >= 0.65
        return count


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, help='Private JSON file, mode 0600')
    parser.add_argument('--root', required=True)
    parser.add_argument('--ssd-mount', required=True)
    parser.add_argument('--seconds', type=int, default=180)
    parser.add_argument('--max-captures', type=int, default=1)
    options = parser.parse_args(args)
    if not 1 <= options.seconds <= 3600 or not 1 <= options.max_captures <= 10:
        parser.error('Acceptance is bounded: seconds 1..3600, captures 1..10')
    config_path = Path(options.config)
    if config_path.is_symlink() or config_path.stat().st_mode & 0o077:
        parser.error('Config must be private and not a symlink')
    config = json.loads(config_path.read_text())
    validate_ssd(options.root, options.ssd_mount)
    uploader = MediaUploader(config['backend_url'], config['robot_id'], config['gateway_key'], attempts=1)
    api = CaptureApiClient(uploader._origin, uploader._robot_id, uploader._key)
    ai = LocalAi(config['ai_token'])
    root = Path(options.root)
    root.mkdir(parents=True, mode=0o700, exist_ok=True)
    lock = StorageRootLock(root)
    journal = camera = node = spin = None
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    summary = {'frames': 0, 'face_frames': 0, 'errors': 0, 'completed': 0}
    try:
        store = LocalMediaStore(root)
        journal = MediaJournal(root)
        journal.bind_backend(uploader._origin, uploader._robot_id)
        worker = FaceCapture(api, journal, store, uploader)
        import rclpy
        from rclpy.node import Node
        from robot_agent.adapters.ros_camera import RosCameraAdapter
        rclpy.init(args=[])
        node = Node('face_capture_acceptance', enable_rosout=False, start_parameter_services=False)
        camera = RosCameraAdapter(node)
        spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spin.start()
        print('FACE_CAPTURE=READY camera=/aurora/rgb/image_raw max_captures=' + str(options.max_captures), flush=True)
        deadline, heartbeat = time.monotonic() + options.seconds, 0
        while not stop.is_set() and time.monotonic() < deadline:
            try:
                worker.pump()
                events = worker.events()
                summary['completed'] = sum(e[1] == 'DONE' for e in events)
                if len(events) >= options.max_captures and summary['completed'] == len(events):
                    break
                if len(events) < options.max_captures:
                    frame = camera.fresh_jpeg(timeout_seconds=5)
                    count = ai.count(frame['jpeg'])
                    summary['frames'] += 1
                    summary['face_frames'] += int(count > 0)
                    identity = worker.observe(frame['jpeg'], count)
                    if identity:
                        print('FACE_CAPTURE=LOCAL_STORED request_id=' + identity, flush=True)
            except Exception as exc:
                summary['errors'] += 1
                # Never log raw HTTP bodies, credentials, images or biometric outputs.
                print('FACE_CAPTURE=RETRY kind=' + type(exc).__name__, flush=True)
            if time.monotonic() >= heartbeat:
                print('FACE_CAPTURE=HEARTBEAT ' + json.dumps(summary), flush=True)
                heartbeat = time.monotonic() + 15
            stop.wait(1)
        print('FACE_CAPTURE=SUMMARY ' + json.dumps(summary), flush=True)
        return 0 if summary['completed'] >= options.max_captures else 2
    finally:
        if camera:
            camera.close()
        if node:
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()
            if spin:
                spin.join(timeout=10)
            node.destroy_node()
        if journal:
            journal.close()
        lock.close()


if __name__ == '__main__':
    raise SystemExit(main())
