"""Opt-in SSD enrollment-gallery sync; no camera, motion or automatic activation."""

import argparse
import json
from pathlib import Path
import signal
import threading

from robot_agent.media.face_gallery_sync import FaceGalleryApi, FaceGalleryStore
from robot_agent.media.local_media_store import StorageRootLock, validate_ssd


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, help='Private JSON: backend_url, robot_id, gateway_key')
    parser.add_argument('--root', required=True, help='Separate private SSD directory, not capture storage')
    parser.add_argument('--ssd-mount', required=True)
    parser.add_argument('--poll-seconds', type=int, default=0, help='0 for one sync; otherwise 5..300')
    options = parser.parse_args(args)
    if options.poll_seconds != 0 and not 5 <= options.poll_seconds <= 300:
        parser.error('poll-seconds must be 0 or 5..300')
    path = Path(options.config)
    if path.is_symlink() or path.stat().st_mode & 0o077:
        parser.error('Private non-symlink config (0600) required')
    config = json.loads(path.read_text())
    validate_ssd(options.root, options.ssd_mount)
    root = Path(options.root)
    root.mkdir(parents=True, mode=0o700, exist_ok=True)
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    lock = StorageRootLock(root)
    try:
        api = FaceGalleryApi(config['backend_url'], config['robot_id'], config['gateway_key'])
        store = FaceGalleryStore(root, api)
        while not stop.is_set():
            try:
                manifest = store.sync()
                print('FACE_GALLERY_SYNC=PASS ' + json.dumps({
                    'version': manifest['version'], 'images': len(manifest['images'])}), flush=True)
            except Exception as exc:
                print('FACE_GALLERY_SYNC=RETRY kind=' + type(exc).__name__, flush=True)
                if options.poll_seconds == 0:
                    return 2
            else:
                if options.poll_seconds == 0:
                    return 0
            stop.wait(options.poll_seconds)
    finally:
        lock.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
