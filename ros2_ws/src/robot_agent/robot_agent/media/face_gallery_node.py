"""Opt-in SSD enrollment-gallery sync; no camera, motion or automatic activation."""

import argparse
import json
from pathlib import Path
import signal
import threading

from robot_agent.media.face_gallery_sync import FaceGalleryApi, FaceGalleryStore, GalleryChanged, GalleryAccessDenied
from robot_agent.media.face_gallery_embeddings import FaceGalleryEmbeddings, LocalEmbeddingAi
from robot_agent.media.local_media_store import StorageRootLock, validate_ssd, validate_ssd_uuid


def sync_cycle(store, embeddings=None):
    """A network ACK failure is never an AI error or an invitation to recapture."""
    try:
        manifest = store.sync()
        store.api.report(manifest, 'IMAGES_READY')
        if embeddings is not None:
            try:
                with embeddings.read(manifest['houseId']) as cached:
                    fingerprint = cached['model']['fingerprint']
            except Exception:
                store.api.report(manifest, 'ERROR', error='AI_PROCESSING_FAILED')
                raise
            store.api.report(manifest, 'READY', fingerprint=fingerprint)
        return manifest
    except (GalleryChanged, GalleryAccessDenied):
        # This includes reassignment/deletion discovered when acknowledging a
        # previously verified snapshot. Do not retain its original/derived files.
        store.invalidate()
        raise


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, help='Private JSON: backend_url, robot_id, gateway_key')
    parser.add_argument('--root', required=True, help='Separate private SSD directory, not capture storage')
    ssd = parser.add_mutually_exclusive_group(required=True)
    ssd.add_argument('--ssd-mount', help='Distinct SSD mount inside the ROS container')
    ssd.add_argument('--ssd-uuid', help='Pinned SSD filesystem UUID for a host/boot-NVMe worker')
    parser.add_argument('--poll-seconds', type=int, default=0, help='0 for one sync; otherwise 5..300')
    parser.add_argument('--embeddings', action='store_true', help='Build local embeddings; config requires ai_token')
    parser.add_argument('--local-embeddings-only', action='store_true', help='Use SSD originals without contacting VPS')
    parser.add_argument('--house-id', type=int, help='Expected House; required for local-embeddings-only')
    options = parser.parse_args(args)
    if options.poll_seconds != 0 and not 5 <= options.poll_seconds <= 300:
        parser.error('poll-seconds must be 0 or 5..300')
    if options.embeddings and options.local_embeddings_only:
        parser.error('Choose embeddings or local-embeddings-only')
    if options.local_embeddings_only and (options.house_id is None or options.house_id < 1):
        parser.error('local-embeddings-only requires a positive house-id')
    path = Path(options.config)
    if path.is_symlink() or path.stat().st_mode & 0o077:
        parser.error('Private non-symlink config (0600) required')
    config = json.loads(path.read_text())
    if options.ssd_uuid:
        validate_ssd_uuid(options.root, options.ssd_uuid)
    else:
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
        embeddings = (FaceGalleryEmbeddings(store, LocalEmbeddingAi(config['ai_token']))
                      if options.embeddings or options.local_embeddings_only else None)
        while not stop.is_set():
            try:
                if options.local_embeddings_only:
                    with embeddings.read(options.house_id) as cached:
                        print('FACE_GALLERY_EMBEDDINGS=PASS images=' + str(len(cached['images'])), flush=True)
                    if options.poll_seconds == 0:
                        return 0
                    stop.wait(options.poll_seconds)
                    continue
                manifest = sync_cycle(store, embeddings)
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
