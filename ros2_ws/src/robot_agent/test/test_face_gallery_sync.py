"""Real HTTP gallery transfer and filesystem publication/recovery boundaries."""

import copy
import hashlib
from http.client import IncompleteRead
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import socket
import threading
from types import SimpleNamespace
import urllib.error

import pytest

from robot_agent.media.face_gallery_sync import (
    FaceGalleryApi, FaceGalleryStore, GalleryAccessDenied, GalleryChanged, validate_manifest,
)
from robot_agent.media.local_media_store import StorageRootLock


def manifest(blobs, house=10):
    entries = []
    for identity, data in sorted(blobs.items()):
        digest = hashlib.sha256(data).hexdigest()
        entries.append({'imageId': identity, 'faceProfileId': 2, 'houseMemberId': 3,
                        'fileName': f'house-{house}_member-3_profile-2_image-{identity}_{digest}.jpg',
                        'contentType': 'image/jpeg', 'sizeBytes': len(data), 'sha256': digest,
                        'width': 640, 'height': 480})
    canonical = f'face-gallery-v1|9|{house}\n' + ''.join(
        f"{i['fileName']}|{i['contentType']}|{i['sizeBytes']}|{i['width']}|{i['height']}\n" for i in entries)
    return {'schemaVersion': 1, 'robotId': 9, 'houseId': house,
            'version': hashlib.sha256(canonical.encode()).hexdigest(), 'images': entries}


@pytest.fixture
def setup(tmp_path):
    state = {'blobs': {7: b'\xff\xd8enrolled-JPEG\xff\xd9'}, 'house': 10, 'deny': False,
             'fault': None, 'downloads': 0, 'change_after_image': False}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            if self.headers.get('X-Robot-Gateway-Key') != 'fixture-key' or state['deny']:
                self.send_error(403)
                return
            current = manifest(state['blobs'], state['house'])
            if self.path == '/api/gateway/robots/9/face-gallery':
                data = json.dumps({'data': current}).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            identity = int(self.path.split('/images/')[1].split('/')[0])
            assert self.path == (f'/api/gateway/robots/9/face-gallery/images/{identity}/content'
                                 f"?version={current['version']}")
            state['downloads'] += 1
            if state['fault'] in ('server', 'changed'):
                self.send_error(500 if state['fault'] == 'server' else 409)
                return
            data = state['blobs'][identity]
            self.send_response(200)
            self.send_header('Content-Type', 'text/plain' if state['fault'] == 'mime' else 'image/jpeg')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            if state['fault'] == 'corrupt':
                data = b'x' * len(data)
            if state['fault'] == 'disconnect':
                self.wfile.write(data[:len(data)//2])
                self.wfile.flush()
                self.connection.shutdown(socket.SHUT_RDWR)
                self.connection.close()
                return
            self.wfile.write(data)
            if state['change_after_image']:
                state['blobs'] = {}

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    root = tmp_path / 'gallery'
    if os.name == 'nt':
        # Full SHA-256 filenames + pytest's long test names exceed legacy MAX_PATH.
        root = Path('\\\\?\\' + str(root))
    root.mkdir(mode=0o700)
    api = FaceGalleryApi(f'http://127.0.0.1:{server.server_port}', 9, 'fixture-key')
    lock = StorageRootLock(root)
    store = FaceGalleryStore(root, api)
    yield state, store, api
    lock.close()
    server.shutdown()
    server.server_close()
    thread.join(timeout=3)


def test_complete_authenticated_snapshot_is_reused_without_redownload(setup):
    state, store, _ = setup
    first = store.sync()
    with store.read(10) as (saved, paths):
        assert saved == first
        assert paths[0].read_bytes() == state['blobs'][7]
        assert paths[0].name == first['images'][0]['fileName']
        if os.name != 'nt':
            assert paths[0].stat().st_mode & 0o077 == 0
    store.sync()
    assert state['downloads'] == 1
    with pytest.raises(ValueError):
        with store.read(11):
            pass


@pytest.mark.parametrize('fault', ['server', 'disconnect', 'corrupt', 'mime'])
def test_incomplete_or_invalid_download_preserves_previous_gallery(setup, fault):
    state, store, _ = setup
    original = store.sync()
    state['blobs'][8] = b'\xff\xd8another-registration\xff\xd9'
    state['fault'] = fault
    with pytest.raises((ValueError, OSError, RuntimeError, IncompleteRead)):
        store.sync()
    with store.read(10) as (saved, paths):
        assert saved == original and len(paths) == 1
    assert not list(store.root.glob('download-*'))
    assert not list(store.root.rglob('*.part'))
    state['fault'] = None
    assert len(store.sync()['images']) == 2


def test_manifest_change_during_download_does_not_publish_stale_gallery(setup):
    state, store, _ = setup
    state['change_after_image'] = True
    with pytest.raises(GalleryChanged):
        store.sync()
    assert not (store.root / 'current.json').exists()
    assert not list(store.root.glob('download-*'))
    state['change_after_image'] = False
    assert store.sync()['images'] == []


def test_revocation_empty_snapshot_removes_local_images(setup):
    state, store, _ = setup
    original = store.sync()
    state['blobs'] = {}
    empty = store.sync()
    assert empty['version'] != original['version']
    with store.read(10) as (saved, paths):
        assert saved['images'] == [] and paths == []
    assert not list(store.root.rglob('*.jpg'))


def test_access_revoked_clears_gallery_instead_of_using_stale_cache(setup):
    state, store, _ = setup
    store.sync()
    state['deny'] = True
    with pytest.raises(GalleryAccessDenied):
        store.sync()
    assert not (store.root / 'current.json').exists()
    assert not list(store.root.rglob('*.jpg'))


def test_house_transfer_invalidates_previous_house_before_download(setup):
    state, store, _ = setup
    store.sync()
    state.update(house=11, fault='server')
    with pytest.raises(RuntimeError):
        store.sync()
    assert not list(store.root.rglob('*.jpg'))
    state['fault'] = None
    store.sync()
    with pytest.raises(ValueError):
        with store.read(10):
            pass
    with store.read(11) as (saved, _):
        assert saved['houseId'] == 11


def test_offline_reader_keeps_complete_snapshot(setup):
    _, store, api = setup
    old = store.sync()
    api.open = lambda *_args, **_kwargs: (_ for _ in ()).throw(urllib.error.URLError('offline'))
    with pytest.raises(urllib.error.URLError):
        store.sync()
    with store.read(10) as (saved, paths):
        assert saved == old and paths[0].is_file()


def test_restart_recovers_completed_generation_before_pointer_commit(setup, monkeypatch):
    _, store, api = setup
    real = store._atomic
    def crash(target, data):
        if target.name == 'current.json':
            raise OSError('simulated restart after rename')
        return real(target, data)
    monkeypatch.setattr(store, '_atomic', crash)
    with pytest.raises(OSError):
        store.sync()
    recovered = FaceGalleryStore(store.root, api)
    assert recovered.sync()['images']
    with recovered.read(10) as (_, paths):
        assert paths[0].read_bytes()


def test_startup_cleans_incomplete_stage_and_refuses_backend_rebinding(setup):
    _, store, api = setup
    interrupted = store.root / 'download-interrupted'
    interrupted.mkdir()
    (interrupted / 'image.part').write_bytes(b'partial')
    (store.root / 'metadata-interrupted.part').write_bytes(b'partial metadata')
    FaceGalleryStore(store.root, api)
    assert not interrupted.exists()
    assert not list(store.root.glob('metadata-*.part'))
    other = FaceGalleryApi('http://127.0.0.1:1', 9, 'fixture-key')
    with pytest.raises(ValueError):
        FaceGalleryStore(store.root, other)


def test_low_disk_space_preserves_existing_snapshot(setup):
    state, store, _ = setup
    old = store.sync()
    state['blobs'][8] = b'new'
    store.disk_usage = lambda _: SimpleNamespace(total=1000, free=50)
    with pytest.raises(OSError):
        store.sync()
    with store.read(10) as (saved, _):
        assert saved == old


def test_changed_response_revokes_cached_gallery(setup):
    state, store, _ = setup
    store.sync()
    state['blobs'][8] = b'addition'
    state['fault'] = 'changed'
    with pytest.raises(GalleryChanged):
        store.sync()
    assert not (store.root / 'current.json').exists()


def test_corrupt_cached_snapshot_is_repaired_without_false_success(setup):
    state, store, _ = setup
    manifest = store.sync()
    path = store.generations / manifest['version'] / manifest['images'][0]['fileName']
    path.write_bytes(b'corrupted local file')
    with pytest.raises(ValueError):
        with store.read(10):
            pass
    store.sync()
    with store.read(10) as (_, paths):
        assert paths[0].read_bytes() == state['blobs'][7]


def test_capture_root_cannot_be_reused_as_gallery(setup):
    _, store, api = setup
    root = store.root / 'capture-root'
    root.mkdir(mode=0o700)
    (root / 'journal.sqlite3').touch()
    with pytest.raises(ValueError):
        FaceGalleryStore(root, api)


def test_deleted_files_wait_for_active_gallery_reader(setup):
    state, store, _ = setup
    store.sync()
    entered = threading.Event()
    results = []
    def update():
        entered.set()
        results.append(store.sync())
    with store.read(10) as (_, paths):
        state['blobs'] = {}
        t = threading.Thread(target=update)
        t.start()
        assert entered.wait(2)
        t.join(timeout=0.1)
        assert t.is_alive() and paths[0].is_file()
    t.join(timeout=5)
    assert not t.is_alive() and results[0]['images'] == []
    assert not paths[0].exists()


@pytest.mark.parametrize('change', [
    lambda m: m.update(version='f'*64),
    lambda m: m['images'][0].update(fileName='../../escape.jpg'),
    lambda m: m.update(robotId=True),
    lambda m: m['images'][0].update(sizeBytes=True),
])
def test_untrusted_manifest_paths_types_and_hashes_are_rejected(change):
    data = copy.deepcopy(manifest({7: b'image'}))
    change(data)
    with pytest.raises(ValueError):
        validate_manifest(data, 9)
