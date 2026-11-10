"""Derived biometric cache: originals, model replacement and failure boundaries."""

import base64
import copy
import hashlib
import io
import json
import math
import struct

import pytest

from robot_agent.media.face_gallery_embeddings import (
    FaceGalleryEmbeddings, LocalEmbeddingAi,
)
from robot_agent.media.face_gallery_sync import FaceGalleryStore
from robot_agent.media.local_media_store import StorageRootLock


MODEL = {'detector': 'scrfd_10g_kps', 'recognizer': 'arcface_r100', 'fingerprint': 'a' * 64}
VECTOR = [1.0] + [0.0] * 511


class Api:
    origin, robot_id = 'http://127.0.0.1:8080', 9

    def __init__(self):
        self.data = b'original-enrollment-jpeg'

    def manifest(self):
        digest = hashlib.sha256(self.data).hexdigest()
        name = f'house-10_member-3_profile-2_image-7_{digest}.jpg'
        item = dict(imageId=7, faceProfileId=2, houseMemberId=3, fileName=name,
                    sha256=digest, contentType='image/jpeg', sizeBytes=len(self.data), width=640, height=480)
        canonical = f'face-gallery-v1|9|10\n{name}|image/jpeg|{len(self.data)}|640|480\n'
        return dict(schemaVersion=1, robotId=9, houseId=10,
                    version=hashlib.sha256(canonical.encode()).hexdigest(), images=[item])

    def download(self, manifest, item, target):
        target.write_bytes(self.data)


class Ai:
    def __init__(self):
        self.identity = copy.deepcopy(MODEL)
        self.calls = []
        self.fail = False
        self.change = False

    def model(self):
        return copy.deepcopy(self.identity)

    def embed(self, image, content_type, model):
        self.calls.append((image, content_type, model))
        if self.fail:
            raise OSError('local AI disconnected')
        if self.change:
            self.identity['fingerprint'] = 'b' * 64
        return VECTOR.copy()


@pytest.fixture
def gallery(tmp_path):
    root = tmp_path / 'gallery'
    root.mkdir(mode=0o700)
    lock = StorageRootLock(root)
    api, ai = Api(), Ai()
    store = FaceGalleryStore(root, api)
    store.sync()
    yield store, api, ai, FaceGalleryEmbeddings(store, ai)
    lock.close()


def read(builder):
    with builder.read(10) as result:
        return copy.deepcopy(result)


def test_original_bytes_and_identity_survive_restart_without_reinference(gallery):
    store, api, ai, builder = gallery
    first = read(builder)
    assert ai.calls == [(api.data, 'image/jpeg', MODEL)]
    assert first['images'][0]['houseMemberId'] == 3
    assert first['images'][0]['sha256'] == hashlib.sha256(api.data).hexdigest()
    assert read(FaceGalleryEmbeddings(store, ai)) == first
    assert len(ai.calls) == 1
    cache = next(store.generations.rglob('embeddings-*.json'))
    assert cache.stat().st_mode & 0o077 == 0


def test_model_change_rebuilds_from_original_without_backend_contact(gallery):
    store, api, ai, builder = gallery
    old = read(builder)
    api.manifest = lambda: pytest.fail('offline rebuild must not require VPS')
    ai.identity['fingerprint'] = 'b' * 64
    new = read(builder)
    assert new['galleryVersion'] == old['galleryVersion']
    assert new['model']['fingerprint'] != old['model']['fingerprint']
    assert [call[0] for call in ai.calls] == [api.data, api.data]


def test_changed_original_rebuilds_even_with_same_model(gallery):
    store, api, ai, builder = gallery
    old = read(builder)
    api.data = b'replacement-original'
    store.sync()
    assert read(builder)['galleryVersion'] != old['galleryVersion']
    assert ai.calls[-1][0] == api.data


def test_model_change_during_build_does_not_publish(gallery):
    store, _, ai, builder = gallery
    ai.change = True
    with pytest.raises(ValueError, match='MODEL_CHANGED'):
        read(builder)
    assert not list(store.generations.rglob('embeddings-*.json'))


def test_failed_new_model_never_falls_back_to_old_vectors(gallery):
    store, _, ai, builder = gallery
    read(builder)
    ai.identity['fingerprint'] = 'b' * 64
    ai.fail = True
    with pytest.raises(OSError):
        read(builder)
    assert not list(store.generations.rglob('embeddings-' + 'b' * 64 + '.json'))


def test_corrupt_cached_vector_rebuilds(gallery):
    store, _, ai, builder = gallery
    read(builder)
    cache = next(store.generations.rglob('embeddings-*.json'))
    document = json.loads(cache.read_text())
    document['images'][0]['embedding'] = [0.0] * 512
    cache.write_text(json.dumps(document))
    assert read(builder)['images'][0]['embedding'] == VECTOR
    assert len(ai.calls) == 2


def test_original_checksum_is_checked_even_when_cache_exists(gallery):
    store, _, _, builder = gallery
    read(builder)
    next(store.generations.rglob('*.jpg')).write_bytes(b'corrupt')
    with pytest.raises(ValueError, match='checksum'):
        read(builder)


def test_revoked_gallery_or_other_house_cannot_return_cached_identity(gallery):
    store, _, _, builder = gallery
    read(builder)
    with pytest.raises(ValueError, match='House'):
        with builder.read(11):
            pytest.fail('wrong House')
    store.invalidate()
    with pytest.raises(ValueError, match='House'):
        read(builder)
    assert not list(store.generations.iterdir())


def test_atomic_write_failure_keeps_original_and_retry_rebuilds(gallery, monkeypatch):
    store, api, ai, builder = gallery
    atomic = store._atomic
    monkeypatch.setattr(store, '_atomic', lambda *_: (_ for _ in ()).throw(OSError('ENOSPC')))
    with pytest.raises(OSError, match='ENOSPC'):
        read(builder)
    assert not list(store.generations.rglob('embeddings-*.json'))
    monkeypatch.setattr(store, '_atomic', atomic)
    assert read(builder)['images'][0]['embedding'] == VECTOR
    assert [call[0] for call in ai.calls] == [api.data, api.data]


@pytest.mark.parametrize('house,expected_exit', [(10, 0), (11, 2)])
def test_offline_cli_never_contacts_backend_and_checks_house(gallery, monkeypatch, tmp_path, house, expected_exit):
    from types import SimpleNamespace
    from robot_agent.media import face_gallery_node as node

    store, api, ai, _ = gallery
    config = tmp_path / 'config.json'
    config.write_text(json.dumps(dict(backend_url=api.origin, robot_id=9,
                                     gateway_key='fixture-key', ai_token='fixture-token')))
    config.chmod(0o600)
    api.manifest = lambda: pytest.fail('local-only CLI contacted Backend')
    monkeypatch.setattr(node, 'validate_ssd', lambda *_: None)
    monkeypatch.setattr(node.signal, 'signal', lambda *_: None)
    monkeypatch.setattr(node, 'StorageRootLock', lambda *_: SimpleNamespace(close=lambda: None))
    monkeypatch.setattr(node, 'FaceGalleryApi', lambda *_: api)
    monkeypatch.setattr(node, 'FaceGalleryStore', lambda *_: store)
    monkeypatch.setattr(node, 'LocalEmbeddingAi', lambda *_: ai)
    result = node.main(['--config', str(config), '--root', str(store.root),
                        '--ssd-mount', str(store.root), '--local-embeddings-only', '--house-id', str(house)])
    assert result == expected_exit


def response(face=None):
    return {'model': MODEL.copy(), 'faces': [face or {
        'det_score': 0.99, 'quality': {'passed': True},
        'embedding': base64.b64encode(struct.pack('<512f', *VECTOR)).decode()}]}


def client(document):
    requests = []

    def open_request(request, timeout):
        requests.append(request)
        return io.BytesIO(json.dumps(document).encode())

    return LocalEmbeddingAi('fixture-token', opener=open_request), requests


def test_loopback_client_uses_raw_original_png_and_authenticated_models():
    ai, requests = client(response())
    assert ai.embed(b'png-original', 'image/png', MODEL) == VECTOR
    assert requests[0].full_url == 'http://127.0.0.1:8100/v1/faces/analyze'
    assert requests[0].data == b'png-original'
    assert requests[0].get_header('Authorization') == 'Bearer fixture-token'
    assert requests[0].get_header('Content-type') == 'image/png'
    ai, requests = client({'models': [dict(MODEL, loaded=True)]})
    assert ai.model() == MODEL
    assert requests[0].full_url == 'http://127.0.0.1:8100/internal/v1/models'


@pytest.mark.parametrize('fault', ['none', 'multiple', 'quality', 'score', 'model', 'dimension', 'nan'])
def test_bad_ai_result_never_enrolls(fault):
    data = response()
    if fault == 'none':
        data['faces'] = []
    elif fault == 'multiple':
        data['faces'] *= 2
    elif fault == 'quality':
        data['faces'][0]['quality']['passed'] = False
    elif fault == 'score':
        data['faces'][0]['det_score'] = 0.1
    elif fault == 'model':
        data['model']['fingerprint'] = 'b' * 64
    else:
        values = [1.0] * 32 if fault == 'dimension' else [math.nan] * 512
        data['faces'][0]['embedding'] = base64.b64encode(struct.pack('<%sf' % len(values), *values)).decode()
    ai, _ = client(data)
    with pytest.raises(ValueError):
        ai.embed(b'original', 'image/jpeg', MODEL)


@pytest.mark.parametrize('key,value', [('detector', 'scrfd_500m'), ('recognizer', 'arcface_r50'),
                                       ('fingerprint', ''), ('loaded', False)])
def test_wrong_or_unloaded_model_is_rejected(key, value):
    model = dict(MODEL, loaded=True)
    model[key] = value
    ai, _ = client({'models': [model]})
    with pytest.raises(ValueError):
        ai.model()
