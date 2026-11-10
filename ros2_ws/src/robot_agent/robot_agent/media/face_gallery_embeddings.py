"""Local-only enrollment embeddings, bound to original images and loaded AI weights."""

import base64
from contextlib import contextmanager
import json
import math
import struct
import urllib.request

from robot_agent.adapters.media_upload import _NoRedirect
from robot_agent.media.face_gallery_sync import HASH


DETECTOR = 'scrfd_10g_kps'
RECOGNIZER = 'arcface_r100'
DIMENSIONS = 512


def model_identity(model):
    if (not isinstance(model, dict) or model.get('detector') != DETECTOR
            or model.get('recognizer') != RECOGNIZER
            or not isinstance(model.get('fingerprint'), str)
            or not HASH.fullmatch(model['fingerprint'])):
        raise ValueError('FACE_GALLERY_AI_MODEL_INVALID')
    return {key: model[key] for key in ('detector', 'recognizer', 'fingerprint')}


def vector(values):
    if (not isinstance(values, list) or len(values) != DIMENSIONS
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in values)):
        raise ValueError('FACE_GALLERY_EMBEDDING_INVALID')
    norm = math.sqrt(sum(v * v for v in values))
    if not math.isfinite(norm) or not 0.99 <= norm <= 1.01:
        raise ValueError('FACE_GALLERY_EMBEDDING_NOT_NORMALIZED')
    return values


class LocalEmbeddingAi:
    """Never sends household originals or embeddings outside the Pi loopback."""

    def __init__(self, token, opener=None):
        if not isinstance(token, str) or not token.strip() or any(c in token for c in '\r\n'):
            raise ValueError('AI service token required')
        self.token = token
        self.open = opener or urllib.request.build_opener(
            urllib.request.ProxyHandler({}), _NoRedirect()).open

    def _request(self, path, data=None, content_type=None):
        headers = {'Authorization': 'Bearer ' + self.token}
        if content_type:
            headers['Content-Type'] = content_type
        request = urllib.request.Request('http://127.0.0.1:8100' + path, data=data, headers=headers)
        with self.open(request, timeout=30) as response:
            raw = response.read(1_048_577)
        if len(raw) > 1_048_576:
            raise ValueError('AI response too large')
        return json.loads(raw)

    def model(self):
        models = self._request('/internal/v1/models')['models']
        if not isinstance(models, list) or len(models) != 1 or models[0].get('loaded') is not True:
            raise ValueError('FACE_GALLERY_AI_NOT_READY')
        return model_identity(models[0])

    def embed(self, image, content_type, expected_model):
        result = self._request('/v1/faces/analyze', image, content_type)
        if model_identity(result.get('model')) != expected_model:
            raise ValueError('FACE_GALLERY_AI_MODEL_CHANGED')
        faces = result.get('faces')
        if not isinstance(faces, list) or len(faces) != 1:
            raise ValueError('FACE_GALLERY_REQUIRES_ONE_FACE')
        face = faces[0]
        score = face.get('det_score')
        if (face.get('quality', {}).get('passed') is not True
                or type(score) not in (int, float) or not math.isfinite(score) or not 0.65 <= score <= 1):
            raise ValueError('FACE_GALLERY_FACE_QUALITY_REJECTED')
        encoded = face.get('embedding')
        if not isinstance(encoded, str) or len(encoded) > 4096:
            raise ValueError('FACE_GALLERY_EMBEDDING_INVALID')
        raw = base64.b64decode(encoded, validate=True)
        if len(raw) != DIMENSIONS * 4:
            raise ValueError('FACE_GALLERY_EMBEDDING_INVALID')
        return vector(list(struct.unpack('<512f', raw)))


class FaceGalleryEmbeddings:
    """Use under the gallery root's existing exclusive process lock.

    Consumers must retain read() throughout matching. No standalone cache pointer
    can outlive gallery revocation, reassignment or source-image verification.
    """

    def __init__(self, store, ai):
        self.store, self.ai = store, ai

    @staticmethod
    def _source(item):
        return {key: item[key] for key in ('imageId', 'houseMemberId', 'faceProfileId', 'sha256')}

    def _valid(self, cached, manifest, model):
        if (not isinstance(cached, dict) or cached.get('schemaVersion') != 1
                or cached.get('galleryVersion') != manifest['version']
                or cached.get('robotId') != manifest['robotId']
                or cached.get('houseId') != manifest['houseId'] or cached.get('model') != model
                or not isinstance(cached.get('images'), list)
                or len(cached['images']) != len(manifest['images'])):
            raise ValueError('FACE_GALLERY_EMBEDDING_CACHE_INVALID')
        for entry, source in zip(cached['images'], manifest['images']):
            if (not isinstance(entry, dict)
                    or any(entry.get(key) != value for key, value in self._source(source).items())):
                raise ValueError('FACE_GALLERY_EMBEDDING_SOURCE_CHANGED')
            vector(entry.get('embedding'))
        return cached

    @contextmanager
    def read(self, house_id):
        with self.store.read(house_id) as (manifest, paths):
            model = model_identity(self.ai.model())
            folder = self.store.generations / manifest['version']
            cache = folder / ('embeddings-' + model['fingerprint'] + '.json')
            cached = None
            if cache.exists() or cache.is_symlink():
                try:
                    cached = self._valid(self.store._json(cache, max_bytes=8_388_608), manifest, model)
                except (ValueError, OSError, KeyError, TypeError):
                    # Corrupt cache is derived data. Rebuild only from verified originals.
                    cached = None
            if cached is None:
                images = []
                for item, path in zip(manifest['images'], paths):
                    values = vector(self.ai.embed(path.read_bytes(), item['contentType'], model))
                    images.append(dict(self._source(item), embedding=values))
                cached = {'schemaVersion': 1, 'galleryVersion': manifest['version'],
                          'robotId': manifest['robotId'], 'houseId': house_id,
                          'model': model, 'images': images}
                # Restart/model replacement during inference must not publish mixed vectors.
                if model_identity(self.ai.model()) != model:
                    raise ValueError('FACE_GALLERY_AI_MODEL_CHANGED')
                self.store._atomic(cache, self._valid(cached, manifest, model))
            yield cached
