"""Authenticated, versioned House enrollment photos on SSD; no camera enrollment.

Hold StorageRootLock for the root while using this store. Recognition readers
must use read(house_id) so snapshot replacement/deletion waits for active readers.
"""

from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import threading
import time
import urllib.error
import urllib.request

from robot_agent.adapters.media_upload import MediaUploader, MAX_ID
from robot_agent.media.local_media_store import sync_directory


MAX_IMAGE_BYTES = 5_242_880
MAX_MANIFEST_BYTES = 2_097_152
HASH = re.compile(r'[0-9a-f]{64}')


class GalleryChanged(RuntimeError):
    pass


class GalleryAccessDenied(RuntimeError):
    pass


def positive(value):
    return type(value) is int and 1 <= value <= MAX_ID


def validate_manifest(data, robot_id):
    if (not isinstance(data, dict) or type(data.get('schemaVersion')) is not int
            or data['schemaVersion'] != 1 or data.get('robotId') != robot_id
            or not positive(data.get('robotId')) or not positive(data.get('houseId'))
            or not isinstance(data.get('version'), str) or not HASH.fullmatch(data['version'])
            or not isinstance(data.get('images'), list) or len(data['images']) > 500):
        raise ValueError('FACE_GALLERY_MANIFEST_INVALID')
    canonical = f"face-gallery-v1|{robot_id}|{data['houseId']}\n"
    previous = 0
    for item in data['images']:
        if not isinstance(item, dict) or not all(positive(item.get(k)) for k in
                                               ('imageId', 'faceProfileId', 'houseMemberId', 'width', 'height')):
            raise ValueError('FACE_GALLERY_IMAGE_INVALID')
        if (item['imageId'] <= previous or item.get('contentType') not in ('image/jpeg', 'image/png')
                or type(item.get('sizeBytes')) is not int or not 1 <= item['sizeBytes'] <= MAX_IMAGE_BYTES
                or item['width'] * item['height'] > 25_000_000
                or not isinstance(item.get('sha256'), str) or not HASH.fullmatch(item['sha256'])):
            raise ValueError('FACE_GALLERY_IMAGE_INVALID')
        extension = 'png' if item['contentType'] == 'image/png' else 'jpg'
        expected = (f"house-{data['houseId']}_member-{item['houseMemberId']}_profile-{item['faceProfileId']}"
                    f"_image-{item['imageId']}_{item['sha256']}.{extension}")
        if item.get('fileName') != expected:
            raise ValueError('FACE_GALLERY_FILENAME_INVALID')
        canonical += f"{expected}|{item['contentType']}|{item['sizeBytes']}|{item['width']}|{item['height']}\n"
        previous = item['imageId']
    if hashlib.sha256(canonical.encode()).hexdigest() != data['version']:
        raise ValueError('FACE_GALLERY_VERSION_INVALID')
    return data


class FaceGalleryApi:
    def __init__(self, base_url, robot_id, key, opener=None):
        validated = MediaUploader(base_url, robot_id, key)
        self.origin, self.robot_id, self.key = validated._origin, robot_id, validated._key
        self.open = opener or validated._open
        self.base = self.origin + f'/api/gateway/robots/{robot_id}/face-gallery'

    def _request(self, suffix, manifest=False, data=None):
        headers = {'X-Robot-Gateway-Key': self.key}
        if data is not None:
            headers['Content-Type'] = 'application/json'
        req = urllib.request.Request(self.base + suffix, headers=headers, data=data)
        try:
            return self.open(req, timeout=20)
        except urllib.error.HTTPError as exc:
            status = exc.code
            exc.close()
            if status in (401, 403) or (manifest and status in (404, 409)):
                raise GalleryAccessDenied('FACE_GALLERY_ACCESS_REVOKED') from None
            if status in (404, 409):
                raise GalleryChanged('FACE_GALLERY_CHANGED') from None
            raise RuntimeError(f'FACE_GALLERY_HTTP_{status}') from None

    def manifest(self):
        with self._request('', manifest=True) as response:
            raw = response.read(MAX_MANIFEST_BYTES + 1)
        if len(raw) > MAX_MANIFEST_BYTES:
            raise ValueError('FACE_GALLERY_MANIFEST_TOO_LARGE')
        return validate_manifest(json.loads(raw)['data'], self.robot_id)

    def report(self, manifest, state, fingerprint=None, error=None):
        """ACK only the complete snapshot this process actually published/read."""
        validate_manifest(manifest, self.robot_id)
        if (state not in ('IMAGES_READY', 'READY', 'ERROR')
                or (fingerprint is not None and (not isinstance(fingerprint, str) or not HASH.fullmatch(fingerprint)))
                or (state == 'READY' and fingerprint is None)
                or (state == 'ERROR' and error not in ('AI_PROCESSING_FAILED', 'LOCAL_STORAGE_FAILED'))
                or (state != 'ERROR' and error is not None)):
            raise ValueError('FACE_GALLERY_REPORT_INVALID')
        body = {'houseId': manifest['houseId'], 'version': manifest['version'],
                'state': state, 'imageCount': len(manifest['images']),
                'modelFingerprint': fingerprint, 'errorCode': error}
        with self._request('/sync-status', data=json.dumps(body, allow_nan=False).encode()) as response:
            if response.status != 204:
                raise RuntimeError('FACE_GALLERY_ACK_INVALID')

    def download(self, manifest, item, target):
        suffix = f"/images/{item['imageId']}/content?version={manifest['version']}"
        digest, size = hashlib.sha256(), 0
        with self._request(suffix) as response:
            if response.headers.get_content_type() != item['contentType']:
                raise ValueError('FACE_GALLERY_MIME_MISMATCH')
            length = response.headers.get('Content-Length')
            if length is not None and int(length) != item['sizeBytes']:
                raise ValueError('FACE_GALLERY_SIZE_MISMATCH')
            fd = os.open(str(target), os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, 'O_NOFOLLOW', 0), 0o600)
            with os.fdopen(fd, 'wb') as output:
                while True:
                    chunk = response.read(min(65536, item['sizeBytes'] - size + 1))
                    if not chunk:
                        break
                    size += len(chunk)
                    if size > item['sizeBytes']:
                        raise ValueError('FACE_GALLERY_SIZE_MISMATCH')
                    digest.update(chunk)
                    output.write(chunk)
                if size != item['sizeBytes'] or digest.hexdigest() != item['sha256']:
                    raise ValueError('FACE_GALLERY_CHECKSUM_MISMATCH')
                output.flush()
                os.fsync(output.fileno())


class FaceGalleryStore:
    def __init__(self, root, api, disk_usage=shutil.disk_usage):
        self.root, self.api = Path(root), api
        if not self.root.is_absolute() or any(p.is_symlink() for p in (self.root, *self.root.parents)):
            raise ValueError('Private absolute gallery root required')
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        if (self.root / 'journal.sqlite3').exists() or (self.root / 'objects').exists():
            raise ValueError('Use a separate gallery root, not capture storage')
        if os.name != 'nt' and self.root.stat().st_mode & 0o077:
            raise ValueError('Gallery root must be private (0700)')
        self.device = self.root.stat().st_dev
        self.guard = threading.RLock()
        self.disk_usage = disk_usage
        self.generations = self.root / 'generations'
        if self.generations.is_symlink():
            raise ValueError('Unsafe generations directory')
        self.generations.mkdir(mode=0o700, exist_ok=True)
        binding = {'origin': api.origin, 'robotId': api.robot_id}
        context = self.root / 'context.json'
        if context.exists() and self._json(context) != binding:
            raise ValueError('Gallery belongs to another Backend/Robot')
        if not context.exists():
            self._atomic(context, binding)
        sync_directory(self.root)
        # Only the root owner may recover incomplete downloads from a previous run.
        for path in self.root.glob('download-*'):
            if re.fullmatch(r'download-[A-Za-z0-9_-]+', path.name):
                self._remove(path, self.root)
        for path in self.root.glob('metadata-*.part'):
            path.unlink()
        sync_directory(self.root)

    def _device(self):
        if (self.root.is_symlink() or self.generations.is_symlink()
                or self.root.stat().st_dev != self.device or self.generations.stat().st_dev != self.device):
            raise OSError('SSD filesystem changed')

    @staticmethod
    def _json(path, max_bytes=MAX_MANIFEST_BYTES):
        if path.is_symlink():
            raise ValueError('Unsafe gallery metadata')
        fd = os.open(str(path), os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0))
        with os.fdopen(fd, 'rb') as stream:
            raw = stream.read(max_bytes + 1)
        if len(raw) > max_bytes:
            raise ValueError('Gallery metadata too large')
        return json.loads(raw)

    def _atomic(self, target, data):
        self._device()
        fd, temporary = tempfile.mkstemp(prefix='metadata-', suffix='.part', dir=self.root)
        try:
            with os.fdopen(fd, 'wb') as output:
                output.write(json.dumps(data, allow_nan=False, separators=(',', ':')).encode())
                output.flush()
                os.fsync(output.fileno())
            os.replace(temporary, target)
            sync_directory(target.parent)
        finally:
            Path(temporary).unlink(missing_ok=True)

    def _remove(self, path, parent):
        # Validate the resolved deletion target; never follow a directory symlink.
        self._device()
        if path.is_symlink() or path.parent != parent or path.resolve().parent != parent.resolve():
            raise ValueError('Unsafe gallery cleanup path')
        if path.exists():
            shutil.rmtree(path)
            sync_directory(parent)

    def _current(self):
        pointer = self.root / 'current.json'
        if not pointer.exists():
            return None
        data = self._json(pointer)
        version = data.get('version')
        if not isinstance(version, str) or not HASH.fullmatch(version):
            raise ValueError('Invalid current gallery')
        folder = self.generations / version
        if folder.is_symlink():
            raise ValueError('Unsafe current snapshot')
        manifest = self._json(folder / 'manifest.json')
        validate_manifest(manifest, self.api.robot_id)
        if manifest['version'] != version:
            raise ValueError('Gallery pointer mismatch')
        return manifest

    def _verify(self, folder, manifest):
        self._device()
        if folder.is_symlink():
            raise ValueError('Unsafe gallery snapshot')
        for item in manifest['images']:
            path = folder / item['fileName']
            if path.is_symlink():
                raise ValueError('Unsafe gallery object')
            fd = os.open(str(path), os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0))
            with os.fdopen(fd, 'rb') as stream:
                raw = stream.read(MAX_IMAGE_BYTES + 1)
            if len(raw) != item['sizeBytes'] or hashlib.sha256(raw).hexdigest() != item['sha256']:
                raise ValueError('Stored gallery checksum mismatch')

    def _collect(self, keep=None):
        for path in self.generations.iterdir():
            if HASH.fullmatch(path.name) and path.name != keep:
                self._remove(path, self.generations)

    def invalidate(self):
        with self.guard:
            self._device()
            (self.root / 'current.json').unlink(missing_ok=True)
            sync_directory(self.root)
            self._collect()

    @contextmanager
    def read(self, house_id):
        """Keep the guard for the complete AI read; never retain paths outside it."""
        with self.guard:
            manifest = self._current()
            if manifest is None or manifest['houseId'] != house_id:
                raise ValueError('No gallery for this House')
            folder = self.generations / manifest['version']
            self._verify(folder, manifest)
            yield manifest, [folder / item['fileName'] for item in manifest['images']]

    def sync(self):
        stage = None
        try:
            self._device()
            manifest = self.api.manifest()
            validate_manifest(manifest, self.api.robot_id)
            with self.guard:
                current = self._current()
                # Known removals/reassignment revoke the old gallery before further downloads.
                if current and (current['houseId'] != manifest['houseId'] or
                                not {i['fileName'] for i in current['images']}.issubset(
                                    {i['fileName'] for i in manifest['images']})):
                    self.invalidate()
            target = self.generations / manifest['version']
            if target.exists():
                try:
                    saved = validate_manifest(self._json(target / 'manifest.json'), self.api.robot_id)
                    if saved != manifest:
                        raise ValueError('Cached snapshot differs')
                    self._verify(target, manifest)
                except (OSError, ValueError):
                    with self.guard:
                        self.invalidate()
                        self._remove(target, self.generations)
            if not target.exists():
                usage = self.disk_usage(self.root)
                if usage.free - sum(i['sizeBytes'] for i in manifest['images']) < usage.total * 0.10:
                    raise OSError('SSD_GALLERY_SPACE_LOW')
                stage = Path(tempfile.mkdtemp(prefix='download-', dir=self.root))
                for item in manifest['images']:
                    part = stage / (item['fileName'] + '.part')
                    self.api.download(manifest, item, part)
                    os.rename(part, stage / item['fileName'])
                self._verify(stage, manifest)
                fd = os.open(str(stage / 'manifest.json'), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
                with os.fdopen(fd, 'w', encoding='utf-8') as output:
                    json.dump(manifest, output, allow_nan=False)
                    output.flush()
                    os.fsync(output.fileno())
                sync_directory(stage)
            confirmed = validate_manifest(self.api.manifest(), self.api.robot_id)
            if confirmed != manifest:
                raise GalleryChanged('FACE_GALLERY_CHANGED')
            with self.guard:
                self._device()
                if stage is not None:
                    os.rename(stage, target)
                    stage = None
                    sync_directory(self.generations)
                self._atomic(self.root / 'current.json', {'version': manifest['version'], 'syncedAt': time.time()})
                self._collect(manifest['version'])
            return manifest
        except (GalleryChanged, GalleryAccessDenied):
            self.invalidate()
            raise
        finally:
            if stage is not None:
                self._remove(stage, self.root)
