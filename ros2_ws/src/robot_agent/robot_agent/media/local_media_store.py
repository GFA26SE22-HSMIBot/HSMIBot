"""Durable JPEG objects on one SSD filesystem, with cooperating reader guards."""

from contextlib import contextmanager
import hashlib
import os
from pathlib import Path
import shutil
import re
import subprocess
import threading

from robot_agent.adapters.media_upload import MAX_BYTES
from robot_agent.media.media_journal import request_id


def sync_directory(path):
    """Persist directory entries on Linux; Windows tests do not prove power-loss durability."""
    if os.name != 'nt':
        fd = os.open(str(path), os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


def validate_ssd(root, mount):
    """Fail before creating files if the intended mounted SSD is absent."""
    root, mount = Path(root), Path(mount)
    if not root.is_absolute() or not mount.is_absolute():
        raise ValueError('SSD mount and media root must be absolute')
    for path in (root, mount):
        if any(p.is_symlink() for p in (path, *path.parents)):
            raise ValueError('Media storage must not contain symlinks')
    root.relative_to(mount)
    if not os.path.ismount(mount) or mount == Path(mount.anchor):
        raise ValueError('SSD mount is missing; refusing root-filesystem fallback')
    if os.stat(mount).st_dev == os.stat(mount.parent).st_dev:
        raise ValueError('SSD must be a distinct mounted filesystem')


def validate_ssd_uuid(root, expected_uuid):
    """Host workers may use an NVMe boot SSD, but never an unverified fallback.

    The operator pins the actual filesystem identity, rather than assuming the
    host root filesystem is necessarily the SD card. No directory is created.
    """
    root = Path(root)
    if (not root.is_absolute() or not isinstance(expected_uuid, str)
            or not re.fullmatch(r'[A-Fa-f0-9-]{8,64}', expected_uuid)
            or any(p.is_symlink() for p in (root, *root.parents))):
        raise ValueError('SSD filesystem UUID and absolute non-symlink root required')
    existing = root
    while not existing.exists():
        existing = existing.parent
    actual = subprocess.run(['findmnt', '-n', '-o', 'UUID', '-T', str(existing)],
                            capture_output=True, text=True, timeout=5, check=True).stdout.strip()
    if actual.lower() != expected_uuid.lower():
        raise ValueError('SSD filesystem UUID differs; refusing fallback writes')


class LocalMediaStore:
    """One immutable UUID.jpg, never a temporary camera path or a workflow filename."""

    def __init__(self, root, disk_usage=shutil.disk_usage):
        self.root = Path(root)
        if not self.root.is_absolute():
            raise ValueError('Media root must be absolute')
        if any(p.is_symlink() for p in (self.root, *self.root.parents)):
            raise ValueError('Media root must not contain symlinks')
        self.root.mkdir(parents=True, mode=0o700, exist_ok=True)
        if os.name != 'nt' and self.root.stat().st_mode & 0o077:
            raise ValueError('Media root must be private (0700); journal contains claim tokens')
        self.objects = self.root / 'objects'
        if self.objects.is_symlink():
            raise ValueError('Object directory must not be a symlink')
        self.objects.mkdir(mode=0o700, exist_ok=True)
        self._device = self.root.stat().st_dev
        if self.objects.stat().st_dev != self._device:
            raise ValueError('Objects must remain on the same SSD filesystem')
        sync_directory(self.root.parent)
        sync_directory(self.root)
        self.disk_usage = disk_usage
        self._guard = threading.RLock()
        self._readers = {}

    def free_fraction(self):
        self._require_device()
        usage = self.disk_usage(self.root)
        return usage.free / usage.total

    def _require_device(self):
        if (self.root.is_symlink() or self.objects.is_symlink()
                or self.root.stat().st_dev != self._device
                or self.objects.stat().st_dev != self._device):
            raise OSError('SSD filesystem changed; refusing fallback writes')

    def path(self, identity):
        return self.objects / (request_id(identity) + '.jpg')

    def _part(self, identity):
        return self.objects / (request_id(identity) + '.part')

    def publish(self, identity, jpeg):
        """Never overwrite an existing object; intent is already committed by the caller."""
        if not isinstance(jpeg, bytes) or not 4 <= len(jpeg) <= MAX_BYTES:
            raise ValueError('JPEG size invalid')
        if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
            raise ValueError('Camera did not return a complete JPEG')
        if self.free_fraction() < 0.10:
            raise OSError('SSD_CAPTURE_PAUSED')
        with self._guard:
            target, part = self.path(identity), self._part(identity)
            if target.exists() or target.is_symlink():
                raise FileExistsError('Canonical JPEG already exists')
            flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, 'O_NOFOLLOW', 0)
            with os.fdopen(os.open(str(part), flags, 0o600), 'wb') as stream:
                stream.write(jpeg)
                stream.flush()
                os.fsync(stream.fileno())
            # The exclusive root owner and guard prevent a second publisher.
            os.rename(part, target)
            sync_directory(self.objects)
            return self.inspect(identity)

    def inspect(self, identity):
        self._require_device()
        path = self.path(identity)
        if path.is_symlink() or not path.is_file():
            raise FileNotFoundError('Canonical JPEG is absent')
        with path.open('rb') as stream:
            data = stream.read(MAX_BYTES + 1)
        if not 4 <= len(data) <= MAX_BYTES or not data.startswith(b'\xff\xd8') or not data.endswith(b'\xff\xd9'):
            raise ValueError('Canonical JPEG is invalid')
        return {'mimeType': 'image/jpeg', 'sizeBytes': len(data),
                'sha256': hashlib.sha256(data).hexdigest()}

    @contextmanager
    def read(self, identity, manifest):
        """Hold for the entire AI/upload operation, not just while opening the file."""
        with self._guard:
            actual = self.inspect(identity)
            if any(actual[k] != manifest.get(k) for k in actual):
                raise ValueError('LOCAL_CONTENT_MISMATCH')
            self._readers[identity] = self._readers.get(identity, 0) + 1
        try:
            yield self.path(identity)
        finally:
            with self._guard:
                self._readers[identity] -= 1

    def delete_if_idle(self, identity):
        with self._guard:
            self._require_device()
            if self._readers.get(identity, 0):
                return False
            self.path(identity).unlink(missing_ok=True)
            sync_directory(self.objects)
            return True


class StorageRootLock:
    """Hold until all workers stop; only one process may manage a journal/root."""

    def __init__(self, root):
        path = Path(root) / '.capture.lock'
        if path.is_symlink():
            raise ValueError('Storage lock must not be a symlink')
        self.stream = path.open('a+b')
        try:
            if os.name == 'nt':
                import msvcrt
                self.stream.seek(0)
                self.stream.write(b'0')
                self.stream.flush()
                self.stream.seek(0)
                msvcrt.locking(self.stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(self.stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.stream.close()
            raise RuntimeError('Another capture process owns the SSD root') from None

    def close(self):
        self.stream.close()
