"""Constrain file access through pinned directory/file descriptors."""

from contextlib import contextmanager
import hashlib
import os
from pathlib import PurePosixPath
import stat


class MediaError(ValueError):
    """Untrusted or unavailable local media."""


def fingerprint(info):
    return (info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns,
            info.st_ctime_ns)


def open_directory(path, create=False):
    parts = PurePosixPath(path).parts
    if not parts or parts[0] != '/' or '..' in parts:
        raise MediaError('invalid_root')
    fd = os.open('/', os.O_RDONLY | os.O_DIRECTORY)
    try:
        for part in parts[1:]:
            if create:
                try:
                    os.mkdir(part, mode=0o700, dir_fd=fd)
                except FileExistsError:
                    pass
            next_fd = os.open(part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW,
                              dir_fd=fd)
            os.close(fd)
            fd = next_fd
        return fd
    except BaseException:
        os.close(fd)
        raise


class MediaFiles:
    def __init__(self, config):
        self.config = config

    @contextmanager
    def open(self, event):
        capture = event['capture']
        original = PurePosixPath(capture['file_path'])
        root = PurePosixPath(self.config.producer_media_root)
        if '..' in original.parts or not original.is_absolute():
            raise MediaError('path_traversal')
        try:
            relative = original.relative_to(root)
        except ValueError as exc:
            raise MediaError('outside_media_root') from exc
        suffix = '.jpg' if event['mode'] == 'SNAPSHOT' else '.mp4'
        if relative.suffix.lower() != suffix or relative.stem != event['media_id']:
            raise MediaError('filename_mismatch')
        fds = []
        try:
            fds.append(open_directory(self.config.media_root))
            for part in relative.parts[:-1]:
                fds.append(os.open(part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW,
                                   dir_fd=fds[-1]))
            fd = os.open(relative.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK,
                         dir_fd=fds[-1])
            with os.fdopen(fd, 'rb') as stream:
                info = os.fstat(stream.fileno())
                if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                        or info.st_nlink != 1 or info.st_mode & 0o022):
                    raise MediaError('unauthorized_file')
                if not 0 < info.st_size <= self.config.max_file_bytes:
                    raise MediaError('invalid_file_size')
                if info.st_size != capture['size_bytes']:
                    raise MediaError('size_mismatch')
                header = stream.read(64)
                if event['mode'] == 'SNAPSHOT':
                    stream.seek(-2, os.SEEK_END)
                    if not header.startswith(b'\xff\xd8\xff') or stream.read(2) != b'\xff\xd9':
                        raise MediaError('invalid_jpeg_signature')
                elif len(header) < 12 or header[4:8] != b'ftyp':
                    raise MediaError('invalid_mp4_signature')
                stream.seek(0)
                digest = hashlib.sha256()
                remaining = info.st_size
                while remaining:
                    block = stream.read(min(65536, remaining))
                    if not block:
                        raise MediaError('file_changed')
                    digest.update(block)
                    remaining -= len(block)
                self.unchanged(stream, fingerprint(info))
                stream.seek(0)
                yield stream, digest.hexdigest(), fingerprint(info)
                self.unchanged(stream, fingerprint(info))
        except OSError as exc:
            raise MediaError('file_unavailable') from exc
        finally:
            for fd in reversed(fds):
                os.close(fd)

    @staticmethod
    def unchanged(stream, before):
        if fingerprint(os.fstat(stream.fileno())) != before:
            raise MediaError('file_changed')
