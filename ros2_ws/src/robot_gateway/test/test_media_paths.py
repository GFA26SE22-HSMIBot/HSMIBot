from copy import deepcopy
from dataclasses import replace
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from robot_gateway.media_paths import MediaError, MediaFiles


def test_valid_jpeg_checksum(config, event):
    import hashlib
    with MediaFiles(config).open(event) as (stream, digest, _):
        assert hashlib.sha256(stream.read()).hexdigest() == digest


@pytest.mark.parametrize('path', [
    '/etc/passwd', '/producer/media/../sample.jpg', 'sample.jpg',
    '/producer/media-other/sample.jpg', '/producer/media/sample.mp4',
])
def test_bad_path(config, event, path):
    event['capture']['file_path'] = path
    with pytest.raises(MediaError):
        with MediaFiles(config).open(event):
            pytest.fail('unsafe path opened')


def test_symlink_file(config, event, tmp_path):
    path = Path(config.media_root) / 'sample.jpg'
    original = tmp_path / 'original.jpg'
    path.rename(original)
    path.symlink_to(original)
    with pytest.raises(MediaError):
        with MediaFiles(config).open(event):
            pytest.fail('symlink opened')


def test_symlink_parent(config, event, tmp_path):
    (Path(config.media_root) / 'link').symlink_to(config.media_root)
    event['capture']['file_path'] = '/producer/media/link/sample.jpg'
    with pytest.raises(MediaError):
        with MediaFiles(config).open(event):
            pytest.fail('symlink parent opened')


@pytest.mark.parametrize('change', ['missing', 'empty', 'signature', 'hardlink', 'size'])
def test_invalid_local_file(config, event, tmp_path, change):
    path = Path(config.media_root) / 'sample.jpg'
    if change == 'missing':
        path.unlink()
    elif change == 'empty':
        path.write_bytes(b'')
    elif change == 'signature':
        data = path.read_bytes()
        path.write_bytes(b'BAD!' + data[4:])
    elif change == 'hardlink':
        os.link(path, tmp_path / 'alias')
    else:
        event['capture']['size_bytes'] += 1
    with pytest.raises(MediaError):
        with MediaFiles(config).open(event):
            pytest.fail('invalid file opened')


def test_oversize(config, event):
    with pytest.raises(MediaError):
        with MediaFiles(replace(config, max_file_bytes=1)).open(event):
            pytest.fail('oversized file opened')


def test_pinned_descriptor_and_change_detection(config, event):
    path = Path(config.media_root) / 'sample.jpg'
    with pytest.raises(MediaError, match='file_changed'):
        with MediaFiles(config).open(event) as (stream, _, _):
            path.write_bytes(b'changed')
            stream.read()


def test_replacement_keeps_old_descriptor(config, event, tmp_path, monkeypatch):
    path = Path(config.media_root) / 'sample.jpg'
    original = path.read_bytes()
    # Keep the real rename/pinned-descriptor check, but model a ctime change
    # explicitly: rename needn't produce a distinct timestamp on every filesystem.
    with pytest.raises(MediaError, match='file_changed'):
        with monkeypatch.context() as patcher:
            with MediaFiles(config).open(event) as (stream, _, _):
                fd, real_fstat = stream.fileno(), os.fstat
                before = real_fstat(fd)
                path.rename(tmp_path / 'old')
                path.write_bytes(b'replacement')
                assert stream.read() == original

                def changed_ctime(candidate):
                    info = real_fstat(candidate)
                    if candidate != fd:
                        return info
                    return SimpleNamespace(st_dev=info.st_dev, st_ino=info.st_ino,
                        st_size=info.st_size, st_mtime_ns=info.st_mtime_ns,
                        st_ctime_ns=before.st_ctime_ns + 1)

                patcher.setattr('robot_gateway.media_paths.os.fstat', changed_ctime)


@pytest.mark.parametrize('change', ['writable', 'fifo', 'mode'])
def test_unsafe_file_permissions_and_type(config, event, change):
    path = Path(config.media_root) / 'sample.jpg'
    if change == 'writable':
        path.chmod(0o666)
    elif change == 'fifo':
        path.unlink()
        os.mkfifo(path)
    else:
        path.chmod(0o000)
    with pytest.raises(MediaError):
        with MediaFiles(config).open(event):
            pytest.fail('unsafe file opened')
