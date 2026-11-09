"""Host SSD evidence: a container-visible bind alone must never authorize capture."""

import os
from pathlib import Path
from unittest import mock

import pytest

from robot_ops.full_session import capture_host_mount
from robot_ops.full_session import capture_nvme_uuid
from types import SimpleNamespace
import json
import stat


@pytest.fixture
def mounted(tmp_path):
    ssd = tmp_path / 'ssd'
    root = ssd / 'media'
    root.mkdir(parents=True, mode=0o700)
    storage = dict(root='/capture-ssd/media', ssd_mount='/capture-ssd')
    mounts = [dict(Type='bind', RW=True, Source=str(ssd), Destination='/capture-ssd')]
    original = Path.stat
    device = original(tmp_path).st_dev + 100

    def stat(path, *args, **kwargs):
        value = original(path, *args, **kwargs)
        if path == ssd or ssd in path.parents:
            fields = list(value)
            fields[2] = device
            return os.stat_result(fields)
        return value

    with mock.patch.object(Path, 'stat', stat), mock.patch('os.path.ismount',
            side_effect=lambda p: Path(p) in (ssd, Path('/'))):
        yield ssd, root, mounts, storage


def test_host_source_on_an_independent_mount_is_accepted(mounted):
    _, root, mounts, storage = mounted
    assert capture_host_mount(mounts, storage) == []
    assert list(root.iterdir()) == []


def test_plain_host_directory_is_rejected_even_if_container_thinks_it_is_a_mount(tmp_path):
    root = tmp_path / 'media'
    root.mkdir(mode=0o700)
    mounts = [dict(Type='bind', RW=True, Source=str(tmp_path), Destination='/capture-ssd')]
    assert capture_host_mount(mounts, dict(root='/capture-ssd/media', ssd_mount='/capture-ssd'))
    assert list(root.iterdir()) == []


@pytest.mark.parametrize('field,value', [('RW', False), ('Type', 'volume'),
                                        ('Destination', '/different'), ('Source', '/missing-ssd')])
def test_invalid_docker_mount_evidence_is_rejected(mounted, field, value):
    _, _, mounts, storage = mounted
    mounts[0][field] = value
    assert capture_host_mount(mounts, storage)


@pytest.mark.parametrize('storage', [None, {}, {'root': '/capture-ssd/media'},
                                    dict(root='/outside/media', ssd_mount='/capture-ssd'),
                                    dict(root='/capture-ssd/../media', ssd_mount='/capture-ssd'),
                                    dict(root='relative', ssd_mount='/capture-ssd')])
def test_unproven_container_storage_mapping_is_rejected(mounted, storage):
    _, _, mounts, _ = mounted
    assert capture_host_mount(mounts, storage)


def test_duplicate_mount_destination_does_not_choose_an_arbitrary_source(mounted):
    _, _, mounts, storage = mounted
    assert capture_host_mount(mounts * 2, storage)


def test_missing_host_mount_and_public_root_are_rejected(mounted):
    _, root, mounts, storage = mounted
    with mock.patch('os.path.ismount', side_effect=lambda p: Path(p) == Path('/')):
        assert capture_host_mount(mounts, storage)
    root.chmod(0o755)
    assert capture_host_mount(mounts, storage)


def test_symlink_under_host_source_is_rejected(mounted):
    ssd, root, mounts, storage = mounted
    (ssd / 'alias').symlink_to(root, target_is_directory=True)
    storage['root'] = '/capture-ssd/alias'
    assert capture_host_mount(mounts, storage)


def test_root_disk_requires_explicit_verified_nvme_uuid(tmp_path):
    root = tmp_path / 'media'
    root.mkdir(mode=0o700)
    mounts = [dict(Type='bind', RW=True, Source=str(tmp_path), Destination='/capture-ssd')]
    storage = dict(root='/capture-ssd/media', ssd_mount='/capture-ssd')
    assert capture_host_mount(mounts, storage)
    storage['host_fs_uuid'] = '11111111-2222-3333-4444-555555555555'
    with mock.patch('robot_ops.full_session.capture_nvme_uuid', return_value=False):
        assert capture_host_mount(mounts, storage)
    with mock.patch('robot_ops.full_session.capture_nvme_uuid', return_value=True):
        assert capture_host_mount(mounts, storage) == []


@pytest.mark.parametrize('device,uuid,fs,expected', [
    ('/dev/nvme0n1p2', '11111111-2222-3333-4444-555555555555', 'ext4', True),
    ('/dev/mmcblk0p2', '11111111-2222-3333-4444-555555555555', 'ext4', False),
    ('/dev/nvme0n1p2', 'different-uuid', 'ext4', False),
    ('/dev/nvme0n1p2', None, 'tmpfs', False),
])
def test_pinned_uuid_also_requires_nvme_device_and_ext4(device, uuid, fs, expected):
    result = SimpleNamespace(returncode=0, stdout=json.dumps(dict(filesystems=[
        dict(source=device, uuid=uuid, fstype=fs)])).encode())
    with mock.patch('robot_ops.full_session.subprocess.run', return_value=result), \
            mock.patch.object(Path, 'stat', return_value=SimpleNamespace(st_mode=stat.S_IFBLK)):
        assert capture_nvme_uuid(Path('/some/host/path'), '11111111-2222-3333-4444-555555555555') is expected
