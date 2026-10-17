#!/bin/bash
# This release only supports disabled feature flags. No implicit execution.
set -eo pipefail
if [[ $# == 0 || ( $# == 1 && $1 == --help ) ]]; then
    echo 'Gateway NOT_STARTED. Use --verify-image, or --verify/--run --config ABS_PATH --state-mount ABS_PATH --media-mount ABS_PATH.'
    exit 0
fi
case "$1" in
    --verify-image) [[ $# == 1 ]] || { echo 'GATEWAY_ARGUMENTS_INVALID' >&2; exit 64; } ;;
    --verify|--run) ;;
    *) echo 'GATEWAY_ARGUMENTS_INVALID' >&2; exit 64 ;;
esac
unset PYTHONHOME PYTHONPATH VIRTUAL_ENV
export PATH=/opt/robot-gateway/venv/bin:/usr/bin:/bin
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source /opt/robot-gateway/install/local_setup.bash
exec /opt/robot-gateway/venv/bin/python -B - "$@" <<'GATEWAY_PY'
import ast
import fcntl
import importlib
import importlib.metadata
import json
import os
from pathlib import Path
import re
import stat
import sys

PREFIX = Path('/opt/robot-gateway')
PYTHON = PREFIX / 'venv/bin/python'
EXECUTABLE = PREFIX / 'install/robot_gateway/lib/robot_gateway/robot_gateway_node'
sys.path.insert(0, str(PREFIX / 'inspection'))
from robot_ops.inspection import FLAGS, ReadOnlySystem, _gateway_mapping


class Rejected(Exception):
    pass


def require(condition):
    if not condition:
        raise Rejected


def canonical(value):
    require(isinstance(value, str) and value.startswith('/') and value != '/')
    require(not any(c.isspace() or ord(c) < 32 for c in value))
    path = Path(value)
    require(str(path) == value and '..' not in path.parts)
    require(path.resolve(strict=True) == path)
    return path


def check_runtime():
    require(sys.version_info[:2] == (3, 10) and sys.prefix == str(PREFIX / 'venv'))
    require(os.geteuid() == 1000 and os.uname().machine == 'aarch64')
    # Validate both metadata pins and the modules actually imported by this Python.
    modules = {'websockets': 'websockets', 'jsonschema': 'jsonschema', 'attrs': 'attrs',
               'jsonschema-specifications': 'jsonschema_specifications',
               'referencing': 'referencing', 'rpds-py': 'rpds',
               'typing_extensions': 'typing_extensions'}
    lines = ReadOnlySystem().read(PREFIX / 'requirements-realtime.txt', 4096).decode('ascii')
    pins = {}
    for line in lines.splitlines():
        if not line or line.startswith('#'):
            continue
        match = re.fullmatch(r'([A-Za-z0-9_-]+)==([0-9]+(?:\.[0-9]+)+)', line)
        require(match is not None and match[1] not in pins)
        pins[match[1]] = match[2]
    require(set(pins) == set(modules))
    for name, version in pins.items():
        require(importlib.metadata.version(name) == version)
        module = importlib.import_module(modules[name])
        require(Path(module.__file__).resolve().is_relative_to(PREFIX / 'venv'))
    for module in ('rclpy', 'std_msgs.msg', 'nav_msgs.msg', 'geometry_msgs.msg',
                   'tf2_ros', 'ament_index_python', 'yaml', 'sqlite3',
                   'websockets.asyncio.client', 'robot_gateway.node',
                   'robot_gateway.realtime_transport', 'robot_gateway.map_ros',
                   'robot_gateway.realtime_protocol', 'robot_gateway.map_protocol'):
        imported = importlib.import_module(module)
        if module.startswith('robot_gateway.'):
            require(Path(imported.__file__).resolve().is_relative_to(PREFIX / 'install'))
    entries = importlib.metadata.distribution('robot-gateway').entry_points
    require(any(e.group == 'console_scripts' and e.name == 'robot_gateway_node'
                and e.value == 'robot_gateway.node:main' for e in entries))
    script = ReadOnlySystem().read(EXECUTABLE, 16384).decode('utf-8')
    require(script.startswith('#!/usr/bin/python3\n'))
    require('robot_gateway_node' in script and 'console_scripts' in script)
    ast.parse(script, feature_version=(3, 10))
    # Import compatibility only: never call main, rclpy.init, or any Store here.


def mount_path(value):
    # mountinfo has exactly four permitted octal escapes. Reject unknown escapes,
    # controls, traversal and noncanonical paths instead of guessing their meaning.
    require(re.search(r'\\(?!040|011|012|134)', value) is None)
    decoded = re.sub(r'\\(040|011|012|134)', lambda m: chr(int(m[1], 8)), value)
    path = Path(decoded)
    require(decoded.startswith('/') and not decoded.startswith('//')
            and str(path) == decoded and '..' not in path.parts)
    require(not any(ord(c) < 32 or ord(c) == 127 for c in decoded))
    return path


def mount_records(text):
    require(isinstance(text, str) and 0 < len(text) <= 1048576)
    require(text.endswith('\n') and '\r' not in text)
    records, identifiers = {}, set()
    for line in text.split('\n')[:-1]:
        fields = line.split(' ')
        require(all(fields) and fields.count('-') == 1)
        split = fields.index('-')
        require(split >= 6 and len(fields) == split + 4)
        require(re.fullmatch(r'[1-9][0-9]*', fields[0]) is not None)
        require(re.fullmatch(r'[0-9]+', fields[1]) is not None)
        require(fields[0] not in identifiers)
        identifiers.add(fields[0])
        require(re.fullmatch(r'[0-9]+:[0-9]+', fields[2]) is not None)
        device = tuple(int(v) for v in fields[2].split(':'))
        root, target = mount_path(fields[3]), mount_path(fields[4])
        optional_names = set()
        for optional in fields[6:split]:
            require(optional == 'unbindable' or re.fullmatch(
                r'(shared|master|propagate_from):[1-9][0-9]*', optional))
            name = optional.split(':')[0]
            require(name not in optional_names)
            optional_names.add(name)
        options, super_options = set(fields[5].split(',')), set(fields[split + 3].split(','))
        require('' not in options and '' not in super_options)
        require(len(options & {'rw', 'ro'}) == 1 and len(super_options & {'rw', 'ro'}) == 1)
        require(str(target) not in records)
        records[str(target)] = (options, fields[split + 1], super_options, device, root)
    return records


def pinned_directory(path):
    # Walk from / through O_NOFOLLOW directory descriptors: no check/open symlink
    # gap. Keep every ancestor pinned until the second walk has been compared.
    descriptors = []
    try:
        descriptors.append(os.open('/', os.O_PATH | os.O_DIRECTORY | os.O_CLOEXEC))
        for part in path.parts[1:]:
            descriptors.append(os.open(part, os.O_PATH | os.O_DIRECTORY |
                                       os.O_NOFOLLOW | os.O_CLOEXEC,
                                       dir_fd=descriptors[-1]))
        return descriptors
    except BaseException:
        for fd in reversed(descriptors):
            os.close(fd)
        raise


def directory_identity(fd):
    info = os.fstat(fd)
    require(stat.S_ISDIR(info.st_mode) and info.st_nlink > 0)
    return (info.st_dev, info.st_ino, info.st_uid, stat.S_IMODE(info.st_mode))


def validate_storage(mapping, state_mount, media_mount, mountinfo):
    state = canonical(mapping['state_dir'])
    media = canonical(mapping['media_root'])
    state_mount, media_mount = canonical(state_mount), canonical(media_mount)
    require(state.is_relative_to(state_mount) and media.is_relative_to(media_mount))
    require(not state.is_relative_to(media) and not media.is_relative_to(state))
    records = mount_records(mountinfo)
    backing, held, identities = [], [], []
    try:
        for path, parent, writable in ((state, state_mount, True), (media, media_mount, False)):
            require(str(parent) in records)
            ancestors = [p for p in records if path.is_relative_to(Path(p))]
            effective = max(ancestors, key=lambda p: len(Path(p).parts))
            require(effective == str(parent))
            # Reject every descendant mount, including mounts hiding individual
            # database files or media subdirectories, not just path ancestors.
            require(not any(Path(p) != path and Path(p).is_relative_to(path) for p in records))
            options, filesystem, super_options, device, root = records[effective]
            require(filesystem in ('ext4', 'xfs', 'btrfs'))
            require(not writable or ('rw' in options and 'rw' in super_options))
            backing.append((device, root / path.relative_to(parent)))
            descriptors = pinned_directory(path)
            held.append(descriptors)
            chain = [directory_identity(fd) for fd in descriptors]
            identities.append(chain)
            actual = os.fstat(descriptors[-1])
            require((os.major(actual.st_dev), os.minor(actual.st_dev)) == device)
            # Retain pathname permission checks as well as descriptor checks.
            info = path.stat()
            expected = (info.st_dev, info.st_ino, info.st_uid, stat.S_IMODE(info.st_mode))
            require(expected == chain[-1])
            require(info.st_uid == os.geteuid())
            require(stat.S_IMODE(info.st_mode) == 0o700 if writable else not info.st_mode & 0o022)
        if backing[0][0] == backing[1][0]:
            a, b = backing[0][1], backing[1][1]
            require(not a.is_relative_to(b) and not b.is_relative_to(a))
        # Independent inode evidence detects aliases even if mount roots differ.
        require(identities[0][-1][:2] not in [i[:2] for i in identities[1]])
        require(identities[1][-1][:2] not in [i[:2] for i in identities[0]])
        for path, previous in zip((state, media), identities):
            again = pinned_directory(path)
            try:
                require([directory_identity(fd) for fd in again] == previous)
            finally:
                for fd in reversed(again):
                    os.close(fd)
        # Recheck pinned descriptors too (unlink, ownership or permission changes).
        require([[directory_identity(fd) for fd in chain] for chain in held] == identities)
    finally:
        for chain in reversed(held):
            for fd in reversed(chain):
                os.close(fd)
    # No databases, file contents, writes, locks, or directory creation.


def read_mountinfo():
    with open('/proc/self/mountinfo', encoding='ascii') as stream:
        text = stream.read(1048577)
    require(len(text) <= 1048576)
    return text


def validate_config(path):
    path = canonical(path)
    mapping = _gateway_mapping(ReadOnlySystem().read(path, 65536).decode('utf-8'))
    require(all(mapping[flag] is False for flag in FLAGS))
    require(all(key in mapping for key in ('state_dir', 'media_root', 'producer_media_root')))
    require(all(not mapping.get(key, '') for key in
                ('upload_url', 'token_file', 'ca_file', 'realtime_url',
                 'realtime_token_file', 'realtime_ca_file')))
    from robot_gateway.config import Config
    Config(**mapping)  # Business validation; no filesystem/network initialization.
    require(len(json.dumps(mapping).encode('ascii')) <= 65536)
    return mapping


def main(argv):
    # Parse a fixed grammar: no forwarding of ROS arguments, flags, or shell text.
    if argv == ['--verify-image']:
        check_runtime()
        print('GATEWAY_IMAGE_IMPORTS_VERIFIED; NOT_STARTED')
        return 0
    require(len(argv) == 7 and argv[0] in ('--verify', '--run'))
    require(argv[1] == '--config' and argv[3] == '--state-mount' and argv[5] == '--media-mount')
    check_runtime()
    mapping = validate_config(argv[2])
    mountinfo = read_mountinfo()
    validate_storage(mapping, argv[4], argv[6], mountinfo)
    require(read_mountinfo() == mountinfo)
    if argv[0] == '--verify':
        print('GATEWAY_CONFIGURATION_VERIFIED; NOT_STARTED; BACKEND_UNVERIFIED')
        return 0
    # Pass a sealed in-memory copy: replacing the original YAML after verification
    # cannot enable a feature when the node re-reads its configuration.
    fd = os.memfd_create('gateway-disabled-config', os.MFD_ALLOW_SEALING)
    try:
        data = json.dumps(mapping).encode('ascii')
        with os.fdopen(os.dup(fd), 'wb') as stream:
            stream.write(data)
        os.lseek(fd, 0, os.SEEK_SET)
        fcntl.fcntl(fd, fcntl.F_ADD_SEALS, fcntl.F_SEAL_WRITE | fcntl.F_SEAL_GROW |
                    fcntl.F_SEAL_SHRINK | fcntl.F_SEAL_SEAL)
        os.set_inheritable(fd, True)
        # Explicit interpreter bypasses the inspected console script's shebang.
        os.execv(str(PYTHON), [str(PYTHON), str(EXECUTABLE), '--config',
                               f'/proc/self/fd/{fd}'])
    finally:
        os.close(fd)
    raise Rejected


if __name__ == '__main__':
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception:
        print('GATEWAY_VERIFICATION_REJECTED; NOT_STARTED', file=sys.stderr)
        sys.exit(64)
GATEWAY_PY
