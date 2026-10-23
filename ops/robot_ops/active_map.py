"""Single approved deployment map for GFA26SE22-HSMIBot.

Importing, checking or printing a map never starts ROS/Docker or accesses a device.
Maps that predate this registration remain untouched and never serve as fallback.
"""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile

# Keep the only registry in the existing ROS workspace bind, so the host CLI
# and source-based Nav2 launch read the same file without another Docker mount.
CONFIG_REL = Path('ros2_ws/src/navigation/config/active-map.json')
MAPS_REL = Path('ros2_ws/src/slam/maps')
DOCKER_MAPS_DIR = '/home/ubuntu/ros2_ws/src/slam/maps'
NAME_RE = re.compile(r'[a-zA-Z][a-zA-Z0-9_-]{0,63}\.yaml\Z')
HASH_RE = re.compile(r'[0-9a-f]{64}\Z')
MAP_FIELDS = {'image', 'resolution', 'origin', 'occupied_thresh', 'free_thresh'}


class MapPolicyError(Exception):
    """Only a constant code, never a filesystem path, is exposed to the CLI."""


def require(ok, code):
    if not ok:
        raise MapPolicyError(code)


def repo_root():
    return Path(__file__).resolve().parents[2]


def sha256_file(path):
    h = hashlib.sha256()
    with path.open('rb') as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def _map_file(root, name):
    require(type(name) is str and NAME_RE.fullmatch(name), 'INVALID_MAP_NAME')
    maps = root / MAPS_REL
    require(maps.is_dir() and not maps.is_symlink(), 'MAP_DIRECTORY_MISSING')
    path = maps / name
    require(path.is_file() and not path.is_symlink(), 'MAP_FILE_MISSING')
    require(path.stat().st_size <= 1024 * 1024, 'MAP_YAML_TOO_LARGE')
    return path


def _read_yaml(path):
    try:
        import yaml
    except ImportError:
        raise MapPolicyError('PYTHON_YAML_REQUIRED')
    try:
        obj = yaml.safe_load(path.read_bytes())
    except (OSError, ValueError, yaml.YAMLError):
        raise MapPolicyError('MAP_YAML_INVALID')
    require(type(obj) is dict and MAP_FIELDS <= set(obj), 'MAP_YAML_INVALID')
    require(type(obj['image']) is str and obj['image'], 'MAP_IMAGE_INVALID')
    require(type(obj['origin']) is list and len(obj['origin']) == 3 and
            all(type(x) in (int, float) and math.isfinite(x) for x in obj['origin']),
            'MAP_ORIGIN_INVALID')
    require(type(obj['resolution']) in (int, float) and
            math.isfinite(obj['resolution']) and 0 < obj['resolution'] <= 1,
            'MAP_RESOLUTION_INVALID')
    free, occupied = obj['free_thresh'], obj['occupied_thresh']
    require(type(free) in (int, float) and type(occupied) in (int, float) and
            0 <= free < occupied <= 1, 'MAP_THRESHOLDS_INVALID')
    require(obj.get('mode', 'trinary') in ('trinary', 'scale', 'raw'), 'MAP_MODE_INVALID')
    require(obj.get('negate', 0) in (0, 1), 'MAP_NEGATE_INVALID')
    return obj


def _image_file(root, map_path, mapping):
    # Restrict images to the map directory, not a symlink or external path.
    name = mapping['image']
    require(name == Path(name).name and not Path(name).is_absolute() and
            Path(name).suffix.lower() in ('.pgm', '.png', '.jpg', '.jpeg'),
            'MAP_IMAGE_INVALID')
    image = root / MAPS_REL / name
    require(image.is_file() and not image.is_symlink(), 'MAP_IMAGE_MISSING')
    require(image.stat().st_size > 0, 'MAP_IMAGE_EMPTY')
    return image


def fingerprint(root, name):
    path = _map_file(root, name)
    mapping = _read_yaml(path)
    image = _image_file(root, path, mapping)
    return {'map_name': name,
            'image_name': image.name,
            'yaml_sha256': sha256_file(path),
            'image_sha256': sha256_file(image)}


def _configuration(root):
    path = root / CONFIG_REL
    try:
        obj = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError, UnicodeError):
        raise MapPolicyError('MAP_CONFIG_MISSING_OR_INVALID')
    require(type(obj) is dict and set(obj) == {'schema_version', 'active_map'} and
            obj['schema_version'] == '1.0', 'MAP_CONFIG_INVALID')
    return obj


def inspect(root=None):
    root = Path(root) if root is not None else repo_root()
    try:
        record = _configuration(root)['active_map']
        if record is None:
            return {'status': 'BLOCKED', 'code': 'ACTIVE_MAP_NOT_REGISTERED',
                    'map_name': None, 'docker_map_path': None, 'yaml_sha256': None, 'image_sha256': None}
        require(type(record) is dict and set(record) ==
                {'map_name', 'image_name', 'yaml_sha256', 'image_sha256'},
                'MAP_CONFIG_INVALID')
        require(all(type(record[k]) is str and HASH_RE.fullmatch(record[k]) for k in
                    ('yaml_sha256', 'image_sha256')), 'MAP_CONFIG_INVALID')
        measured = fingerprint(root, record['map_name'])
        require(measured == record, 'ACTIVE_MAP_CHANGED')
        return {'status': 'REGISTERED', 'code': 'MAP_FILES_MATCH_REGISTRATION',
                'map_name': record['map_name'],
                'docker_map_path': DOCKER_MAPS_DIR + '/' + record['map_name'],
                'yaml_sha256': record['yaml_sha256'], 'image_sha256': record['image_sha256']}
    except MapPolicyError as exc:
        return {'status': 'BLOCKED', 'code': str(exc),
                'map_name': None, 'docker_map_path': None, 'yaml_sha256': None, 'image_sha256': None}


def register(name, root=None, replace=False):
    root = Path(root) if root is not None else repo_root()
    previous = _configuration(root)
    require(previous['active_map'] is None or replace,
            'MAP_ALREADY_REGISTERED_USE_REPLACE')
    record = fingerprint(root, name)
    path = root / CONFIG_REL
    # Atomic replace; no original maps or images are written/renamed.
    fd, tmp_name = tempfile.mkstemp(prefix='.active-map-', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as out:
            json.dump({'schema_version': '1.0', 'active_map': record}, out,
                      indent=2, sort_keys=True)
            out.write('\n')
            out.flush()
            os.fsync(out.fileno())
        os.replace(tmp_name, path)
    finally:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
    return inspect(root)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Register exactly one deployment map; no runtime actions.')
    sub = parser.add_subparsers(dest='action', required=True)
    sub.add_parser('status', help='Read-only map readiness (no fallback).')
    sub.add_parser('path', help='Print the registered Docker YAML path only when verified.')
    sub.add_parser('nav-args', help='Print verified Nav2 CLI key=value arguments (never executes).')
    child = sub.add_parser('register', help='Pin a new map by name and hashes.')
    child.add_argument('name', help='Existing .yaml filename in ros2_ws/src/slam/maps/')
    child.add_argument('--replace', action='store_true', help='Explicitly replace previously registered map.')
    args = parser.parse_args(argv)
    try:
        report = (register(args.name, replace=args.replace) if args.action == 'register'
                  else inspect())
        if args.action == 'nav-args':
            if report['status'] != 'REGISTERED':
                print(report['code'], file=sys.stderr)
                return 2
            print('map_yaml:=' + report['docker_map_path'])
            print('map_yaml_sha256:=' + report['yaml_sha256'])
            print('map_image_sha256:=' + report['image_sha256'])
            return 0
        if args.action == 'path':
            if report['status'] == 'REGISTERED':
                print(report['docker_map_path'])
                return 0
            print(report['code'], file=sys.stderr)
            return 2
        print(json.dumps(report, sort_keys=True))
        return 0 if report['status'] == 'REGISTERED' else 2
    except MapPolicyError as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
