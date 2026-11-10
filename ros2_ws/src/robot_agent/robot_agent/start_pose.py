"""Offline START validation shared by the registered-map launch and FULL admission.

Only the selected MVP's trinary PGM map is supported. A free *point* is not a
measured footprint/clearance, nor evidence of the robot's physical placement.
"""

import hashlib
import json
import math
import numbers
import os
from pathlib import Path
import re

# Repository default value of config/active-map.json. FULL pins whatever map that registry names
# (hash-verified); only the Mode Manager's Apply Map / Rollback flow changes it on the robot.
OFFICIAL_MAP = 'map_apartment_20261104.yaml'
# Same pattern as ops/robot_ops/active_map.NAME_RE (that module is host-only, not importable here).
REGISTERED_MAP = re.compile(r'[a-zA-Z][a-zA-Z0-9_-]{0,63}\.yaml\Z')
DEFAULT_ROS_ROOT = '/home/ubuntu/ros2_ws'
NAV_ROOT = Path(DEFAULT_ROS_ROOT) / 'src/navigation'
MAP_ROOT = Path(DEFAULT_ROS_ROOT) / 'src/slam/maps'


def ros_root():
    """REAL default is the Pi bind. SIMULATION sets HSMIBOT_ROS_ROOT to this workspace."""
    return Path(os.environ.get('HSMIBOT_ROS_ROOT', DEFAULT_ROS_ROOT))


def workspace_nav_root():
    return ros_root() / 'src/navigation'


def workspace_map_root():
    return ros_root() / 'src/slam/maps'


def _record(path):
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError('duplicate JSON key')
            result[key] = value
        return result
    return json.loads(Path(path).read_text(), object_pairs_hook=unique)


def finite(value):
    """Accept ROS/numpy scalars. Reject bools and numeric strings."""
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        return False
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError, OverflowError):
        return False


def pgm(path):
    """Read P2/P5 (8/16 bit); never discard binary whitespace or # pixels."""
    data = Path(path).read_bytes()
    offset = 0

    def token():
        nonlocal offset
        while offset < len(data):
            if data[offset:offset + 1] == b'#':
                end = data.find(b'\n', offset)
                offset = len(data) if end < 0 else end + 1
            elif data[offset] in b' \t\r\n\v\f':
                offset += 1
            else:
                break
        start = offset
        while offset < len(data) and data[offset] not in b' \t\r\n\v\f#':
            offset += 1
        if start == offset:
            raise ValueError('truncated PGM')
        return data[start:offset]

    magic, width, height, maximum = token(), int(token()), int(token()), int(token())
    if magic not in (b'P2', b'P5') or not (0 < width * height <= 25000000 and
                                          width > 0 and height > 0 and 0 < maximum <= 65535):
        raise ValueError('invalid PGM header')
    count = width * height
    if magic == b'P2':
        values = [int(token()) for _ in range(count)]
        if any(not 0 <= v <= maximum for v in values):
            raise ValueError('invalid PGM sample')
        return width, height, maximum, values
    if offset >= len(data) or data[offset] not in b' \t\r\n\v\f':
        raise ValueError('invalid PGM separator')
    # One header separator only: a newline/#/space can itself be the first pixel.
    offset += 2 if data[offset:offset + 2] == b'\r\n' else 1
    size = 1 if maximum < 256 else 2
    raster = data[offset:]
    if len(raster) != count * size:
        raise ValueError('truncated or trailing PGM raster')
    values = raster if size == 1 else [int.from_bytes(raster[i:i + 2], 'big')
                                     for i in range(0, len(raster), 2)]
    if any(v > maximum for v in values):
        raise ValueError('invalid PGM sample')
    return width, height, maximum, values


def start_pose(config_path, map_path, params):
    config_path = Path(config_path)
    if config_path.is_symlink() or (config_path.exists() and not config_path.is_file()):
        raise ValueError('START config must be a regular file')
    value = _record(config_path)
    if (not isinstance(value, dict) or
            set(value) != {'schema_version', 'map_name', 'endpoint_key', 'x', 'y', 'yaw'} or
            value['schema_version'] != '1.0' or value['map_name'] != Path(map_path).name or
            not isinstance(value['endpoint_key'], str) or
            not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', value['endpoint_key'])):
        raise ValueError('invalid start pose record')
    x, y, yaw = (value[key] for key in ('x', 'y', 'yaw'))
    if not all(finite(v) for v in (x, y, yaw)) or abs(yaw) > math.pi:
        raise ValueError('invalid start pose value (yaw must be radians in [-pi, pi])')
    validate_map_point(map_path, params, x, y)
    return dict(x=float(x), y=float(y), yaw=float(yaw), endpoint_key=value['endpoint_key'])


def validate_map_point(map_path, params, x, y, require_free=True, raster=None):
    """Same map convention for START and synchronized points; never writes a pose file."""
    if not all(finite(v) for v in (x, y)):
        raise ValueError('invalid map coordinate')
    resolution, origin = params['resolution'], params['origin']
    free, occupied = params['free_thresh'], params['occupied_thresh']
    if (not finite(resolution) or resolution <= 0 or not isinstance(origin, list) or
            len(origin) != 3 or not all(finite(v) for v in origin) or abs(origin[2]) > math.pi or
            not all(finite(v) for v in (free, occupied)) or not 0 <= free < occupied <= 1 or
            type(params['negate']) not in (int, bool) or params['negate'] not in (0, 1) or
            params.get('mode', 'trinary') != 'trinary'):
        raise ValueError('invalid or unsupported map metadata')
    name = params['image']
    if not isinstance(name, str) or name != Path(name).name or Path(name).suffix != '.pgm':
        raise ValueError('START requires the registered PGM image')
    width, height, maximum, pixels = raster if raster is not None else pgm(Path(map_path).parent / name)
    dx, dy = x - origin[0], y - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    mx, my = c * dx + s * dy, -s * dx + c * dy
    extent_x, extent_y = width * resolution, height * resolution
    # Subtraction/rotation can put an exact upper edge one ULP inside. Reject
    # numerically indistinguishable outer edges; never clamp into the last cell.
    epsilon = 1e-12 * max(1.0, abs(x), abs(y), abs(origin[0]), abs(origin[1]), extent_x, extent_y)
    if not (0 <= mx < extent_x and 0 <= my < extent_y) or any(
            math.isclose(v, edge, rel_tol=0, abs_tol=epsilon)
            for v, edge in ((mx, extent_x), (my, extent_y))):
        raise ValueError('start pose outside the map (upper bounds are exclusive)')
    col, row = math.floor(mx / resolution), height - 1 - math.floor(my / resolution)
    if not require_free:
        return col, row
    shade = pixels[row * width + col] / maximum
    occupancy = shade if params['negate'] else 1.0 - shade
    # Nav2 Humble map_io.cpp: strict comparisons; threshold equality is UNKNOWN.
    if occupancy > occupied:
        raise ValueError('START cell is OCCUPIED')
    if not occupancy < free:
        raise ValueError('START cell is UNKNOWN')
    return col, row


def registered_map(nav_root=None, map_root=None):
    """(record, YAML params, sha256 of YAML+image bytes) of the hash-verified registered map; ValueError otherwise."""
    import yaml
    nav_root = Path(nav_root) if nav_root is not None else workspace_nav_root()
    map_root = Path(map_root) if map_root is not None else workspace_map_root()
    registry = _record(nav_root / 'config/active-map.json')
    if not isinstance(registry, dict) or set(registry) != {'schema_version', 'active_map'} or registry['schema_version'] != '1.0':
        raise ValueError('invalid active map registry')
    record = registry['active_map']
    if (not isinstance(record, dict) or
            set(record) != {'map_name', 'image_name', 'yaml_sha256', 'image_sha256'} or
            not isinstance(record['map_name'], str) or not REGISTERED_MAP.fullmatch(record['map_name'])):
        raise ValueError('START requires the registered active map')
    digest = hashlib.sha256()
    for name, expected in ((record['map_name'], record['yaml_sha256']),
                           (record['image_name'], record['image_sha256'])):
        if not isinstance(name, str) or name != Path(name).name:
            raise ValueError('invalid map filename')
        path = map_root / name
        if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError('active map hash mismatch')
        digest.update(path.read_bytes())
    params = yaml.safe_load((map_root / record['map_name']).read_text())
    if params['image'] != record['image_name']:
        raise ValueError('active map image mismatch')
    return record, params, digest


def configured_start(nav_root=None, map_root=None):
    """Validate against the same pinned registry as the launch, without ROS."""
    nav_root = Path(nav_root) if nav_root is not None else workspace_nav_root()
    map_root = Path(map_root) if map_root is not None else workspace_map_root()
    override = os.environ.get('HSMIBOT_START_POSE')
    config = Path(override) if override else nav_root / 'config/start-pose.json'
    if not config.exists() and not config.is_symlink():
        return 'START_POSE_UNCONFIGURED', None
    record, params, digest = registered_map(nav_root, map_root)
    if config.is_symlink():
        raise ValueError('START config must be a regular file')
    start_pose(config, map_root / record['map_name'], params)
    digest.update(config.read_bytes())
    return 'START_POSE_CONFIGURED', digest.hexdigest()
