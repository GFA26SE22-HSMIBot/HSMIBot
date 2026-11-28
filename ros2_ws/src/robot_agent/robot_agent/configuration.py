"""Validated manual-sync snapshot (World Model) and the navigation target check.

Backend resolves endpointKey -> pose from its database; Sync Now is not required to
navigate. A goal only needs to be a FREE cell of the hash-pinned registered map. Zones are
semantic metadata, not Nav2 costmap masks.
"""

from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import re

import yaml

from robot_agent.start_pose import (
    REGISTERED_MAP, finite, pgm, validate_map_point,
    workspace_map_root, workspace_nav_root,
)
from robot_agent.world_model.models import MapModel, EndpointModel, ZoneModel, WorldPoint
from robot_agent.world_model.store import WorldModelStore

HASH = re.compile(r'[a-f0-9]{64}\Z')
UUID = re.compile(r'[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}\Z')
MAX_BYTES = 2 * 1024 * 1024
FRACTION = re.compile(r'\.(\d{1,9})(?=[+-]\d\d:\d\d\Z)')
# map_saver prints 9 decimals while the Backend keeps the registration doubles (e.g. 0.050000001 vs
# 0.05000000074505806); the PGM sha256 already pins the map. Same value as full_ros.MAP_TOLERANCE.
MAP_TOLERANCE = 1e-6


class ConfigurationError(ValueError):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


def keys(value, expected):
    if not isinstance(value, dict) or set(value) != set(expected.split()):
        raise ConfigurationError('CONFIG_INVALID')


def identifier(value):
    if type(value) is not int or not 0 < value <= 9007199254740991:
        raise ConfigurationError('CONFIG_INVALID')
    return value


def text(value, limit=255):
    if not isinstance(value, str) or not value.strip() or len(value) > limit or any(ord(c) < 32 for c in value):
        raise ConfigurationError('CONFIG_INVALID')
    return value


def timestamp(value):
    """ISO-8601 with any 1..9 fractional digits (Java Instant prints nanoseconds); Python 3.10 reads only 3 or 6."""
    value = FRACTION.sub(lambda m: '.' + m[1][:6].ljust(6, '0'), value.replace('Z', '+00:00'))
    return datetime.fromisoformat(value)


def decode(raw):
    if not isinstance(raw, bytes) or len(raw) > MAX_BYTES:
        raise ConfigurationError('CONFIG_INVALID')

    def unique(pairs):
        result = {}
        for k, v in pairs:
            if k in result:
                raise ConfigurationError('CONFIG_INVALID')
            result[k] = v
        return result
    try:
        return json.loads(raw, object_pairs_hook=unique,
                          parse_constant=lambda _: (_ for _ in ()).throw(ConfigurationError('CONFIG_INVALID')))
    except (ValueError, UnicodeError, RecursionError):
        raise ConfigurationError('CONFIG_INVALID') from None


class LocalMap:
    def __init__(self, nav_root=None, map_root=None):
        self.nav_root = Path(nav_root) if nav_root is not None else workspace_nav_root()
        self.map_root = Path(map_root) if map_root is not None else workspace_map_root()
        self.refresh()

    def refresh(self):
        try:
            registry = decode((self.nav_root / 'config/active-map.json').read_bytes())
            keys(registry, 'schema_version active_map')
            record = registry['active_map']
            keys(record, 'map_name image_name yaml_sha256 image_sha256')
            if (registry['schema_version'] != '1.0' or not isinstance(record['map_name'], str) or
                    not REGISTERED_MAP.fullmatch(record['map_name'])):
                raise ValueError()
            for name in ('map_name', 'image_name'):
                if record[name] != Path(record[name]).name:
                    raise ValueError()
            self.map_path = self.map_root / record['map_name']
            for name, digest in (('map_name', 'yaml_sha256'), ('image_name', 'image_sha256')):
                path = self.map_root / record[name]
                if path.is_symlink() or not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != record[digest]:
                    raise ValueError()
            self.params = yaml.safe_load(self.map_path.read_bytes())
            if self.params['image'] != record['image_name']:
                raise ValueError()
            self.raster = pgm(self.map_root / record['image_name'])
            self.record = record
        except Exception:
            raise ConfigurationError('MAP_MISMATCH') from None

    def compatible(self, meta):
        self.refresh()  # A disk/registry change must fence navigation, never silently switch maps.
        keys(meta, 'mapId mapName mapKey status frameId resolution origin width height yamlSha256 imageSha256')
        # yamlSha256 hashes the Backend's own YAML: a Mapping Studio registration re-renders it from the upload
        # doubles, so it never equals the map_saver file. The local file stays pinned by active-map.json; here the
        # same PGM plus resolution/origin/size (as full_ros._same_map) identify the map.
        if (not isinstance(meta['yamlSha256'], str) or not HASH.match(meta['yamlSha256']) or
                meta['imageSha256'] != self.record['image_sha256'] or
                meta['status'] != 'READY' or meta['frameId'] != 'map' or
                type(meta['width']) is not int or type(meta['height']) is not int or
                (meta['width'], meta['height']) != self.raster[:2] or
                not finite(meta['resolution']) or not math.isclose(meta['resolution'], self.params['resolution'], rel_tol=0, abs_tol=MAP_TOLERANCE) or
                not isinstance(meta['origin'], list) or len(meta['origin']) != 3 or
                any(not finite(a) or not math.isclose(a, b, rel_tol=0, abs_tol=MAP_TOLERANCE) for a, b in zip(meta['origin'], self.params['origin']))):
            raise ConfigurationError('MAP_MISMATCH')

    def point(self, x, y, free=True):
        try:
            return validate_map_point(self.map_path, self.params, x, y, free, self.raster)
        except (ValueError, TypeError, OverflowError, KeyError):
            raise ConfigurationError('WAYPOINT_INVALID') from None


def target_permitted(local_map, params):
    """A Backend-resolved goal must be a FREE cell of the pinned official map; never creates a goal itself."""
    try:
        if params.get('frame_id', 'map') != 'map' or not all(finite(params.get(k)) for k in ('x', 'y', 'yaw')):
            return False
        local_map.refresh()  # A disk/registry change must fence navigation, never silently switch maps.
        local_map.point(params['x'], params['y'], free=True)
        return True
    except (ConfigurationError, ValueError, TypeError, AttributeError):
        return False


def polygon(raw, local_map, convex=False):
    if not isinstance(raw, list) or not 3 <= len(raw) <= 256:
        raise ConfigurationError('ZONE_INVALID')
    try:
        points = []
        for p in raw:
            keys(p, 'x y')
            local_map.point(p['x'], p['y'], free=False)
            points.append((float(p['x']), float(p['y'])))
        if len(set(points)) != len(points):
            raise ValueError()
        area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1]))
        if abs(area) <= 1e-12:
            raise ValueError()

        def cross(a, b, c):
            return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

        def intersects(a, b, c, d):
            def on(p, q, r):
                return (abs(cross(p, q, r)) <= 1e-12 and
                        min(p[0], q[0]) <= r[0] <= max(p[0], q[0]) and min(p[1], q[1]) <= r[1] <= max(p[1], q[1]))
            return ((cross(a, b, c) * cross(a, b, d) < 0 and cross(c, d, a) * cross(c, d, b) < 0) or
                    on(a, b, c) or on(a, b, d) or on(c, d, a) or on(c, d, b))

        for i in range(len(points)):
            for j in range(i + 1, len(points)):
                if j == i + 1 or (i == 0 and j == len(points) - 1):
                    continue
                if intersects(points[i], points[(i + 1) % len(points)], points[j], points[(j + 1) % len(points)]):
                    raise ValueError()
        if convex:
            turns = [cross(points[i - 1], points[i], points[(i + 1) % len(points)]) for i in range(len(points))]
            if any(v > 1e-12 for v in turns) and any(v < -1e-12 for v in turns):
                raise ValueError()
        return tuple(WorldPoint(*p) for p in points)
    except (ValueError, TypeError, KeyError):
        raise ConfigurationError('ZONE_INVALID') from None


class AppliedConfiguration:
    def __init__(self, raw, request, local_map):
        if hashlib.sha256(raw).hexdigest() != request['snapshotSha256']:
            raise ConfigurationError('CONFIG_INVALID')
        document = decode(raw)
        keys(document, 'schemaVersion requestId robotId configVersion mapId mapName generatedAt configurationHash configuration')
        if type(document['schemaVersion']) is not int or document['schemaVersion'] != 1:
            raise ConfigurationError('SCHEMA_UNSUPPORTED')
        if any(document[k] != request[k] for k in ('requestId', 'robotId', 'configVersion')):
            raise ConfigurationError('CONFIG_INVALID')
        for name in ('robotId', 'mapId', 'configVersion'):
            identifier(document[name])
        if not isinstance(document['requestId'], str) or not isinstance(document['configurationHash'], str) or not UUID.fullmatch(document['requestId']) or not HASH.fullmatch(document['configurationHash']):
            raise ConfigurationError('CONFIG_INVALID')
        text(document['mapName']); text(document['generatedAt'], 64)
        try:
            if timestamp(document['generatedAt']).tzinfo is None:
                raise ValueError()
        except ValueError:
            raise ConfigurationError('CONFIG_INVALID') from None
        data = document['configuration']
        keys(data, 'map zones endpoints')
        meta = data['map']
        local_map.compatible(meta)
        if identifier(meta['mapId']) != document['mapId'] or meta['mapName'] != document['mapName']:
            raise ConfigurationError('MAP_MISMATCH')
        text(meta['mapKey'])
        if any(not isinstance(data[k], list) or len(data[k]) > 1000 for k in ('zones', 'endpoints')):
            raise ConfigurationError('CONFIG_INVALID')
        zones, endpoints = [], []
        for kind in ('zones', 'endpoints'):
            ids, names = set(), set()
            for item in data[kind]:
                expected = 'id key name mapId type frameId enabled ' + ('wallFollowingEnabled polygon' if kind == 'zones' else 'x y yaw')
                keys(item, expected)
                identifier(item['id']); identifier(item['mapId']); text(item['key']); text(item['name'])
                if item['id'] in ids or item['key'] in names or item['mapId'] != document['mapId'] or item['frameId'] != 'map' or type(item['enabled']) is not bool:
                    raise ConfigurationError('CONFIG_INVALID')
                ids.add(item['id']); names.add(item['key'])
                if kind == 'zones':
                    if item['type'] not in ('KEEP_OUT', 'SPEED', 'NO_STOP') or type(item['wallFollowingEnabled']) is not bool:
                        raise ConfigurationError('ZONE_INVALID')
                    points = polygon(item['polygon'], local_map, item['wallFollowingEnabled'])
                    if item['enabled']:
                        zones.append(ZoneModel(item['id'], document['mapId'], item['name'], item['type'], points))
                else:
                    # SAFE is an emergency-retreat candidate synced for robot selection; not a patrol stop.
                    if item['type'] not in ('WAYPOINT', 'CHARGER', 'PARK', 'SAFE') or not finite(item['yaw']):
                        raise ConfigurationError('WAYPOINT_INVALID')
                    local_map.point(item['x'], item['y'], free=item['enabled'])
                    if item['enabled']:
                        yaw = math.atan2(math.sin(item['yaw']), math.cos(item['yaw']))
                        endpoints.append(EndpointModel(item['id'], document['mapId'], item['name'], item['type'], item['x'], item['y'], yaw, 0.0))
        self.document, self.request, self.raw, self.local_map = document, dict(request), raw, local_map
        self.world_model = WorldModelStore(MapModel(document['mapId'], document['mapName'], str(document['configVersion'])), zones, endpoints, [])
