"""Mapping Studio on the Gateway (docs/contracts/mapping-studio-v1.md sections 2-4).

Mode awareness from the host Mode Manager's status.json, its request spool, the SAVE_MAP bundle written
from the live /map, and best-effort HTTPS uploads of the map preview / saved bundle. The Gateway can only
*request* a mode change or map change: it cannot write the mode file, the map catalog or the registry.
Imports no ROS at module level (telemetry reuses the status reader); HTTP runs on its own worker thread,
never on the 50 ms motion tick.
"""

from array import array
from collections import deque, namedtuple
import hashlib
import json
import math
import os
from pathlib import Path
import re
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

from robot_mqtt_gateway.protocol import Rejected

DEFAULT_MODE_DIR = '/var/lib/hsmibot-mode'
MODES = ('NAVIGATION', 'MAPPING')
STATES = ('ACTIVE', 'SWITCHING', 'FAILED')
# T06 status.json; Multi-Map adds activeMapSha256; auto-mapping adds driveMode.
# An older Mode Manager without the optional keys stays readable.
LEGACY_STATUS_KEYS = {'mode', 'state', 'activeMap', 'previousMap', 'maps', 'lastRequestId', 'lastResult', 'updatedAt'}
OPTIONAL_STATUS_KEYS = {'activeMapSha256', 'driveMode'}
STATUS_KEYS = LEGACY_STATUS_KEYS | OPTIONAL_STATUS_KEYS
DRIVE_MODES = ('AUTO', 'MANUAL')
# A status older than this means the Mode Manager is not serving requests.
STATUS_FRESH_SECONDS = 10.0
# Telemetry ageMs is bounded 0..60000 by the contract; an older status is reported as null.
STATUS_MAX_AGE_SECONDS = 60.0
CLOCK_SKEW_SECONDS = 5.0
STEM = re.compile(r'[A-Za-z][A-Za-z0-9_-]{0,63}')
MAPPING_NAME = re.compile(r'[a-z][a-z0-9_]{2,47}')
UUID = re.compile(r'[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}')
RESULT = re.compile(r'[A-Z0-9_]{1,80}')
SHA256 = re.compile(r'[0-9a-f]{64}')
MAX_MAPS = 32
MAX_MAP_YAML_BYTES = 1024 * 1024
MAX_MAP_IMAGE_BYTES = 64 * 1024 * 1024
MAX_SIDE = 2048
MAX_UPLOAD_BYTES = MAX_SIDE * MAX_SIDE + 64  # contract section 4: a full 2048 x 2048 raster plus its header
PREVIEW_PERIOD_SECONDS = 2.0
SUBSCRIBE_RETRY_SECONDS = 5.0
HTTP_TIMEOUT_SECONDS = 5.0
SAVED_UPLOADS = 3

Grid = namedtuple('Grid', 'width height resolution origin_x origin_y origin_yaw data')


def _trinary_table():
    """map_saver trinary: unknown (-1) 205, occupied (>= 65) 0, free (0..25) 254, anything else 205."""
    table = bytearray(256)
    for byte in range(256):
        value = byte - 256 if byte > 127 else byte
        table[byte] = 205 if value < 0 else 0 if value >= 65 else 254 if value <= 25 else 205
    return bytes(table)


TRINARY = _trinary_table()


def _unique(pairs):
    value = {}
    for key, item in pairs:
        if key in value:
            raise ValueError('duplicate key')
        value[key] = item
    return value


def _read(path, limit):
    fd = os.open(str(path), os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        info = os.fstat(fd)
        if info.st_mode & 0o170000 != 0o100000 or info.st_size > limit:
            raise ValueError('not a bounded regular file')
        return os.read(fd, limit + 1)
    finally:
        os.close(fd)


def _finite(value, bound):
    return type(value) in (int, float) and math.isfinite(value) and abs(value) <= bound


def parse_status(raw):
    """The Mode Manager status.json, strictly; raises ValueError."""
    value = json.loads(raw, object_pairs_hook=_unique,
                       parse_constant=lambda _: (_ for _ in ()).throw(ValueError('constant')))
    maps = value.get('maps') if isinstance(value, dict) else None
    keys = set(value) if isinstance(value, dict) else set()
    if (not isinstance(value, dict) or not LEGACY_STATUS_KEYS <= keys <= STATUS_KEYS or
            value['mode'] not in MODES or
            value['state'] not in STATES or not isinstance(maps, list) or len(maps) > MAX_MAPS or
            not all(isinstance(m, str) and STEM.fullmatch(m) for m in maps) or len(set(maps)) != len(maps) or
            not _finite(value['updatedAt'], 1e11) or value['updatedAt'] <= 0):
        raise ValueError('invalid status')
    value.setdefault('activeMapSha256', None)
    value.setdefault('driveMode', None)
    for key, pattern in (('activeMap', STEM), ('activeMapSha256', SHA256), ('previousMap', STEM),
                         ('lastRequestId', UUID), ('lastResult', RESULT)):
        if value[key] is not None and not (isinstance(value[key], str) and pattern.fullmatch(value[key])):
            raise ValueError('invalid status')
    if value['driveMode'] is not None and value['driveMode'] not in DRIVE_MODES:
        raise ValueError('invalid status')
    if value['mode'] != 'MAPPING' and value['driveMode'] is not None:
        raise ValueError('invalid status')  # driveMode only meaningful while Mapping
    if value['activeMap'] is None and value['activeMapSha256'] is not None:
        raise ValueError('invalid status')  # a hash is only ever the active map's
    return value


def read_status(path, wall):
    """('ABSENT'|'INVALID', None, None) or ('OK', status, age seconds >= 0)."""
    try:
        status = parse_status(_read(path, 16384))
    except FileNotFoundError:
        return 'ABSENT', None, None
    except (OSError, ValueError, UnicodeError, RecursionError):
        return 'INVALID', None, None
    age = wall - status['updatedAt']
    if age < -CLOCK_SKEW_SECONDS:
        return 'INVALID', None, None
    return 'OK', status, max(0.0, age)


def telemetry_mode(path, wall):
    """(present, value): absent file -> key omitted; unreadable/invalid or older than 60 s -> null."""
    kind, status, age = read_status(path, wall)
    if kind == 'ABSENT':
        return False, None
    if kind != 'OK' or age > STATUS_MAX_AGE_SECONDS:
        return True, None
    value = {key: status[key] for key in STATUS_KEYS - {'updatedAt'}}
    value['maps'] = list(status['maps'])
    value['ageMs'] = min(int(round(age * 1000)), 60000)
    return True, value


def catalog_image_sha256(root, name):
    """SHA-256 of the PGM the catalog map <root>/<name>.yaml names; never follows a symlink.

    Rejected('MAP_NOT_FOUND') without that YAML, Rejected('MAP_HASH_MISMATCH') for any other problem."""
    root = Path(root)
    try:
        raw = _read(root / (name + '.yaml'), MAX_MAP_YAML_BYTES)
    except FileNotFoundError:
        raise Rejected('MAP_NOT_FOUND') from None
    except (OSError, ValueError):
        raise Rejected('MAP_HASH_MISMATCH') from None
    try:
        import yaml
        image = yaml.safe_load(raw)['image']
        if not isinstance(image, str) or image != Path(image).name or not image.endswith('.pgm'):
            raise ValueError('image')
        fd = os.open(str(root / image), os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        try:
            info = os.fstat(fd)
            if info.st_mode & 0o170000 != 0o100000 or not 0 < info.st_size <= MAX_MAP_IMAGE_BYTES:
                raise ValueError('image file')
            digest = hashlib.sha256()
            for chunk in iter(lambda: os.read(fd, 1024 * 1024), b''):
                digest.update(chunk)
        finally:
            os.close(fd)
    except Exception:
        raise Rejected('MAP_HASH_MISMATCH') from None
    return digest.hexdigest()


def grid_from_message(msg):
    """A validated copy of a nav_msgs/OccupancyGrid, or None (wrong frame, oversized or inconsistent)."""
    try:
        info = msg.info
        width, height, resolution = int(info.width), int(info.height), float(info.resolution)
        position, q = info.origin.position, info.origin.orientation
        x, y = float(position.x), float(position.y)
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        data = msg.data
        raw = data.tobytes() if hasattr(data, 'tobytes') else array('b', data).tobytes()
        if (msg.header.frame_id.lstrip('/') != 'map' or not 1 <= width <= MAX_SIDE or not 1 <= height <= MAX_SIDE or
                len(raw) != width * height or not (math.isfinite(resolution) and 0 < resolution <= 1) or
                not all(math.isfinite(v) and abs(v) <= 10000 for v in (x, y)) or not math.isfinite(yaw)):
            return None
        return Grid(width, height, resolution, x, y, yaw, raw)
    except (AttributeError, TypeError, ValueError, OverflowError):
        return None


def to_pgm(grid):
    """Binary 8-bit PGM, trinary like map_saver, row 0 = top = highest y (OccupancyGrid row 0 is the bottom)."""
    body = grid.data.translate(TRINARY)
    width = grid.width
    rows = (body[row * width:(row + 1) * width] for row in range(grid.height - 1, -1, -1))
    return b'P5\n%d %d\n255\n' % (width, grid.height) + b''.join(rows)


def _decimal(value):
    # Plain decimals: PyYAML would read an exponent form like 1e-05 as a string.
    return '{:.9f}'.format(value)


def map_yaml(name, grid):
    return ('image: %s.pgm\nmode: trinary\nresolution: %s\norigin: [%s, %s, %s]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.196\n' % (
                name, _decimal(grid.resolution), _decimal(grid.origin_x), _decimal(grid.origin_y),
                _decimal(grid.origin_yaw))).encode()


def _atomic(path, raw):
    path = Path(path)
    fd, temp = tempfile.mkstemp(prefix='.' + path.name + '.', suffix='.tmp', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'wb') as out:
            os.fchmod(out.fileno(), 0o644)  # the Mode Manager runs as another (host) user
            out.write(raw)
            out.flush()
            os.fsync(out.fileno())
        os.replace(temp, path)
    except BaseException:
        try:
            os.unlink(temp)
        except OSError:
            pass
        raise


class MapUploader:
    """Latest-wins preview slot plus the last saved bundles; one daemon worker does all HTTPS."""

    def __init__(self, client, clock=time.time):
        self.client, self.clock = client, clock
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.preview, self.saved = None, deque(maxlen=SAVED_UPLOADS)
        self.thread = None
        self.closed = False
        self.sequence = 0
        self.last_error = None
        self.delivered = 0

    def _ensure(self):
        if self.thread is None or not self.thread.is_alive():
            self.thread = threading.Thread(target=self._run, name='mapping-upload', daemon=True)
            self.thread.start()
        self.wake.set()

    def submit_preview(self, grid):
        with self.lock:
            if self.closed:
                return
            self.preview = grid
            self._ensure()

    def submit_saved(self, name, grid, pgm):
        with self.lock:
            if self.closed:
                return
            self.saved.append((name, grid, pgm))
            self._ensure()

    def _next(self):
        with self.lock:
            if self.saved:
                name, grid, pgm = self.saved.popleft()
                return 'saved-maps/' + name, grid, pgm
            if self.preview is not None:
                grid, self.preview = self.preview, None
                return 'preview', grid, None
            return None

    def _run(self):
        while not self.closed:
            item = self._next()
            if item is None:
                self.wake.wait(1.0)
                self.wake.clear()
                continue
            suffix, grid, pgm = item
            try:
                self.post(suffix, grid, to_pgm(grid) if pgm is None else pgm)
            except Exception:
                self.last_error = 'UPLOAD_FAILED'

    def post(self, suffix, grid, pgm):
        if len(pgm) > MAX_UPLOAD_BYTES:
            self.last_error = 'MAPPING_UPLOAD_TOO_LARGE'
            return False
        # Epoch milliseconds keep the sequence increasing across Gateway restarts (Backend 409 on <= stored).
        self.sequence = max(self.sequence + 1, int(self.clock() * 1000))
        settings = self.client.settings
        query = urllib.parse.urlencode(dict(sequence=self.sequence, resolution=repr(grid.resolution),
                                            originX=repr(grid.origin_x), originY=repr(grid.origin_y),
                                            width=grid.width, height=grid.height))
        url = '%s/api/gateway/robots/%d/mapping/%s?%s' % (settings.base_url.rstrip('/'), settings.robot_id,
                                                          suffix, query)
        request = urllib.request.Request(url, data=pgm, method='POST', headers={
            'X-Robot-Gateway-Key': settings.key, 'Content-Type': 'image/x-portable-graymap',
            'Accept': 'application/json'})
        try:
            with self.client.open(request, timeout=HTTP_TIMEOUT_SECONDS) as response:
                ok = response.status in (200, 204)
        except urllib.error.HTTPError as error:
            self.last_error = 'HTTP_%d' % error.code
            return False
        except Exception:
            self.last_error = 'UPLOAD_FAILED'
            return False
        if ok:
            self.delivered += 1
            self.last_error = None
        else:
            self.last_error = 'UPLOAD_FAILED'
        return ok

    def close(self):
        with self.lock:
            self.closed = True
        self.wake.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)


class MappingSupport:
    def __init__(self, mode_dir=None, client=None, clock=time.time, monotonic=time.monotonic, map_root=None):
        self.mode_dir = Path(mode_dir or os.environ.get('HSMIBOT_MODE_DIR') or DEFAULT_MODE_DIR)
        self.status_path = self.mode_dir / 'status.json'
        self.requests, self.pending = self.mode_dir / 'requests', self.mode_dir / 'pending-maps'
        self.clock, self.monotonic = clock, monotonic
        self.map_root = map_root
        self.uploader = MapUploader(client, clock) if client is not None else None
        self.subscription = None
        self.grid, self.grid_version, self.sent_version = None, 0, 0
        self.next_preview = self.retry_at = 0.0
        self._cache_key, self._cache = None, ('ABSENT', None, None)

    # ----- mode awareness -----
    def _status(self):
        """The status file, re-parsed only when it changed on disk."""
        try:
            info = os.stat(self.status_path, follow_symlinks=False)
            key = (info.st_ino, info.st_mtime_ns, info.st_size)
        except FileNotFoundError:
            key = None
        except OSError:
            key = 'error'
        if key != self._cache_key or key is None:
            self._cache_key = key
            kind, status, _age = read_status(self.status_path, self.clock())
            self._cache = (kind, status)
        return self._cache

    def mode(self):
        """Declared mode: MAPPING only from a valid status saying so; absent/invalid status is NAVIGATION."""
        kind, status = self._status()
        return status['mode'] if kind == 'OK' else 'NAVIGATION'

    def drive_mode(self):
        """AUTO|MANUAL while MAPPING ACTIVE; None when not mapping or an older Mode Manager omitted it."""
        kind, status = self._status()
        if kind != 'OK' or status['mode'] != 'MAPPING' or status['state'] != 'ACTIVE':
            return None
        value = status.get('driveMode')
        return value if value in DRIVE_MODES else 'MANUAL'

    def navigation_allowed(self):
        """Missions/Direct Goals: no Mode Manager at all, or a valid status in NAVIGATION that is not switching."""
        kind, status = self._status()
        if kind == 'ABSENT':
            return True
        return kind == 'OK' and status['mode'] == 'NAVIGATION' and status['state'] != 'SWITCHING'

    def manager_status(self):
        kind, status, age = read_status(self.status_path, self.clock())
        if (kind != 'OK' or age > STATUS_FRESH_SECONDS or not self.requests.is_dir() or
                self.requests.is_symlink() or not os.access(self.requests, os.W_OK | os.X_OK)):
            raise Rejected('MODE_MANAGER_UNAVAILABLE')
        return status

    def start_save_available(self):
        try:
            status = self.manager_status()
        except Rejected:
            return False
        return status['mode'] == 'NAVIGATION' and status['state'] != 'SWITCHING'

    # ----- requests -----
    def enqueue(self, operation, params, request_id):
        value = dict(schema_version=1, request_id=request_id, operation=operation, params=params,
                     created_at=round(self.clock(), 3))
        raw = json.dumps(value, separators=(',', ':'), allow_nan=False).encode()
        try:
            _atomic(self.requests / (request_id + '.json'), raw)
        except OSError:
            raise Rejected('MODE_MANAGER_UNAVAILABLE') from None

    def _root(self):
        if self.map_root is None:
            from robot_agent.start_pose import workspace_map_root
            self.map_root = workspace_map_root()
        return Path(self.map_root)

    def _in_catalog(self, name):
        try:
            root = self._root()
            return any((root / (name + suffix)).exists() or (root / (name + suffix)).is_symlink()
                       for suffix in ('.yaml', '.pgm'))
        except Exception:
            return False

    def _verify_catalog_map(self, name, image_sha256):
        """APPLY_MAP only names a catalog map whose PGM is byte-identical to the Backend's registered one."""
        try:
            root = self._root()
        except Exception:
            raise Rejected('MODE_MANAGER_UNAVAILABLE') from None
        if catalog_image_sha256(root, name) != image_sha256:
            raise Rejected('MAP_HASH_MISMATCH')

    def write_pending(self, name, grid, pgm):
        try:
            if not self.pending.is_dir() or self.pending.is_symlink():
                raise OSError('pending-maps missing')
            # The PGM first: the YAML names a complete image when the Mode Manager reads it.
            _atomic(self.pending / (name + '.pgm'), pgm)
            _atomic(self.pending / (name + '.yaml'), map_yaml(name, grid))
        except OSError:
            raise Rejected('MODE_MANAGER_UNAVAILABLE') from None

    def request(self, operation, params, request_id):
        """Preconditions, then one host request; the outcome arrives later in telemetry `mode`."""
        status = self.manager_status()
        if status['state'] == 'SWITCHING':
            raise Rejected('MODE_SWITCH_IN_PROGRESS')
        mode = status['mode']
        grid = pgm = None
        if operation == 'START_MAPPING':
            if mode != 'NAVIGATION':
                raise Rejected('MODE_MISMATCH')
            code = 'MODE_CHANGE_REQUESTED'
        elif operation == 'STOP_MAPPING':
            if mode != 'MAPPING':
                raise Rejected('MODE_MISMATCH')
            code = 'MODE_CHANGE_REQUESTED'
        elif operation == 'SAVE_MAP':
            if mode != 'MAPPING':
                raise Rejected('MODE_MISMATCH')
            if params['name'] in status['maps'] or self._in_catalog(params['name']):
                raise Rejected('MAP_EXISTS')
            grid = self.grid
            if grid is None:
                raise Rejected('MAP_NOT_READY')
            pgm = to_pgm(grid)
            self.write_pending(params['name'], grid, pgm)
            code = 'MAP_SAVE_REQUESTED'
        elif operation == 'APPLY_MAP':
            # The catalog directory, not the (<= 32 name) status list, decides; the Mode Manager re-verifies.
            self._verify_catalog_map(params['name'], params['imageSha256'])
            code = 'MAP_APPLY_REQUESTED'
        elif operation == 'ROLLBACK_MAP':
            if status['previousMap'] is None:
                raise Rejected('NO_PREVIOUS_MAP')
            code = 'MAP_ROLLBACK_REQUESTED'
        elif operation == 'RESTART_GATEWAY':
            # Idle check is the caller's. The host restarts only the gateway container.
            code = 'GATEWAY_RESTART_REQUESTED'
        else:
            raise Rejected('INVALID_OPERATION')
        self.enqueue(operation, dict(params), request_id)
        if grid is not None and self.uploader is not None:
            self.uploader.submit_saved(params['name'], grid, pgm)  # best effort, never awaited
        return code

    # ----- live map -----
    def on_map(self, msg):
        grid = grid_from_message(msg)
        self.grid = grid
        if grid is not None:
            self.grid_version += 1

    def _subscribe(self, node):
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = node.create_subscription(OccupancyGrid, '/map', self.on_map, qos)

    def tick(self, node):
        """Called from the Gateway tick: cheap bookkeeping only, never HTTP or disk writes."""
        try:
            now = self.monotonic()
            mapping = self.mode() == 'MAPPING'
            if mapping and self.subscription is None and node is not None and now >= self.retry_at:
                self.retry_at = now + SUBSCRIBE_RETRY_SECONDS
                self._subscribe(node)
            elif not mapping and self.subscription is not None:
                subscription, self.subscription, self.grid = self.subscription, None, None
                node.destroy_subscription(subscription)
            if (mapping and self.uploader is not None and self.grid is not None and
                    self.grid_version != self.sent_version and now >= self.next_preview):
                self.sent_version, self.next_preview = self.grid_version, now + PREVIEW_PERIOD_SECONDS
                self.uploader.submit_preview(self.grid)
        except Exception:
            pass  # mapping preview problems never disturb leases or Teleop handling

    def close(self):
        if self.uploader is not None:
            self.uploader.close()
