"""Robot Mode Manager (Mapping Studio T06, docs/contracts/mapping-studio-v1.md section 1).

Host service `hsmibot-mode-manager.service`, running as the same unprivileged user as
`hsmibot-robot.service` (no sudo). It switches NAVIGATION <-> MAPPING, installs saved maps,
applies/rolls back the registered map and saves START, only from allowlisted request files the
Gateway writes into $HSMIBOT_MODE_DIR/requests/ (one at a time, at most 60 s old). It never executes
request-supplied commands or paths: restarts use only the existing bringup scripts
(hsmibot-stop-launch.sh, after which systemd Restart=always relaunches in the new mode;
hsmibot-containers.sh restart-gateway; the read-only hsmibot-launch-probe.sh).
Nothing here arms motion or grants localization: Apply Map moves START aside and every restart
drops the Gateway's in-memory localization confirmation. Multi-Map (docs/contracts/multi-map-v1.md
section 4): APPLY_MAP carries the expected PGM SHA-256, restarts stay inside the systemd start limit
($HSMIBOT_MODE_DIR/restarts.json), a failed apply restores the previous registry/START, and a request ID
is executed at most once ($HSMIBOT_MODE_DIR/processed.json).
"""

import argparse
from collections import OrderedDict
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time

from robot_ops import active_map

DEFAULT_MODE_DIR = '/var/lib/hsmibot-mode'
MODES = ('NAVIGATION', 'MAPPING')
OPERATIONS = ('START_MAPPING', 'STOP_MAPPING', 'SAVE_MAP', 'APPLY_MAP', 'ROLLBACK_MAP', 'SAVE_START',
              'RESTART_GATEWAY')
NAME = re.compile(r'[a-z][a-z0-9_]{2,47}\Z')
STEM = re.compile(r'[A-Za-z][A-Za-z0-9_-]{0,63}\Z')
UUID = re.compile(r'[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}\Z')
SHA256 = re.compile(r'[0-9a-f]{64}\Z')
RESULT = re.compile(r'[A-Z0-9_]{1,80}\Z')
# hsmibot-robot.service: StartLimitIntervalSec=600, StartLimitBurst=5. One start stays reserved for the
# service's own start (boot / robot-up), so at most 4 manager-caused restarts fit in any 600 s window.
START_LIMIT_INTERVAL_SECONDS = 600.0
START_LIMIT_BURST = 5
RESTART_BUDGET = START_LIMIT_BURST - 1
# Executed request IDs (and their final result) survive a Mode Manager restart.
PROCESSED_MAX = 256
REQUEST_KEYS = {'schema_version', 'request_id', 'operation', 'params', 'created_at'}
MAX_REQUEST_AGE_SECONDS = 60.0
FUTURE_TOLERANCE_SECONDS = 5.0
MAX_REQUEST_BYTES = 4096
MAX_REQUESTS_PER_TICK = 16
POLL_SECONDS = 1.0
HEARTBEAT_SECONDS = 3.0
FAILED_PROBE_SECONDS = 10.0
# Stop (INT/TERM/KILL, up to ~95 s) + systemd RestartSec=10 + device wait/container start + probe.
SWITCH_TIMEOUT_SECONDS = 240.0
MAX_MAPS = 32
MAX_SIDE = 2048
MAX_PENDING_YAML_BYTES = 64 * 1024
MAX_PENDING_PGM_BYTES = MAX_SIDE * MAX_SIDE + 64
SAVED_YAML_KEYS = {'image', 'mode', 'resolution', 'origin', 'negate', 'occupied_thresh', 'free_thresh'}
TRINARY = b'\x00\xcd\xfe'  # 0 occupied, 205 unknown, 254 free (map_saver)
SAVED_START_KEY = 'FE_INITIAL_POSE'  # same key as the Gateway's own START save
LAUNCH_FILES = {'NAVIGATION': 'hsmibot_full.launch.py', 'MAPPING': 'hsmibot_mapping.launch.py'}


class Refused(Exception):
    """A final result code for the request; never a filesystem path."""


def _unique(pairs):
    value = {}
    for key, item in pairs:
        if key in value:
            raise ValueError('duplicate key')
        value[key] = item
    return value


def _strict_json(raw):
    return json.loads(raw, object_pairs_hook=_unique,
                      parse_constant=lambda _: (_ for _ in ()).throw(ValueError('constant')))


def _number(value, bound):
    return type(value) in (int, float) and math.isfinite(value) and abs(value) <= bound


def _fsync_dir(directory):
    fd = os.open(str(directory), os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _temp(directory, name, raw, mode):
    fd, temp = tempfile.mkstemp(prefix='.' + name + '.', suffix='.tmp', dir=str(directory))
    try:
        with os.fdopen(fd, 'wb') as out:
            os.fchmod(out.fileno(), mode)
            out.write(raw)
            out.flush()
            os.fsync(out.fileno())
    except BaseException:
        _unlink(temp)
        raise
    return temp


def _unlink(path):
    try:
        os.unlink(path)
    except OSError:
        pass


def atomic_write(path, raw, mode=0o644, check=None):
    """Replace path atomically; check(temp) runs before the replace and may raise."""
    path = Path(path)
    temp = _temp(path.parent, path.name, raw, mode)
    try:
        if check is not None:
            check(temp)
        os.replace(temp, path)
    except BaseException:
        _unlink(temp)
        raise
    _fsync_dir(path.parent)


def create_new(path, raw, mode=0o444, check=None):
    """Create path atomically and never overwrite: a hard link fails when the name already exists."""
    path = Path(path)
    temp = _temp(path.parent, path.name, raw, mode)
    try:
        if check is not None:
            check(temp)
        os.link(temp, path)
    finally:
        _unlink(temp)
    _fsync_dir(path.parent)


def read_regular(path, limit):
    """Bytes of a regular, non-symlink file no larger than limit."""
    fd = os.open(str(path), os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        info = os.fstat(fd)
        if not (info.st_mode & 0o170000 == 0o100000) or info.st_size > limit:
            raise ValueError('not a bounded regular file')
        with os.fdopen(fd, 'rb', closefd=False) as source:
            raw = source.read(limit + 1)
        if len(raw) > limit:
            raise ValueError('file too large')
        return raw
    finally:
        os.close(fd)


def read_mode(path):
    """Exactly MAPPING selects mapping; anything else (missing, invalid, symlink) is NAVIGATION, like common.sh."""
    try:
        return 'MAPPING' if read_regular(path, 16).rstrip(b'\n') == b'MAPPING' else 'NAVIGATION'
    except (OSError, ValueError):
        return 'NAVIGATION'


def load_start_pose(repo):
    """The robot_agent START/PGM validator (stdlib only), loaded without importing ROS or the package."""
    source = Path(repo) / 'ros2_ws/src/robot_agent/robot_agent/start_pose.py'
    spec = importlib.util.spec_from_file_location('_hsmibot_mode_manager_start_pose', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def validate_request(raw, filename, now):
    """(request, None) or (request_id_or_None, code) for a rejected request file."""
    request_id = filename[:-5] if filename.endswith('.json') and UUID.fullmatch(filename[:-5]) else None
    try:
        value = _strict_json(raw)
    except (ValueError, UnicodeError, RecursionError):
        return request_id, 'REQUEST_INVALID'
    if (not isinstance(value, dict) or set(value) != REQUEST_KEYS or type(value['schema_version']) is not int or
            value['schema_version'] != 1 or not isinstance(value['request_id'], str) or
            value['request_id'] != request_id or value['operation'] not in OPERATIONS or
            not isinstance(value['params'], dict) or not _number(value['created_at'], 1e11)):
        return request_id, 'REQUEST_INVALID'
    params, operation = value['params'], value['operation']
    if operation == 'START_MAPPING':
        # {} keeps older Backends valid as MANUAL; optional driveMode is AUTO|MANUAL.
        valid = (not params or (set(params) == {'driveMode'} and params['driveMode'] in ('AUTO', 'MANUAL')))
    elif operation in ('STOP_MAPPING', 'ROLLBACK_MAP', 'RESTART_GATEWAY'):
        valid = not params
    elif operation == 'SAVE_MAP':
        valid = set(params) == {'name'} and isinstance(params['name'], str) and NAME.fullmatch(params['name'])
    elif operation == 'APPLY_MAP':
        # Any catalog stem (saved or imported map), pinned by the PGM hash the Backend registered.
        valid = (set(params) == {'name', 'imageSha256'} and isinstance(params['name'], str) and
                 STEM.fullmatch(params['name']) and isinstance(params['imageSha256'], str) and
                 SHA256.fullmatch(params['imageSha256']))
    else:
        valid = (set(params) == {'x', 'y', 'yaw'} and _number(params['x'], 1000) and _number(params['y'], 1000)
                 and _number(params['yaw'], math.pi))
    if not valid:
        return request_id, 'REQUEST_INVALID'
    age = now - value['created_at']
    if not -FUTURE_TOLERANCE_SECONDS <= age <= MAX_REQUEST_AGE_SECONDS:
        return request_id, 'REQUEST_EXPIRED'
    return value, None


class Job:
    """The restart scripts of one switch, off the polling loop so the heartbeat continues."""

    def __init__(self, runner, commands, start=True):
        self.codes = []
        self.thread = threading.Thread(target=self._run, args=(runner, commands), name='mode-switch', daemon=True)
        if start:
            self.thread.start()

    def _run(self, runner, commands):
        for argv in commands:
            try:
                self.codes.append(runner(argv))
            except Exception:
                self.codes.append(1)

    def alive(self):
        return self.thread.is_alive()

    @property
    def failed(self):
        return any(code != 0 for code in self.codes)


def run_script(argv, timeout=300):
    try:
        return subprocess.run([str(part) for part in argv], stdin=subprocess.DEVNULL, timeout=timeout,
                              check=False).returncode
    except (OSError, subprocess.TimeoutExpired):
        return 1


class ModeManager:
    def __init__(self, mode_dir=None, repo=None, runner=run_script, probe=None, clock=time.time,
                 monotonic=time.monotonic, switch_timeout=SWITCH_TIMEOUT_SECONDS, job=Job, log=None):
        self.mode_dir = Path(mode_dir or os.environ.get('HSMIBOT_MODE_DIR') or DEFAULT_MODE_DIR)
        self.repo = Path(repo) if repo is not None else active_map.repo_root()
        self.requests, self.pending = self.mode_dir / 'requests', self.mode_dir / 'pending-maps'
        self.mode_file, self.status_file = self.mode_dir / 'mode', self.mode_dir / 'status.json'
        self.restarts_file, self.processed_file = self.mode_dir / 'restarts.json', self.mode_dir / 'processed.json'
        self.maps = self.repo / active_map.MAPS_REL
        self.registry = self.repo / active_map.CONFIG_REL
        self.config = self.registry.parent
        self.previous = self.config / 'active-map.previous.json'
        self.start = self.config / 'start-pose.json'
        self.bringup = self.repo / 'ops/bringup'
        self.runner, self.clock, self.monotonic = runner, clock, monotonic
        self.probe = probe or self._probe
        self.switch_timeout, self.job = switch_timeout, job
        self.log = log or (lambda message: print(message, flush=True))
        self.start_pose = load_start_pose(self.repo)
        self.catalog_cache = {}
        self.handled = set()
        self.last_request_id = self.last_result = None
        self.drive_mode = None  # AUTO|MANUAL while MAPPING; null in NAVIGATION
        self._restore_last()
        self.processed = self._load_processed()
        self.mode = read_mode(self.mode_file)
        if self.mode != 'MAPPING':
            self.drive_mode = None
        # At startup the launch for the current mode must be observed before mapping requests are served.
        self.state = 'SWITCHING'
        self.switch = dict(old_pid=None, deadline=self.monotonic() + switch_timeout, result=None, job=None,
                           request_id=None, rollback=None)
        self.next_heartbeat = self.next_failed_probe = 0.0

    # ----- status -----
    def _restore_last(self):
        try:
            value = _strict_json(read_regular(self.status_file, 65536))
            if isinstance(value.get('lastRequestId'), str) and UUID.fullmatch(value['lastRequestId']):
                self.last_request_id = value['lastRequestId']
            if isinstance(value.get('lastResult'), str) and RESULT.fullmatch(value['lastResult']):
                self.last_result = value['lastResult']
        except (OSError, ValueError, AttributeError, UnicodeError):
            pass

    def _registered(self, path):
        """The record of a registry file whose map files still match its hashes, else None."""
        try:
            value = _strict_json(read_regular(path, 65536))
            record = value['active_map']
            if (set(value) != {'schema_version', 'active_map'} or value['schema_version'] != '1.0' or
                    not isinstance(record, dict) or
                    set(record) != {'map_name', 'image_name', 'yaml_sha256', 'image_sha256'}):
                return None
            if active_map.fingerprint(self.repo, record['map_name']) != record:
                return None
            return record if STEM.fullmatch(Path(record['map_name']).stem) else None
        except (OSError, ValueError, KeyError, TypeError, UnicodeError, active_map.MapPolicyError):
            return None

    def _registered_stem(self, path):
        record = self._registered(path)
        return None if record is None else Path(record['map_name']).stem

    def active_stem(self):
        return self._registered_stem(self.registry)

    def previous_stem(self):
        return self._registered_stem(self.previous)

    # ----- executed-request record and systemd start budget (both persisted in the mode directory) -----
    def _load_processed(self):
        processed = OrderedDict()
        try:
            value = _strict_json(read_regular(self.processed_file, 65536))
            if value.get('schema_version') == 1 and isinstance(value.get('requests'), list):
                for entry in value['requests'][-PROCESSED_MAX:]:
                    if (isinstance(entry, list) and len(entry) == 2 and isinstance(entry[0], str) and
                            UUID.fullmatch(entry[0]) and
                            (entry[1] is None or isinstance(entry[1], str) and RESULT.fullmatch(entry[1]))):
                        processed[entry[0]] = entry[1]
        except (OSError, ValueError, AttributeError, UnicodeError):
            pass
        return processed

    def _remember(self, request_id, result):
        if request_id is None:
            return
        self.processed[request_id] = result
        self.processed.move_to_end(request_id)
        while len(self.processed) > PROCESSED_MAX:
            self.processed.popitem(last=False)
        raw = json.dumps(dict(schema_version=1, requests=[list(item) for item in self.processed.items()]),
                         separators=(',', ':')).encode() + b'\n'
        try:
            atomic_write(self.processed_file, raw, 0o644)
        except OSError as exc:
            self.log('MODE_PROCESSED_WRITE_FAILED %s' % type(exc).__name__)

    def recent_restarts(self):
        """Wall-clock times of manager-caused launch restarts inside the systemd start-limit window.

        A clock that jumped backwards keeps its entries counted (conservative); a missing or unreadable
        file counts as none (a start-limit hit is then still reported by the relaunch probe)."""
        now = self.clock()
        try:
            value = _strict_json(read_regular(self.restarts_file, 16384))
            starts = value['starts'] if value.get('schema_version') == 1 else []
        except (OSError, ValueError, AttributeError, KeyError, UnicodeError):
            return []
        return [t for t in starts if _number(t, 1e11) and abs(now - t) < START_LIMIT_INTERVAL_SECONDS]

    def _require_restarts(self, count):
        """Refuse before anything is stopped when `count` more restarts would exceed the start limit."""
        if len(self.recent_restarts()) + count > RESTART_BUDGET:
            raise Refused('MODE_SWITCH_RATE_LIMITED')

    def _record_restart(self):
        starts = self.recent_restarts() + [round(self.clock(), 3)]
        raw = json.dumps(dict(schema_version=1, starts=starts), separators=(',', ':')).encode() + b'\n'
        atomic_write(self.restarts_file, raw, 0o644)

    def _light_check(self, path):
        try:
            import yaml
            params = yaml.safe_load(read_regular(path, 1024 * 1024))
            image = params['image']
            if (not isinstance(params, dict) or not active_map.MAP_FIELDS <= set(params) or
                    not isinstance(image, str) or image != Path(image).name or not image.endswith('.pgm') or
                    params.get('mode', 'trinary') != 'trinary' or params.get('negate', 0) not in (0, 1)):
                return False
            image = self.maps / image
            return image.is_file() and not image.is_symlink() and image.stat().st_size > 0
        except Exception:
            return False

    def catalog(self, active=None, previous=None):
        """Valid map stems in the maps directory (<= 32; the active and previous maps always listed)."""
        stems = []
        try:
            paths = sorted(self.maps.glob('*.yaml'))
        except OSError:
            paths = []
        for path in paths:
            try:
                if not STEM.fullmatch(path.stem) or path.is_symlink() or not path.is_file():
                    continue
                info = path.stat()
            except OSError:
                continue
            key = (path.name, info.st_mtime_ns, info.st_size)
            if key not in self.catalog_cache:
                self.catalog_cache[key] = self._light_check(path)
            if self.catalog_cache[key]:
                stems.append(path.stem)
        first = [stem for stem in (active, previous) if stem in stems]
        chosen = list(dict.fromkeys(first + stems))[:MAX_MAPS]
        return sorted(chosen)

    def status(self):
        record, previous = self._registered(self.registry), self.previous_stem()
        active = None if record is None else Path(record['map_name']).stem
        drive = self.drive_mode if self.mode == 'MAPPING' else None
        return dict(mode=self.mode, state=self.state, activeMap=active,
                    activeMapSha256=None if record is None else record['image_sha256'], previousMap=previous,
                    maps=self.catalog(active, previous), lastRequestId=self.last_request_id,
                    lastResult=self.last_result, driveMode=drive, updatedAt=round(self.clock(), 3))

    def write_status(self):
        raw = (json.dumps(self.status(), sort_keys=True, separators=(',', ':'), allow_nan=False) + '\n').encode()
        atomic_write(self.status_file, raw, 0o644)

    # ----- launch observation -----
    def _probe(self):
        try:
            result = subprocess.run([str(self.bringup / 'hsmibot-launch-probe.sh')], stdin=subprocess.DEVNULL,
                                    capture_output=True, text=True, timeout=20, check=False)
        except (OSError, subprocess.TimeoutExpired):
            return None
        lines = result.stdout.strip().splitlines()
        if result.returncode != 0 or not lines:
            return None
        pid, _, command = lines[0].partition(' ')
        try:
            return int(pid), command
        except ValueError:
            return None

    def _running_expected(self, found, old_pid):
        if found is None or found[0] == old_pid:
            return False
        name = LAUNCH_FILES[self.mode]
        return any(token == name or token.endswith('/' + name) for token in found[1].split())

    def _observe(self):
        switch = self.switch
        job = switch['job']
        now = self.monotonic()
        if job is not None and job.alive():
            if now >= switch['deadline']:
                self._failed('restart scripts did not finish in time')
            return
        if job is not None and job.failed:
            self._failed('a restart script failed')
            return
        if self._running_expected(self.probe(), switch['old_pid']):
            self.state = 'ACTIVE'
            self._final(switch['result'])
            self.log('MODE_ACTIVE mode=%s result=%s' % (self.mode, switch['result']))
        elif now >= switch['deadline']:
            self._failed('the %s launch was not observed running' % self.mode)

    def _final(self, result):
        """The outcome of the pending switch, paired with the request that caused it."""
        if result is None:
            return
        self.last_result = result
        self._remember(self.switch.get('request_id'), result)

    def _failed(self, reason):
        if self.switch.get('rollback') is not None:
            self._roll_back_apply(reason)
            return
        self.state = 'FAILED'
        self.log('MODE_SWITCH_FAILED mode=%s: %s' % (self.mode, reason))
        # A failed rollback relaunch keeps its result: the registry/START were restored, the launch is not up.
        self._final(None if self.switch['result'] is None else
                    self.switch['result'] if self.switch['result'] == 'MAP_APPLY_FAILED_ROLLED_BACK' else
                    'SWITCH_FAILED')

    def _switch(self, target, result, restart_gateway, request_id=None, rollback=None):
        found = self.probe()
        # Counted before anything stops, so a crash right after the stop still counts against the limit.
        self._record_restart()
        atomic_write(self.mode_file, (target + '\n').encode(), 0o644)
        self.mode, self.state = target, 'SWITCHING'
        commands = [[self.bringup / 'hsmibot-stop-launch.sh']]
        if restart_gateway:
            commands.append([self.bringup / 'hsmibot-containers.sh', 'restart-gateway'])
        self.switch = dict(old_pid=None if found is None else found[0],
                           deadline=self.monotonic() + self.switch_timeout, result=result,
                           job=None, request_id=request_id, rollback=rollback)
        self.switch['job'] = self.job(self.runner, commands)
        return None  # the final result arrives with ACTIVE / FAILED

    def _roll_back_apply(self, reason):
        """APPLY_MAP relaunch failed: restore the previous registry and START, then relaunch that map."""
        request_id, backup = self.switch.get('request_id'), self.switch['rollback']
        self.log('MAP_APPLY_FAILED %s: %s; restoring the previous map' % (Path(backup['name']).stem, reason))
        self.catalog_cache.clear()
        if not self._restore(backup):
            self.state = 'FAILED'
            self.switch['rollback'] = None
            self._final('SWITCH_FAILED')  # the previous files could not all be restored: nothing is claimed
            return
        try:
            # The slot was reserved when the apply was admitted (two restarts per APPLY_MAP).
            self._switch('NAVIGATION', 'MAP_APPLY_FAILED_ROLLED_BACK', True, request_id)
        except OSError as exc:
            self.log('MAP_ROLLBACK_RELAUNCH_FAILED %s' % type(exc).__name__)
            self.state = 'FAILED'
            self.switch['rollback'] = None
            self._final('MAP_APPLY_FAILED_ROLLED_BACK')

    # ----- operations -----
    def _move_start_aside(self, stem):
        """The backup path START was moved to, or None when there was no START."""
        if self.start.exists() or self.start.is_symlink():
            backup = self.config / ('start-pose.json.%s.bak' % (stem or 'unregistered'))
            os.replace(self.start, backup)
            return backup
        return None

    def _read_optional(self, path):
        return read_regular(path, 65536) if path.is_file() and not path.is_symlink() else None

    def _restore(self, backup):
        """Put back the registry, the rollback registry and START exactly as before an apply; True when complete."""
        complete = True
        for path, raw in ((self.registry, backup['registry']), (self.previous, backup['previous'])):
            try:
                if raw is None:
                    _unlink(path)
                else:
                    atomic_write(path, raw)
            except OSError:
                complete = False
        moved = backup.get('start')
        if moved is not None:
            try:
                if self.start.exists() or self.start.is_symlink():
                    raise OSError('a START appeared during the apply')
                os.replace(moved, self.start)
            except OSError:
                complete = False
        self.catalog_cache.clear()
        try:
            return complete and self._read_optional(self.registry) == backup['registry']
        except (OSError, ValueError):
            return False

    def _check_pending(self, name):
        try:
            yaml_raw = read_regular(self.pending / (name + '.yaml'), MAX_PENDING_YAML_BYTES)
            pgm_raw = read_regular(self.pending / (name + '.pgm'), MAX_PENDING_PGM_BYTES)
            import yaml
            params = yaml.safe_load(yaml_raw)
        except Exception:  # missing, oversized, symlinked or unparsable pending files
            raise Refused('MAP_INVALID') from None
        origin = params.get('origin') if isinstance(params, dict) else None
        if (not isinstance(params, dict) or set(params) != SAVED_YAML_KEYS or params['image'] != name + '.pgm' or
                params['mode'] != 'trinary' or type(params['negate']) is not int or params['negate'] != 0 or
                not _number(params['resolution'], 1) or params['resolution'] <= 0 or
                not isinstance(origin, list) or len(origin) != 3 or
                not all(_number(v, 10000) for v in origin) or abs(origin[2]) > math.pi or
                not _number(params['free_thresh'], 1) or not _number(params['occupied_thresh'], 1) or
                not 0 <= params['free_thresh'] < params['occupied_thresh'] <= 1 or not pgm_raw.startswith(b'P5')):
            raise Refused('MAP_INVALID')
        return yaml_raw, pgm_raw

    def _check_pgm(self, temp):
        try:
            width, height, maximum, pixels = self.start_pose.pgm(temp)
        except (OSError, ValueError):
            raise Refused('MAP_INVALID') from None
        if (maximum != 255 or not 1 <= width <= MAX_SIDE or not 1 <= height <= MAX_SIDE or
                bytes(pixels).translate(None, TRINARY)):
            raise Refused('MAP_INVALID')

    def save_map(self, name):
        try:
            yaml_raw, pgm_raw = self._check_pending(name)
            yaml_path, pgm_path = self.maps / (name + '.yaml'), self.maps / (name + '.pgm')
            if any(p.exists() or p.is_symlink() for p in (yaml_path, pgm_path)):
                raise Refused('MAP_EXISTS')
            try:
                create_new(pgm_path, pgm_raw, 0o444, self._check_pgm)
            except FileExistsError:
                raise Refused('MAP_EXISTS') from None
            try:
                create_new(yaml_path, yaml_raw, 0o444)
            except BaseException:
                _unlink(pgm_path)  # created above by this request; never a pre-existing file
                raise
            self.catalog_cache.clear()
            return 'MAP_SAVED'
        except FileExistsError:
            raise Refused('MAP_EXISTS') from None
        finally:
            for suffix in ('.yaml', '.pgm'):
                _unlink(self.pending / (name + suffix))

    def _check_catalog_map(self, name):
        path = self.maps / (name + '.yaml')
        if not path.is_file() or path.is_symlink():
            raise Refused('MAP_NOT_FOUND')
        try:
            record = active_map.fingerprint(self.repo, path.name)  # YAML fields, image file, hashes
            if not self._light_check(path):
                raise ValueError('not a trinary PGM map')
            self.start_pose.pgm(self.maps / record['image_name'])
        except Exception:
            raise Refused('MAP_INVALID') from None
        return record

    def _registry_raw(self, record):
        return (json.dumps({'schema_version': '1.0', 'active_map': record}, indent=2, sort_keys=True) + '\n').encode()

    def apply_map(self, name, image_sha256, request_id=None):
        record = self._check_catalog_map(name)
        if record['image_sha256'] != image_sha256:
            raise Refused('MAP_HASH_MISMATCH')  # a different bundle under the same name is never applied
        current = self.active_stem()
        if current == name:
            if self.mode == 'NAVIGATION' and self.state == 'ACTIVE':
                return 'MAP_APPLIED'  # already the verified active map with this hash: no restart, START kept
            self._require_restarts(1)
            return self._switch('NAVIGATION', 'MAP_APPLIED', True, request_id)
        # One restart for the new map and one reserved for relaunching the previous map if it fails.
        self._require_restarts(2)
        backup = dict(name=record['map_name'], registry=self._read_optional(self.registry),
                      previous=self._read_optional(self.previous), start=None)
        try:
            if backup['registry'] is not None:
                atomic_write(self.previous, backup['registry'])
            # Localization can only become READY again after a new START for the new map and a confirmation.
            backup['start'] = self._move_start_aside(current)
            atomic_write(self.registry, self._registry_raw(record))
            self.catalog_cache.clear()
            installed = self._registered(self.registry)
            if installed is None or installed != record:
                raise ValueError('the registry does not verify after the write')
        except (OSError, ValueError) as exc:
            # Nothing was stopped yet: restore the files and keep running the previous map.
            self.log('MAP_APPLY_FAILED %s: %s' % (name, type(exc).__name__))
            return 'MAP_APPLY_FAILED_ROLLED_BACK' if self._restore(backup) else 'STORAGE_ERROR'
        try:
            return self._switch('NAVIGATION', 'MAP_APPLIED', True, request_id, rollback=backup)
        except OSError:  # the restart counter or the mode file could not be written: nothing stopped yet
            return 'MAP_APPLY_FAILED_ROLLED_BACK' if self._restore(backup) else 'STORAGE_ERROR'

    def rollback_map(self, request_id=None):
        previous = self.previous_stem()
        if previous is None:
            return 'NO_PREVIOUS_MAP'
        self._require_restarts(1)
        previous_raw = read_regular(self.previous, 65536)
        current_raw = read_regular(self.registry, 65536) if self.registry.is_file() else None
        self._move_start_aside(self.active_stem())
        atomic_write(self.registry, previous_raw)
        if current_raw is not None:
            atomic_write(self.previous, current_raw)
        else:
            _unlink(self.previous)
        backup = self.config / ('start-pose.json.%s.bak' % previous)
        if backup.is_file() and not backup.is_symlink():
            os.replace(backup, self.start)
        return self._switch('NAVIGATION', 'MAP_ROLLED_BACK', True, request_id)

    def save_start(self, params):
        if self.mode != 'NAVIGATION':
            return 'MODE_MISMATCH'
        try:
            value = _strict_json(read_regular(self.registry, 65536))['active_map']
            if self.active_stem() is None or self.start.is_symlink() or (
                    self.start.exists() and not self.start.is_file()):
                raise ValueError('no valid registered map or START is not a regular file')
            import yaml
            map_path = self.maps / value['map_name']
            map_params = yaml.safe_load(read_regular(map_path, 1024 * 1024))
            record = dict(schema_version='1.0', map_name=value['map_name'], endpoint_key=SAVED_START_KEY,
                          x=float(params['x']), y=float(params['y']), yaw=float(params['yaw']))
            raw = (json.dumps(record, indent=2, allow_nan=False) + '\n').encode()

            def check(temp):
                # The same START rules as the launch and LocalizationGuard (registered map, FREE cell).
                self.start_pose.start_pose(temp, map_path, map_params)
            probe = _temp(self.config, 'start-pose-check', raw, 0o600)
            try:
                check(probe)
            finally:
                _unlink(probe)
        except Exception:
            return 'START_INVALID'
        if self.start.exists():
            atomic_write(self.start.with_name(self.start.name + '.previous'), read_regular(self.start, 65536))
        atomic_write(self.start, raw, 0o644, check)
        return 'START_SAVED'

    def execute(self, request):
        operation, params, request_id = request['operation'], request['params'], request['request_id']
        if operation in ('START_MAPPING', 'STOP_MAPPING'):
            source, target = ('NAVIGATION', 'MAPPING') if operation == 'START_MAPPING' else ('MAPPING', 'NAVIGATION')
            if self.mode != source:
                return 'MODE_MISMATCH'
            self._require_restarts(1)
            if operation == 'START_MAPPING':
                self.drive_mode = params.get('driveMode') or 'MANUAL'
            else:
                self.drive_mode = None
            return self._switch(target, 'MODE_ACTIVE', False, request_id)
        if operation == 'SAVE_MAP':
            return self.save_map(params['name'])
        if operation == 'APPLY_MAP':
            return self.apply_map(params['name'], params['imageSha256'], request_id)
        if operation == 'ROLLBACK_MAP':
            return self.rollback_map(request_id)
        if operation == 'RESTART_GATEWAY':
            return self.restart_gateway(request_id)
        return self.save_start(params)

    def restart_gateway(self, request_id):
        """Restart only the gateway container. The navigation launch stays up."""
        if self.state == 'SWITCHING':
            raise Refused('MODE_SWITCH_IN_PROGRESS')
        self._require_restarts(1)
        self._record_restart()
        self.job(self.runner, [[self.bringup / 'hsmibot-containers.sh', 'restart-gateway']])
        return 'GATEWAY_RESTART_REQUESTED'

    def _requests(self):
        try:
            names = sorted(entry.name for entry in os.scandir(self.requests)
                           if not entry.name.startswith('.') and entry.name.endswith('.json'))
        except OSError:
            return []
        found = []
        for name in names[:MAX_REQUESTS_PER_TICK]:
            path = self.requests / name
            if name in self.handled and name[:-5] not in self.processed:
                _unlink(path)  # deletion failed earlier; never processed twice (recorded IDs report again)
                continue
            try:
                raw = read_regular(path, MAX_REQUEST_BYTES)
            except (OSError, ValueError):
                raw = b''
            found.append((name, path, raw))
        return found

    def _finish(self, name, path, request_id, result):
        self.handled.add(name)
        if len(self.handled) > 1024:
            self.handled.clear()
        _unlink(path)
        # None while a switch is pending: never pair this request with an older result.
        self.last_request_id, self.last_result = request_id, result
        self.log('MODE_REQUEST %s result=%s' % (request_id, result or 'PENDING_' + self.state))

    def process_requests(self):
        valid, rejected = [], False
        now = self.clock()
        for name, path, raw in self._requests():
            request_id = name[:-5] if UUID.fullmatch(name[:-5]) else None
            if request_id in self.processed:
                # Executed once already (possibly before a restart): report that outcome, never run it again.
                # A switch interrupted by a Mode Manager restart has no known outcome.
                self._finish(name, path, request_id, self.processed[request_id] or 'REQUEST_DUPLICATE')
                rejected = True
                continue
            request, code = validate_request(raw, name, now)
            if code is not None:
                self._finish(name, path, request, code)
                rejected = True
            else:
                valid.append((request['created_at'], name, path, request))
        if not valid:
            return rejected
        _created, name, path, request = min(valid)
        try:
            result = self.execute(request)
        except Refused as exc:
            result = exc.args[0]
        except Exception as exc:
            self.log('MODE_REQUEST_ERROR %s: %s' % (request['operation'], type(exc).__name__))
            result = 'STORAGE_ERROR'
        self._remember(request['request_id'], result)
        self._finish(name, path, request['request_id'], result)
        return True

    def tick(self):
        now = self.monotonic()
        changed = False
        if self.state == 'SWITCHING':
            before = self.state
            self._observe()
            changed = self.state != before
        elif self.state == 'FAILED' and now >= self.next_failed_probe:
            # A launch for the declared mode that comes up later (e.g. after robot-up) is reported again.
            self.next_failed_probe = now + FAILED_PROBE_SECONDS
            if self._running_expected(self.probe(), None):
                self.state, changed = 'ACTIVE', True
        if self.state != 'SWITCHING':
            changed = self.process_requests() or changed
        if changed or now >= self.next_heartbeat:
            self.next_heartbeat = now + HEARTBEAT_SECONDS
            try:
                self.write_status()
            except OSError as exc:
                self.log('MODE_STATUS_WRITE_FAILED %s' % type(exc).__name__)

    def run(self, sleep=time.sleep):
        while True:
            self.tick()
            sleep(POLL_SECONDS)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Mapping Studio Robot Mode Manager (host, unprivileged).')
    parser.add_argument('--mode-dir', default=None, help='default $HSMIBOT_MODE_DIR or ' + DEFAULT_MODE_DIR)
    parser.add_argument('--repo', default=None, help='robot checkout (default: this checkout)')
    parser.add_argument('action', choices=('run', 'status'))
    args = parser.parse_args(argv)
    manager = ModeManager(args.mode_dir, args.repo)
    if args.action == 'status':
        print(json.dumps(manager.status(), sort_keys=True))
        return 0

    def terminate(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    try:
        manager.run()
    except KeyboardInterrupt:
        return 0
    return 0


if __name__ == '__main__':
    sys.exit(main())
