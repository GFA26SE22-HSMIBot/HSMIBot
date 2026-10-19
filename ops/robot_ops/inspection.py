"""Bounded passive observations using stdlib and two fixed Docker queries.

No ROS, hardware libraries, environment inspection, network health probes or
runtime database readers are imported. Values returned by external commands are
untrusted: only explicitly selected fields can enter the report.
"""

import errno
import json
import math
import os
from pathlib import Path
import re
import selectors
import stat
import subprocess
import time
from dataclasses import dataclass
from datetime import datetime, timezone

from robot_ops import SCHEMA_VERSION

CONTAINER = 'gfa26se22-hsmibot-ros'
INSPECT_FORMAT = ('{"id":{{json .Id}},"name":{{json .Name}},'
                  '"status":{{json .State.Status}},"running":{{json .State.Running}}}')
DOCKER_BASE = ('docker', '--host', 'unix:///var/run/docker.sock')
INSPECT_COMMAND = DOCKER_BASE + ('inspect', '--format', INSPECT_FORMAT, CONTAINER)
# Moby requires the PID title to filter host ps output by container membership.
TOP_COMMAND = DOCKER_BASE + ('top', CONTAINER, '-eo', 'pid,comm')
ALLOWED_COMMANDS = frozenset((INSPECT_COMMAND, TOP_COMMAND))
MAX_OUTPUT = 65536
MAX_PROCESSES = 128
MAX_INSPECTION_SECONDS = 8.0
COMMAND_TIMEOUT = 3.0
MAX_OBSERVATION_AGE = 30.0
SAFETY_DISABLED = frozenset(('navigation', 'motor_control', 'legacy_bringup',
                             'automatic_startup'))
CAPABILITIES = ('container', 'gateway_defaults', 'agent', 'gateway', 'camera',
                'vision', 'motion', 'environment', 'audio', 'data_freshness',
                'agent_readiness', 'backend_readiness', 'navigation',
                'motor_control', 'legacy_bringup', 'automatic_startup')
FLAGS = ('upload_enabled', 'realtime_enabled', 'commands_enabled',
         'map_telemetry_enabled', 'catalog_sync_enabled')
# Closed schema for the shipped flat Gateway mapping; no runtime imports.
# New fields/syntax need explicit review rather than permissive interpretation.
GATEWAY_TEXT_KEYS = frozenset(('robot_id producer_media_root media_root state_dir '
    'upload_url token_file ca_file realtime_url realtime_token_file realtime_ca_file '
    'map_id map_frame map_base_frame map_topic map_path_topic map_catalog_file').split())
GATEWAY_INTEGER_KEYS = frozenset(('max_file_bytes max_event_bytes max_jobs max_state_bytes '
    'min_free_bytes max_attempts realtime_max_message_bytes realtime_max_records '
    'realtime_max_state_bytes realtime_work_queue realtime_heartbeat_misses '
    'realtime_event_attempts map_max_cells map_max_path_input map_max_path_points '
    'map_trail_points').split())
GATEWAY_NUMBER_KEYS = frozenset(('connect_timeout io_timeout total_timeout backoff_base '
    'backoff_cap poll_seconds realtime_heartbeat_interval realtime_ack_timeout '
    'realtime_connect_timeout realtime_close_timeout realtime_backoff_base '
    'realtime_backoff_cap realtime_stable_seconds realtime_token_poll '
    'realtime_command_ttl realtime_clock_skew realtime_ack_retention '
    'map_trail_seconds map_trail_distance map_pose_interval map_tf_max_age '
    'map_path_max_age map_snapshot_interval map_transport_interval').split())
EXIT_CODES = {'PASS': 0, 'DEGRADED': 1, 'BLOCKED': 2, 'UNVERIFIED': 3,
              'DISABLED': 0}
SOURCES = {
    'agent': ('ros2_ws/src/robot_agent/robot_agent/agent_node.py',
              'ros2_ws/src/robot_agent/package.xml',
              'ros2_ws/src/robot_agent/config/world_model.json'),
    'gateway': ('ros2_ws/src/robot_gateway/robot_gateway/node.py',
                'ros2_ws/src/robot_gateway/package.xml',
                'ros2_ws/src/robot_gateway/requirements-realtime.txt'),
    'camera': ('deptrum_ws/src/deptrum-ros-driver/launch_aurora930/launch/aurora930_launch.py',
               'deptrum_ws/src/deptrum-ros-driver/package.xml'),
    'vision': ('ros2_ws/vision/scripts/vision_worker.py',
               'ros2_ws/vision/scripts/infer_person_server.py'),
    'motion': ('ros2_ws/vision/scripts/motion_worker.py',
               'ros2_ws/vision/scripts/motion_core.py'),
    'environment': ('firmware/arduino_sensor_bridge/arduino_sensor_bridge.ino',
                    'ros2_ws/src/robot_agent/robot_agent/adapters/serial_environment.py'),
    'audio': ('ros2_ws/src/robot_agent/robot_agent/adapters/wonderecho_i2c.py',
              'ros2_ws/src/robot_agent/robot_agent/adapters/espeak_dynamic_tts.py'),
}
DEPENDENCIES = {
    'agent': ['rclpy', 'nav2_msgs', 'action_msgs', 'std_msgs', 'tf2_ros',
              'ament_index_python', 'sensor_msgs', 'cv_bridge', 'OpenCV',
              'PyYAML', 'pyserial; device opens only on sensing'],
    'gateway': ['rclpy', 'std_msgs', 'PyYAML',
                'optional WSS: requirements-realtime.txt exact pins',
                'optional M5: nav_msgs, geometry_msgs, tf2_ros_py'],
    'camera': ['deptrum-ros-driver-aurora930', 'Aurora930 ARM64 vendor SDK',
               'rclcpp', 'sensor_msgs', 'OpenCV', 'approved USB access'],
    'vision': ['ROS Python: rclpy, cv_bridge, OpenCV',
               'separate AI venv: NCNN/model-specific dependencies',
               'optional face/recognition models and private gallery'],
    'motion': ['rclpy', 'sensor_msgs', 'cv_bridge', 'OpenCV', 'NumPy'],
    'environment': ['pyserial', 'approved Arduino firmware', 'exclusive serial ownership'],
    'audio': ['optional smbus2', 'WonderEcho access', 'espeak-ng', 'aplay/ALSA'],
}
DEVICES = {'camera': ('/dev/bus/usb',), 'environment': ('/dev/arduino',),
           'audio': ('/dev/i2c-1', '/dev/snd')}
PROCESS_ROLES = ('agent', 'gateway', 'camera', 'vision', 'motion')


class InspectionError(Exception):
    """A controlled error whose code, never exception text, is reportable."""


@dataclass(frozen=True)
class CommandResult:
    code: str
    output: bytes = b''
    observed_monotonic: float | None = None


def _command_error(stderr):
    lower = stderr.lower()
    if b'no such container' in lower or b'no such object' in lower:
        return 'CONTAINER_NOT_FOUND'
    if b'permission denied' in lower:
        return 'PERMISSION_DENIED'
    if b'cannot connect to the docker daemon' in lower:
        return 'DOCKER_UNAVAILABLE'
    return 'COMMAND_FAILED'


class ReadOnlySystem:
    """Small injectable boundary. Never use its command method for arbitrary argv."""

    def run(self, argv, timeout):
        return self._run_allowed(argv, timeout, ALLOWED_COMMANDS)

    def _run_allowed(self, argv, timeout, allowed):
        # Callers supply a code-defined closed allowlist, never CLI input.
        argv = tuple(argv)
        if argv not in allowed:
            raise InspectionError('FORBIDDEN_COMMAND')
        if not 0 < timeout <= COMMAND_TIMEOUT:
            raise InspectionError('INVALID_TIMEOUT')
        # Ignore inherited Docker contexts, remote hosts, plugin paths and secrets.
        env = {'PATH': '/usr/local/bin:/usr/bin:/bin', 'HOME': '/nonexistent',
               'LANG': 'C', 'LC_ALL': 'C'}
        try:
            child = subprocess.Popen(argv, stdin=subprocess.DEVNULL,
                                     stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                     shell=False, close_fds=True, cwd='/', env=env)
        except FileNotFoundError:
            return CommandResult('DOCKER_MISSING')
        except PermissionError:
            return CommandResult('PERMISSION_DENIED')
        except OSError:
            return CommandResult('COMMAND_UNAVAILABLE')
        out, err = bytearray(), bytearray()
        deadline = time.monotonic() + timeout
        code = 'OK'
        try:
            with selectors.DefaultSelector() as selector:
                for stream, target in ((child.stdout, out), (child.stderr, err)):
                    os.set_blocking(stream.fileno(), False)
                    selector.register(stream, selectors.EVENT_READ, target)
                while selector.get_map():
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        code = 'COMMAND_TIMEOUT'
                        break
                    for key, _ in selector.select(min(remaining, 0.1)):
                        chunk = os.read(key.fileobj.fileno(), 4096)
                        if not chunk:
                            selector.unregister(key.fileobj)
                            continue
                        if len(out) + len(err) + len(chunk) > MAX_OUTPUT:
                            code = 'OUTPUT_LIMIT'
                            break
                        key.data.extend(chunk)
                    if code != 'OK':
                        break
            if code == 'OK':
                try:
                    child.wait(timeout=max(0.001, deadline - time.monotonic()))
                except subprocess.TimeoutExpired:
                    code = 'COMMAND_TIMEOUT'
        except (OSError, ValueError):
            code = 'COMMAND_IO_ERROR'
        finally:
            try:
                try:
                    if child.poll() is None:
                        child.kill()  # Only this owned read-only Docker CLI subprocess.
                except ProcessLookupError:
                    pass  # The owned probe exited between poll and kill.
                except OSError:
                    code = 'COMMAND_CLEANUP_FAILED'
                try:
                    child.wait(timeout=0.25)
                except subprocess.TimeoutExpired:
                    code = 'COMMAND_CLEANUP_TIMEOUT'
                except OSError:
                    code = 'COMMAND_CLEANUP_FAILED'
            finally:
                for stream in (child.stdout, child.stderr):
                    try:
                        stream.close()
                    except OSError:
                        code = 'COMMAND_CLEANUP_FAILED'
        if code == 'OK' and child.returncode != 0:
            code = _command_error(bytes(err))
        return CommandResult(code, bytes(out) if code == 'OK' else b'',
                             time.monotonic())

    def metadata(self, path):
        # stat follows device aliases but never opens the device.
        return os.stat(path)

    def read(self, path, limit):
        # O_PATH does not invoke a device's open callback or activate a FIFO.
        # Never open the original pathname for content, even after a stat check.
        path_flag = getattr(os, 'O_PATH', 0)
        if not path_flag:
            raise InspectionError('SAFE_READ_UNAVAILABLE')
        if type(limit) is not int or limit < 0:
            raise InspectionError('INVALID_READ_LIMIT')
        pin = os.open(path, path_flag | os.O_NOFOLLOW | os.O_CLOEXEC)
        try:
            info = os.fstat(pin)
            if stat.S_ISLNK(info.st_mode):
                raise OSError(errno.ELOOP, 'symlink_not_allowed')
            if not stat.S_ISREG(info.st_mode):
                raise InspectionError('NOT_REGULAR_FILE')
            if info.st_size > limit:
                raise InspectionError('FILE_LIMIT')
            # Linux procfs reopens this pinned inode, not a substituted pathname.
            # No fallback is safe if procfs or the pinned reopen is unavailable.
            fd = os.open(f'/proc/self/fd/{pin}', os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
            try:
                opened = os.fstat(fd)
                if (not stat.S_ISREG(opened.st_mode) or
                        (opened.st_dev, opened.st_ino) != (info.st_dev, info.st_ino)):
                    raise InspectionError('PINNED_FILE_MISMATCH')
                chunks, size = [], 0
                while size <= limit:
                    chunk = os.read(fd, min(4096, limit + 1 - size))
                    if not chunk:
                        return b''.join(chunks)
                    chunks.append(chunk)
                    size += len(chunk)
                raise InspectionError('FILE_LIMIT')
            finally:
                os.close(fd)
        finally:
            os.close(pin)


def load_profiles(system, root):
    try:
        raw = system.read(root / 'ops/config/profiles.json', 32768)
        data = json.loads(raw, object_pairs_hook=_unique_object)
        if (not isinstance(data, dict) or set(data) != {'schema_version', 'default', 'profiles'}
                or data['schema_version'] != SCHEMA_VERSION
                or not isinstance(data['profiles'], dict)
                or not 1 <= len(data['profiles']) <= 16
                or not isinstance(data['default'], str)
                or data['default'] not in data['profiles']):
            raise ValueError
        for name, profile in data['profiles'].items():
            if (not re.fullmatch(r'[a-z][a-z0-9-]{0,39}', name)
                    or not isinstance(profile, dict)
                    or set(profile) != {'required', 'optional', 'disabled'}):
                raise ValueError
            combined = []
            for role in ('required', 'optional', 'disabled'):
                values = profile[role]
                if not isinstance(values, list) or not all(isinstance(v, str) for v in values):
                    raise ValueError
                combined.extend(values)
            if (len(combined) != len(CAPABILITIES) or set(combined) != set(CAPABILITIES)
                    or not SAFETY_DISABLED.issubset(profile['disabled'])):
                raise ValueError
            if (any(cap not in profile['disabled'] for cap in PROCESS_ROLES)
                    and 'container' in profile['disabled']):
                raise ValueError
        return data
    except (OSError, ValueError, TypeError, RecursionError, InspectionError):
        raise InspectionError('INVALID_PROFILES') from None


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('duplicate key')
        result[key] = value
    return result


def _gateway_atom(atom):
    """Typed scalar from a small, unambiguous subset of YAML (not general YAML)."""
    if atom in ('true', 'false'):
        return atom == 'true'
    if len(atom) <= 20 and re.fullmatch(r'0|[1-9][0-9]*', atom):
        return int(atom)
    if len(atom) <= 32 and re.fullmatch(r'(?:0|[1-9][0-9]*)\.[0-9]+', atom):
        value = float(atom)
        if math.isfinite(value):
            return value
    if len(atom) >= 2 and atom[0] in ("'", '"') and atom[-1] == atom[0]:
        # No escapes, embedded quotes, whitespace or multiline text are supported.
        if re.fullmatch(r'[A-Za-z0-9_./:@+%=-]*', atom[1:-1]):
            return atom[1:-1]
    elif (re.fullmatch(r'[A-Za-z_/][A-Za-z0-9_./:@+%=-]*', atom)
          and not atom.endswith(':')
          and atom.lower() not in ('null', 'true', 'false', 'yes', 'no', 'on', 'off',
                                    'y', 'n', 'nan', 'inf')):
        return atom
    raise ValueError


def _gateway_mapping(text):
    """Parse and validate every entry in the supported flat Gateway YAML subset.

    ASCII LF/CRLF, spaces, column-zero known keys, and single-line typed scalars
    only. Requiring complete scalar tokens means flag-like lines inside quotes,
    block scalars, sequences, aliases or nested mappings cannot become entries.
    This checks representation/types, not Gateway business limits or readiness.
    """
    text = text.replace('\r\n', '\n')
    if not text.isascii() or any(c != '\n' and not 32 <= ord(c) <= 126 for c in text):
        raise ValueError
    allowed = set(FLAGS) | GATEWAY_TEXT_KEYS | GATEWAY_INTEGER_KEYS | GATEWAY_NUMBER_KEYS
    mapping = {}
    for line in text.split('\n'):
        if not line.strip(' ') or line.lstrip(' ').startswith('#'):
            continue
        entry = re.fullmatch(r'([a-z][a-z0-9_]*): +([^ ].*)', line)
        if entry is None or entry[1] not in allowed or entry[1] in mapping:
            raise ValueError
        key, raw = entry[1], entry[2]
        atom, separator, trailing = raw.partition(' ')
        if separator and trailing.strip(' ') and not trailing.lstrip(' ').startswith('#'):
            raise ValueError
        value = _gateway_atom(atom)
        expected = ((bool,) if key in FLAGS else (str,) if key in GATEWAY_TEXT_KEYS else
                    (int,) if key in GATEWAY_INTEGER_KEYS else (int, float))
        if type(value) not in expected:
            raise ValueError
        mapping[key] = value
    if any(flag not in mapping or type(mapping[flag]) is not bool for flag in FLAGS):
        raise ValueError
    return mapping


def freshness_status(age, maximum=MAX_OBSERVATION_AGE):
    if age is None or not math.isfinite(age) or age < 0:
        return 'UNVERIFIED'
    return 'DEGRADED' if age > maximum else 'PASS'


def combine(statuses):
    for status in ('BLOCKED', 'DEGRADED', 'UNVERIFIED', 'PASS'):
        if status in statuses:
            return status
    return 'DISABLED'


def overall(capabilities):
    statuses = []
    for cap in capabilities:
        if cap['requirement'] == 'disabled':
            continue
        status = cap['status']
        if cap['requirement'] == 'optional' and status == 'BLOCKED':
            status = 'DEGRADED'
        statuses.append(status)
    return combine(statuses)


def _utc_now():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds').replace('+00:00', 'Z')


def _process_role(argv):
    """Match executable/script positions, never substrings or arbitrary arguments.

    Ignore ros2 launch/run parents, shell commands, diagnostic arguments and
    python -c/-m. A direct script uses its audited container path; Python-launched
    installed console scripts use the exact lib/<package>/<executable> suffix.
    """
    if not argv:
        return None
    executable = Path(argv[0]).name
    python = re.fullmatch(r'python(?:3(?:\.10)?)?', executable)
    target = argv[1] if python and len(argv) > 1 else argv[0]
    if python and target.startswith('-'):
        return None
    console = {
        'agent': '/lib/robot_agent/robot_agent_node',
        'gateway': '/lib/robot_gateway/robot_gateway_node',
        'camera': '/lib/deptrum-ros-driver-aurora930/aurora930_node',
    }
    if target.startswith('/') and target.endswith('/lib/robot_agent/robot_agent_wait_only_test_node'):
        return 'agent'  # Candidate only; profile/source/ownership are not attested.
    for role, suffix in console.items():
        if target.startswith('/') and target.endswith(suffix):
            return role
    scripts = {
        '/home/ubuntu/ros2_ws/vision/scripts/vision_worker.py': 'vision',
        '/home/ubuntu/ros2_ws/vision/scripts/motion_worker.py': 'motion',
    }
    return scripts.get(target)


def _process_stat(raw):
    # comm is parenthesized and may itself contain spaces or parentheses.
    tail = raw.decode('ascii').rsplit(')', 1)[1].split()
    value = int(tail[19])  # /proc/<pid>/stat field 22.
    state = tail[0]
    if value < 0 or state not in ('R', 'S', 'D', 'Z', 'T', 't', 'X', 'x', 'I', 'P'):
        raise ValueError
    return state, value


class Inspector:
    def __init__(self, root=None, system=None, utc_now=_utc_now, monotonic=time.monotonic):
        self.root = Path(root) if root is not None else Path(__file__).resolve().parents[2]
        self.system = system if system is not None else ReadOnlySystem()
        self.utc_now, self.monotonic = utc_now, monotonic
        self.evidence = []
        self.deadline = 0

    def add(self, capability, check, status, observed, age=None):
        ident = capability + '.' + check
        self.evidence.append({'check_id': ident, 'capability': capability,
                              'status': status, 'observed': observed,
                              'observed_at_utc': self.utc_now(),
                              'evidence_age_seconds': age})
        return status

    def remaining(self):
        return max(0.0, self.deadline - self.monotonic())

    def command(self, argv):
        remaining = self.remaining()
        if remaining <= 0:
            return CommandResult('INSPECTION_DEADLINE')
        return self.system.run(argv, min(COMMAND_TIMEOUT, remaining))

    def file_check(self, capability, path, kind='file', device=False):
        display = str(path) if device else str(path.relative_to(self.root))
        if self.remaining() <= 0:
            return self.add(capability, 'metadata:' + display, 'UNVERIFIED',
                            {'path': display, 'code': 'INSPECTION_DEADLINE'})
        try:
            info = self.system.metadata(path)
            valid = (stat.S_ISDIR(info.st_mode) if kind == 'directory' else
                     stat.S_ISCHR(info.st_mode) if kind == 'character_device' else
                     stat.S_ISREG(info.st_mode))
            status = 'PASS' if valid else 'BLOCKED'
            value = {'path': display, 'code': 'TYPE_MATCH' if valid else 'WRONG_TYPE',
                     'scope': 'metadata_only', 'access_tested': False}
        except FileNotFoundError:
            status, value = 'BLOCKED', {'path': display, 'code': 'NOT_FOUND'}
        except OSError:
            status, value = 'UNVERIFIED', {'path': display, 'code': 'METADATA_UNAVAILABLE'}
        return self.add(capability, 'metadata:' + display, status, value)

    def container(self):
        result = self.command(INSPECT_COMMAND)
        if result.code != 'OK':
            status = 'BLOCKED' if result.code in ('DOCKER_MISSING', 'CONTAINER_NOT_FOUND') else 'UNVERIFIED'
            return self.add('container', 'state', status, {'code': result.code}), None
        try:
            data = json.loads(result.output, object_pairs_hook=_unique_object)
            if (set(data) != {'id', 'name', 'status', 'running'}
                    or not re.fullmatch('[0-9a-f]{64}', data['id'])
                    or data['name'] != '/' + CONTAINER
                    or data['status'] not in ('created', 'running', 'paused', 'restarting',
                                              'removing', 'exited', 'dead')
                    or type(data['running']) is not bool):
                raise ValueError
        except (ValueError, TypeError, KeyError, RecursionError):
            return self.add('container', 'state', 'UNVERIFIED', {'code': 'INVALID_DOCKER_RESPONSE'}), None
        age = self.age(result)
        status = freshness_status(age) if data['status'] == 'running' and data['running'] else 'BLOCKED'
        self.add('container', 'state', status,
                 {'name': CONTAINER, 'state': data['status'], 'running': data['running'],
                  'scope': 'container_state_only'}, age)
        return status, data if status == 'PASS' else None

    def age(self, result):
        if result.observed_monotonic is None:
            return None
        age = self.monotonic() - result.observed_monotonic
        return round(age, 6) if math.isfinite(age) and age >= 0 else None

    def processes(self, container):
        result = self.command(TOP_COMMAND) if container is not None else CommandResult('CONTAINER_NOT_OBSERVED_RUNNING')
        matches = {role: [] for role in PROCESS_ROLES}
        complete = result.code == 'OK'
        if complete:
            try:
                lines = result.output.decode('ascii').splitlines()
                if (not lines or lines[0].split() != ['PID', 'COMMAND']
                        or not 1 <= len(lines) - 1 <= MAX_PROCESSES):
                    raise ValueError
                pids = []
                for line in lines[1:]:
                    fields = line.split()
                    if len(fields) != 2 or not re.fullmatch(r'[1-9][0-9]{0,6}', fields[0]):
                        raise ValueError
                    pid = int(fields[0])
                    if not 0 < pid <= 4194304 or pid in pids:
                        raise ValueError
                    pids.append(pid)
                for pid in sorted(pids):
                    if self.remaining() <= 0:
                        complete = False
                        break
                    base = Path('/proc') / str(pid)
                    try:
                        _, before = _process_stat(self.system.read(base / 'stat', 4096))
                        raw = self.system.read(base / 'cmdline', 16384)
                        state, after = _process_stat(self.system.read(base / 'stat', 4096))
                        if before != after or not raw.endswith(b'\0'):
                            raise ValueError
                        argv = raw[:-1].decode('utf-8').split('\0')
                        role = _process_role(argv)
                        if role is not None:
                            matches[role].append({'pid': pid, 'start_ticks': before,
                                                  'state': state})
                    except (OSError, ValueError, IndexError, InspectionError):
                        complete = False
            except (ValueError, TypeError, RecursionError):
                complete = False
        age = self.age(result)
        observations = {}
        for role in PROCESS_ROLES:
            matches[role].sort(key=lambda row: (row['pid'], row['start_ticks']))
            count = len(matches[role])
            status = ('BLOCKED' if count > 1 else
                      'UNVERIFIED' if not complete else
                      'DEGRADED' if count == 1 and matches[role][0]['state'] in ('T', 't', 'Z', 'X', 'x') else
                      freshness_status(age) if count == 1 else 'DEGRADED')
            observations[role] = (status, {'code': 'PROCESS_METADATA_ONLY',
                'matching_processes': matches[role], 'scan_complete': complete,
                'exact_argv_match_count': count, 'source_code': result.code}, age)
        return observations

    def gateway_defaults(self):
        path = self.root / 'ros2_ws/src/robot_gateway/config/gateway.yaml'
        if self.remaining() <= 0:
            return self.add('gateway_defaults', 'shipped_flags', 'UNVERIFIED',
                            {'code': 'INSPECTION_DEADLINE'})
        try:
            text = self.system.read(path, 65536).decode('utf-8')
            mapping = _gateway_mapping(text)
            flags = {flag: mapping[flag] for flag in FLAGS}
            status = 'BLOCKED' if any(flags.values()) else 'PASS'
            observed = {'scope': 'shipped_source_configuration_only', 'flags': flags,
                        'effective_runtime_configuration': 'UNVERIFIED'}
        except FileNotFoundError:
            status, observed = 'BLOCKED', {'code': 'CONFIG_NOT_FOUND'}
        except (OSError, ValueError, InspectionError):
            status, observed = 'UNVERIFIED', {'code': 'CONFIG_UNREADABLE_OR_UNSUPPORTED'}
        return self.add('gateway_defaults', 'shipped_flags', status, observed)

    def inspect(self, command='status', profile_name=None):
        if command not in ('doctor', 'status', 'plan'):
            raise InspectionError('INVALID_COMMAND')
        self.deadline = self.monotonic() + MAX_INSPECTION_SECONDS
        self.evidence = []
        profiles = load_profiles(self.system, self.root)
        name = profile_name if profile_name is not None else profiles['default']
        if not isinstance(name, str) or name not in profiles['profiles']:
            raise InspectionError('UNKNOWN_PROFILE')
        profile = profiles['profiles'][name]
        roles = {cap: role for role in ('required', 'optional', 'disabled') for cap in profile[role]}
        active = {cap for cap in CAPABILITIES if roles[cap] != 'disabled'}
        container = None
        if 'container' in active or active.intersection(PROCESS_ROLES):
            _, container = self.container()
        process = self.processes(container) if active.intersection(PROCESS_ROLES) else {}
        capabilities = []
        for cap in CAPABILITIES:
            if roles[cap] == 'disabled':
                self.add(cap, 'profile', 'DISABLED', {'code': 'DISABLED_BY_PROFILE',
                                                    'actions_available': False})
            elif cap == 'container':
                # Its check was collected once before process inspection.
                pass
            elif cap == 'gateway_defaults':
                self.gateway_defaults()
            elif cap in SOURCES:
                for relative in SOURCES[cap]:
                    self.file_check(cap, self.root / relative)
                for device in DEVICES.get(cap, ()):
                    kind = 'directory' if device in ('/dev/bus/usb', '/dev/snd') else 'character_device'
                    self.file_check(cap, Path(device), kind, device=True)
                if cap == 'vision':
                    self.file_check(cap, self.root / 'ros2_ws/vision/.venv/bin/python')
                    self.file_check(cap, self.root / 'ros2_ws/vision/models/person/yolo26n_ncnn_model', 'directory')
                if cap in process:
                    status, observed, age = process[cap]
                    self.add(cap, 'process_identity', status, observed, age)
                self.add(cap, 'runtime_dependencies', 'UNVERIFIED',
                         {'code': 'CONTAINER_IMPORTS_NOT_EXECUTED',
                          'declared_prerequisites': DEPENDENCIES[cap]})
            else:
                code = {'data_freshness': 'NO_PASSIVE_DATA_FRESHNESS_EVIDENCE',
                        'agent_readiness': 'NO_IDLE_OR_ACCEPTANCE_QUERY',
                        'backend_readiness': 'NO_AUTHENTICATED_E2E_EVIDENCE'}[cap]
                self.add(cap, 'readiness', 'UNVERIFIED', {'code': code})
            checks = [e for e in self.evidence if e['capability'] == cap]
            capabilities.append({'name': cap, 'requirement': roles[cap],
                                 'status': combine([e['status'] for e in checks]),
                                 'check_ids': [e['check_id'] for e in checks]})
        report = {'schema_version': SCHEMA_VERSION, 'observed_at_utc': self.utc_now(),
                  'profile': name, 'command': command, 'overall_status': overall(capabilities),
                  'capabilities': capabilities, 'evidence': self.evidence,
                  'warnings': ['PASS_APPLIES_ONLY_TO_NAMED_CHECK',
                               'PASSIVE_OBSERVATION_IS_NOT_PHYSICAL_READINESS',
                               'PROCESS_SNAPSHOT_IS_NOT_PROCESS_OWNERSHIP',
                               'EFFECTIVE_GATEWAY_FLAGS_UNVERIFIED',
                               'BACKEND_AUTHENTICATED_E2E_UNVERIFIED'],
                  'plan': []}
        if command == 'plan':
            report['plan'] = [
                {'order': 1, 'action': 'review_observations', 'starts_processes': False},
                {'order': 2, 'action': 'resolve_missing_or_unverified_prerequisites_under_separate_approval',
                 'starts_processes': False},
                {'order': 3, 'action': 'review_ROBO_OPS_02_then_03_then_04', 'starts_processes': False},
            ]
        report['exit_code'] = EXIT_CODES[report['overall_status']]
        return report


def error_report(code, command='status'):
    # Controlled error codes only. Never serialize arbitrary exceptions or input.
    return {'schema_version': SCHEMA_VERSION, 'observed_at_utc': _utc_now(),
            'profile': None, 'command': command, 'overall_status': 'BLOCKED',
            'capabilities': [], 'evidence': [], 'warnings': [code], 'plan': [],
            'exit_code': 64}
