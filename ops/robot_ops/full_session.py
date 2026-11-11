"""FULL bringup behind scripts/robot-up, robot-status and robot-down (default profile).

robot-up, after a passing preflight, starts one managed session: the retained ROS container (only if it
was stopped), hsmibot_full.launch.py inside it, then the existing FULL Gateway and telemetry containers.
It never creates containers, a Broker or credentials, never edits START/map files or sends a goal.
Starting the subsystems is NOT motion authorization: without --approve-live the session ends with
navigation blocked. Only the attended --approve-live invocation confirms the already measured START,
and only after the Gateway proves fresh AMCL/LiDAR/TF evidence. The motor bridge is
idle at zero and only a Backend Mission through the Gateway lease can drive it. Any robot runtime not
started by this session is a conflict and nothing is started on top of it. robot-down stops only what
the session record says it started; robot-status is read-only. --minimal stays the SB-01 offline plan.
When configured, the existing local AI container is started and verified before ROS;
only a container started by this session is stopped after its consumers.
"""

import argparse
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import signal
import stat
import subprocess
import sys
import time

from robot_ops.full_probe import PREFLIGHT_CHECKS
from robot_ops.inspection import _utc_now
from robot_ops import active_map, face_ai

CONTAINER = 'gfa26se22-hsmibot-ros'
GATEWAY = 'hsmibot-full-gateway'
TELEMETRY = 'hsmibot-robot-telemetry'
# The ROS launch has exactly one owner: hsmibot-robot.service. robot-up starts it, robot-down stops it,
# and the Mode Manager switches NAVIGATION/MAPPING by letting it exit so systemd relaunches in the new
# mode. Neither unit is enabled at boot, and the service refuses to start without this session's
# launch.env, so "systemd owns the launch" never means "the robot starts by itself".
SYSTEMD_UNIT = 'hsmibot-robot.service'
MODE_UNIT = 'hsmibot-mode-manager.service'
# Capabilities frozen at preflight, handed to the unit so a mode-switch relaunch keeps camera, vision,
# capture, effects and the Aurora overlay instead of silently coming back reduced (ops/bringup/common.sh).
SESSION_ENV_NAME = 'launch.env'
# Mode Manager state, written only by it (docs/contracts/mapping-studio-v1.md section 1). Read-only here.
MODE_DIR = Path(os.environ.get('HSMIBOT_MODE_DIR') or '/var/lib/hsmibot-mode')
MODES = ('NAVIGATION', 'MAPPING')
# `systemctl is-active` states that prove a unit is not running. Anything else, including a timed-out
# query or a transitional state, is not proof and keeps cleanup incomplete.
STOPPED_UNIT_STATES = ('inactive', 'failed', 'unknown', 'dead')
# Repository default registry entry only. robot-up uses whatever map active-map.json registers once its
# YAML/image hashes verify (active_map.inspect, multi-map-v1 section 4); it never takes a map path argument.
EXPECTED_MAP = 'map_apartment_20261104.yaml'
WS = '/home/ubuntu/ros2_ws'
LAUNCH_FILE = 'hsmibot_full.launch.py'
MAPPING_LAUNCH_FILE = 'hsmibot_mapping.launch.py'
LAUNCH = WS + '/src/bringup/launch/' + LAUNCH_FILE
# Either mode's launch is the one owned process: the Mode Manager switches which one runs, and robot-down
# must stop whichever is up (docs/contracts/mapping-studio-v1.md section 1).
LAUNCH_ROLES = ('launch:' + LAUNCH_FILE, 'launch:' + MAPPING_LAUNCH_FILE)
# The in-container wrapper of ops/bringup/hsmibot-launch.sh, before it execs ros2 launch.
LAUNCH_WRAPPER_MARK = 'echo $$ > ' + '/tmp/hsmibot-full-launch.pid'
# Same PID file as ops/bringup/hsmibot-launch.sh, so the systemd path and this CLI refuse each other.
LAUNCH_PID = '/tmp/hsmibot-full-launch.pid'
LAUNCH_LOG = '/tmp/hsmibot-full/launch.log'
# DDS settings of the FULL Gateway/telemetry containers (ops/bringup/hsmibot-containers.sh).
DDS_ENV = ('ROS_DOMAIN_ID=0', 'ROS_LOCALHOST_ONLY=0', 'RMW_IMPLEMENTATION=rmw_fastrtps_cpp')
EFFECTS_ENV = Path('/etc/hsmibot-full/effects.env')
STATE_DIR = Path('/tmp') / ('hsmibot-full-%d' % os.getuid())
REPO = Path(__file__).resolve().parents[2]
PROBE = Path(__file__).with_name('full_probe.py')
LOCALIZATION_CONFIRM = Path(__file__).with_name('localization_confirm.py')
# Only the base install, the workspace install and the Aurora overlay: never a /tmp build overlay.
SOURCE_ROS = ('source /opt/ros/humble/setup.bash && source %s/install/setup.bash && '
              '{ [ ! -f /home/ubuntu/deptrum_ws/install/setup.bash ] || '
              'source /home/ubuntu/deptrum_ws/install/setup.bash; }' % WS)
# Retained only so a session started by an older robot-up (which exec'd this itself) is still
# recognised on sight during the migration; nothing here starts it any more.
LEGACY_LAUNCH_SCRIPT = ('set +u; (umask 077; mkdir -p /tmp/hsmibot-full; : > %s) && %s && echo $$ > %s && '
                 'exec ros2 launch %s camera:=true vision:=true >> %s 2>&1'
                 % (LAUNCH_LOG, SOURCE_ROS, LAUNCH_PID, LAUNCH, LAUNCH_LOG))
PROBE_WINDOW = 6.0
POLL_SECONDS = 5.0
GATEWAY_WAIT_SECONDS = 60.0
LOCALIZATION_WAIT_SECONDS = 45.0
FINAL_ATTEMPTS = 3  # re-observations before unverifiable core evidence after the Gateway start rolls back
NAV2 = ('map_server', 'amcl', 'controller_server', 'smoother_server', 'planner_server', 'behavior_server',
        'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor')
# Exact endpoint ownership the Gateway graph_ready() and motor bridge ready() enforce:
# (publishers, subscribers) as namespace-qualified node names; None = readers not checked.
OWNERS = {
    '/full/cmd_vel_nav': (['/behavior_server', '/controller_server', '/robot_mqtt_gateway_full'], ['/velocity_smoother']),
    '/full/cmd_vel_smoothed': (['/velocity_smoother'], ['/collision_monitor']),
    '/full/cmd_vel_safe': (['/collision_monitor'], ['/minimal_motor_bridge']),
    '/full/set_motor': (['/minimal_motor_bridge'], ['/ros_robot_controller']),
    '/full/execution_lease': (['/robot_mqtt_gateway_full'], ['/minimal_motor_bridge']),
    '/full/motor_status': (['/minimal_motor_bridge'], None),
    '/full/disabled_goal_pose': ([], None),
}
VISION = (('/robot_agent/vision/person_detections', 'infer_person_server.py'),
          ('/robot_agent/vision/face_detections', 'infer_face_server.py'),
          ('/robot_agent/vision/face_recognition', 'infer_recognition_server.py'))
# robot_mqtt_gateway/localization.py LocalizationState.status() when ready().
LOCALIZATION_READY = ['START_POSE_CONFIGURED', 'AMCL_ACTIVE', 'LOCALIZATION_READY']
# SUBSYSTEM_READY: these rows OK (map_server/AMCL and the rest of Nav2 lifecycle active, fresh /scan_raw,
# RF2O/EKF odom->base_footprint, single nodes) plus the map->base_footprint TF. MOTION_READY additionally
# needs the motor chain, LocalizationGuard READY on the registered map and the Gateway/bridge motion gates.
SUBSYSTEM_ROWS = ('ros_container', 'launch', 'lidar', 'odometry', 'nav2', 'singletons')
READINESS_HELP = ('SUBSYSTEM_READY = map_server/AMCL lifecycle active, TF map->odom->base_footprint, /scan_raw fresh, '
                  'ROS graph ready; MOTION_READY = SUBSYSTEM_READY + LocalizationGuard READY on the active map + '
                  'motor/graph/admission gates')
FORBIDDEN_NODES = ('/robot_agent', '/robot_agent_node', '/robot_agent_wait_only_test', '/robot_mqtt_gateway',
                   '/odom_publisher', '/controller', '/sim_motor_bridge', '/sim_rrc')
# First match wins; argv is classified here and never printed.
ROLE_PATTERNS = (
    ('foxglove_bridge', 'foxglove_bridge'), ('rosbridge', 'rosbridge'), ('rviz', 'rviz2'),
    ('simulation', 'gzserver'), ('simulation', 'sim_motor_bridge'), ('simulation', 'sim_rrc'),
    ('lidar', 'sllidar_node'), ('rf2o', 'rf2o_laser_odometry_node'), ('ekf', 'ekf_node'),
    ('static_tf', 'static_transform_publisher'), ('camera', 'aurora930_node'),
    ('nav2', 'component_container'), ('nav2', '/lib/nav2_'), ('vision', '/vision/scripts/'),
    ('rrc', 'ros_robot_controller'), ('motor_bridge', 'minimal_motor_bridge'),
    ('environment_monitor', 'robot_agent.environment_monitor'),
    ('media_capture', 'robot_agent.media.node'), ('media_capture', 'robot_media_capture'),
    ('legacy_controller', 'odom_publisher'), ('effects_agent', 'effects_agent'),
    ('effects_agent', 'robot_agent_effects'), ('gateway', 'robot_mqtt_gateway'), ('agent', 'robot_agent'))
REPORT = re.compile(r'FULL_NAVIGATION graph_ready=(\S+) mqtt_ready=(\S+) active=(\S+) faulted=(\S+) '
                    r'localization_ready=(\S+)')
BLOCKED = re.compile(r'FULL_NAVIGATION_BLOCKED: ([A-Z0-9_]+)')
TELEMETRY_LINE = re.compile(r'TELEMETRY connected=(\S+)')
EXIT = {'WAITING_BACKEND': 0, 'EXECUTING': 0, 'MOTION_BLOCKED': 1, 'LOCAL_READY': 1, 'DEGRADED': 2,
        'FAILED': 3, 'CONFLICT': 3, 'UNVERIFIED': 3, 'STOPPED': 4}
HINTS = {
    'STOPPED': 'nothing running; start subsystems with ./scripts/robot-up, or '
               './scripts/robot-up --approve-live to also assert the measured START',
    'CONFLICT': 'robot runtime not started by robot-up is present; stop it with its own owner '
                '(robot-stationary down, its Ctrl-C terminal, docker stop NAME); robot-up/down never touch it',
    'FAILED': 'inspect: docker exec %s tail -n 100 %s; then ./scripts/robot-down' % (CONTAINER, LAUNCH_LOG),
    'DEGRADED': 'navigation core is up, a FULL capability is not; inspect: docker exec %s tail -n 100 %s'
                % (CONTAINER, LAUNCH_LOG),
    'LOCAL_READY': 'local robot ready; Backend link not ready: docker logs --tail 50 ' + GATEWAY,
    'MOTION_BLOCKED': 'navigation is blocked: inspect the start_config/localization rows, place the robot at '
                      'the measured START, then restart the attended session with robot-down followed by '
                      './scripts/robot-up --approve-live',
    'WAITING_BACKEND': 'stationary, motor path READY_IDLE at zero, waiting for Backend Missions',
    'EXECUTING': 'a Backend Mission is running; motion only under the Gateway lease (robot-down stops the Gateway '
                 'first, which revokes it and cancels Nav2)',
    'UNVERIFIED': 'evidence missing (Docker, process scan, ROS graph or logs failed); nothing is claimed '
                  'stopped or ready; rerun ./scripts/robot-status',
}


class Refused(Exception):
    """Nothing was started (or stopped)."""


class Failed(Exception):
    """A started session failed; owned components are rolled back."""


def _run(argv, timeout, stdin=None):
    try:
        result = subprocess.run(list(argv), input=stdin, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return 124, '', ''
    except OSError:
        return 127, '', ''
    return (result.returncode, result.stdout.decode('utf-8', 'replace'),
            result.stderr.decode('utf-8', 'replace'))


def process_role(argv):
    """Robot runtime role of an in-container process, or None for shells/tools/probes."""
    for index, arg in enumerate(argv[:-1]):
        if os.path.basename(arg) == 'ros2' and argv[index + 1] == 'launch':
            target = [os.path.basename(a) for a in argv[index + 2:index + 4]
                      if ':=' not in a and not a.startswith('-')]
            return 'launch:' + ' '.join(target)
    text = ' '.join(argv)
    for role, needle in ROLE_PATTERNS:
        if needle in text:
            return role
    if '--ros-args' in argv:
        return 'ros_node:' + os.path.basename(argv[0])
    return None


def split_processes(processes, session, ros_id):
    """(managed, unmanaged runtime) processes; managed means the session launch's own process group."""
    launch = session.get('launch') if session else None
    group = launch['pid'] if launch and session['ros_container']['id'] == ros_id else None
    managed, unmanaged = [], []
    for row in processes or ():
        if group is not None and row['pgid'] == group:
            managed.append(row)
        elif process_role(row['argv']):
            unmanaged.append(row)
    return managed, unmanaged


def launch_alive(session, processes, ros_id):
    launch = session.get('launch') if session else None
    return bool(launch and session['ros_container']['id'] == ros_id and any(
        row['pid'] == launch['pid'] and row['ticks'] == launch['ticks'] for row in processes or ()))


def roles(rows):
    found = {}
    for row in rows:
        found.setdefault(process_role(row['argv']), []).append(row['pid'])
    return ', '.join('%s(pid %s)' % (role, ','.join(map(str, sorted(pids)))) for role, pids in sorted(found.items()))


def container_conflicts(inventory, session):
    owned = set(session['containers'].values()) if session else set()
    found = []
    for name, item in sorted(inventory.items()):
        lowered = name.lower()
        if (item['state'] in ('running', 'restarting') and name != CONTAINER and item['id'] not in owned and
                (name in (GATEWAY, TELEMETRY) or lowered.startswith(('hsmibot-ros', 'hsmibot-c8', 'hsmibot-sim')) or
                 any(word in lowered for word in ('gateway', 'telemetry', 'foxglove', 'mock')))):
            found.append(name)
    return found


def _fresh(runtime, topic, age):
    row = (runtime or {}).get('topics', {}).get(topic) or {}
    return bool(row.get('count')) and row.get('age') is not None and row['age'] <= age


def _motor_status(runtime):
    try:
        value = json.loads(runtime['text']['/full/motor_status'])
        return value if isinstance(value, dict) else None
    except (KeyError, TypeError, ValueError):
        return None


def _docker_time(stamp):
    """Docker RFC3339Nano stamp (up to 9 fractional digits) as an aware datetime, else None.

    Python 3.10's fromisoformat takes only 0, 3 or 6 digits; truncating to 6 keeps the ordering."""
    match = re.fullmatch(r'(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)(?:\.(\d{1,9}))?(Z|[+-]\d\d:\d\d)', stamp.strip())
    if not match:
        return None
    base, fraction, zone = match.groups()
    try:
        return datetime.fromisoformat(base + ('.' + fraction.ljust(6, '0')[:6] if fraction else '') +
                                      ('+00:00' if zone == 'Z' else zone))
    except ValueError:
        return None


def ownership_problems(ownership):
    """Topics whose endpoints differ from the exact single-owner chain; anything unobserved fails closed."""
    problems = []
    for topic, (publishers, subscribers) in OWNERS.items():
        entry = ownership.get(topic) if isinstance(ownership, dict) else None
        if (not isinstance(entry, dict) or not isinstance(entry.get('publishers'), list) or
                not isinstance(entry.get('subscribers'), list)):
            problems.append(topic + ' unobserved')
            continue
        found = sorted(entry['publishers'])
        # Humble's behavior_server has one publisher per behavior plugin: identity matters, not count.
        publishers_ok = set(found) == set(publishers) if topic == '/full/cmd_vel_nav' else found == publishers
        if not publishers_ok or (subscribers is not None and sorted(entry['subscribers']) != subscribers):
            problems.append(topic)
    return problems


def core_unverified(result):
    """Core/runtime rows whose evidence is missing (not Backend or log-only gaps)."""
    return ['%s(%s)' % (r['name'], r['detail']) for r in result['rows']
            if r['status'] == 'UNKNOWN' and r['group'] in ('core', 'evidence')]


def _failing(rows):
    return {group: [r['name'] for r in rows if r['group'] == group and r['status'] == 'FAIL']
            for group in ('core', 'extra', 'backend', 'motion')}


# Capabilities that are genuinely DEGRADED when they fail but are not motion gates: they touch no
# Nav2 lifecycle node, localization, motor watchdog, execution lease, geofence or command
# authorization. Only add a name here when losing it cannot make motion less safe.
MOTION_NEUTRAL_EXTRA = ('environment', 'media_capture')


def capture_health(runtime, managed):
    """Passive, exact single-owner media status; never an upload/AI success assertion."""
    topic = '/media/capture/status'
    processes = [p for p in managed if process_role(p['argv']) == 'media_capture']
    if len(processes) != 1 or runtime.get('nodes', {}).get('/robot_media_capture') != 1:
        return False, 'MEDIA_PROCESS_OR_NODE_NOT_SINGLE'
    if ((runtime.get('ownership', {}).get(topic) or {}).get('publishers') != ['/robot_media_capture']):
        return False, 'MEDIA_STATUS_OWNER_MISMATCH'
    if not _fresh(runtime, topic, 3.0):
        return False, 'MEDIA_HEARTBEAT_STALE_OR_MISSING'
    try:
        status = json.loads(runtime.get('text', {}).get(topic, ''))
        age = status['progress_age_seconds']
        valid = (status['schema_version'] == '1.0' and type(age) in (int, float)
                 and math.isfinite(age) and 0 <= age <= 120 and status['state'] == 'RUNNING')
    except (ValueError, KeyError, TypeError):
        valid = False
    return (True, 'single SSD worker progressing; not proof of AI/upload completion') if valid else (
        False, 'MEDIA_STORAGE_PAUSED_OR_WORKER_NOT_PROGRESSING')


def capture_host_mount(mounts, storage):
    """A container bind is not proof of an SSD: verify its host source before launch."""
    try:
        if (not isinstance(storage, dict) or not {'root', 'ssd_mount'} <= set(storage)
                or set(storage) - {'root', 'ssd_mount', 'host_fs_uuid'}):
            raise ValueError()
        root, mount = (PurePosixPath(storage[key]) for key in ('root', 'ssd_mount'))
        if (not root.is_absolute() or not mount.is_absolute() or '..' in root.parts or '..' in mount.parts
                or mount == PurePosixPath('/')):
            raise ValueError()
        relative = root.relative_to(mount)
        found = [m for m in mounts or () if m.get('Destination') == str(mount)]
        if len(found) != 1 or found[0].get('Type') != 'bind' or found[0].get('RW') is not True:
            raise ValueError()
        source = Path(found[0]['Source'])
        if not source.is_absolute() or not source.is_dir():
            raise ValueError()
        mapped_root = source.joinpath(*relative.parts)
        if any(p.is_symlink() for p in (mapped_root, *mapped_root.parents)):
            raise ValueError()
        ancestor = next((p for p in (source, *source.parents) if os.path.ismount(p)), None)
        pinned = storage.get('host_fs_uuid')
        root_disk = source.stat().st_dev == Path(source.anchor).stat().st_dev
        if (ancestor is None or ((ancestor == Path(ancestor.anchor) or root_disk) and not pinned)
                or (pinned is not None and not capture_nvme_uuid(source, pinned))
                or mapped_root.stat().st_dev != source.stat().st_dev
                or not mapped_root.is_dir() or mapped_root.stat().st_mode & 0o077):
            raise ValueError()
    except (OSError, ValueError, KeyError, TypeError):
        return ['MEDIA_HOST_SSD_UNVERIFIED: require a writable SSD bind and private root; refusing system-disk fallback']
    return []


def capture_nvme_uuid(path, expected):
    """Explicitly permit a Pi booting from NVMe; UUID alone must not admit an SD clone."""
    if not isinstance(expected, str) or not re.fullmatch(r'[0-9a-fA-F]{8}(?:-[0-9a-fA-F]{4}){3}-[0-9a-fA-F]{12}', expected):
        return False
    try:
        result = subprocess.run(['findmnt', '--json', '--target', str(path), '--output', 'SOURCE,FSTYPE,UUID'],
                                capture_output=True, timeout=5)
        rows = json.loads(result.stdout)['filesystems']
        if result.returncode or len(rows) != 1:
            return False
        row = rows[0]
        device = row['source'].split('[', 1)[0]
        return (str(row.get('uuid') or '').lower() == expected.lower() and row.get('fstype') == 'ext4'
                and re.fullmatch(r'/dev/nvme\d+n\d+(?:p\d+)?', device) is not None
                and stat.S_ISBLK(Path(device).stat().st_mode))
    except (OSError, ValueError, KeyError, TypeError, subprocess.TimeoutExpired):
        return False


def motion_ready(result):
    """Motion readiness from the core and motion gates, never from the aggregate capability state.

    An environment or independent media outage reports DEGRADED without changing the motor path.
    Every other failing capability, any core or motion failure, any missing evidence
    and any conflict still blocks exactly as before."""
    if result['state'] in ('WAITING_BACKEND', 'EXECUTING'):
        return True
    if result['state'] != 'DEGRADED':
        return False
    # DEGRADED already proves: no conflict, a managed session, no core failure, no UNKNOWN row.
    # The state chain stops at 'extra', so the motion and backend groups are still unchecked here.
    if result['failing']['motion'] or result['failing']['backend']:
        return False
    return not [name for name in result['failing']['extra'] if name not in MOTION_NEUTRAL_EXTRA]


def readiness(result):
    """MOTION_READY, SUBSYSTEM_READY or NOT_READY; motion is never ready without the navigation subsystems."""
    if not result.get('navigation_subsystem_ready'):
        return 'NOT_READY'
    return 'MOTION_READY' if motion_ready(result) else 'SUBSYSTEM_READY'


def evaluate(obs, phase='full'):
    """Pure readiness decision from one observation; phase 'local' ignores Gateway/telemetry/motion.

    Missing evidence is UNKNOWN (state UNVERIFIED), never absence or readiness; a conflict always blocks."""
    rows = []

    def row(name, group, status, detail):
        rows.append(dict(name=name, group=group, status=status, detail=detail))

    def check(name, group, ok, detail):
        row(name, group, 'OK' if ok else 'FAIL', detail)

    session, inventory = obs['session'], obs['inventory']
    if inventory is None:
        row('docker', 'evidence', 'UNKNOWN', 'DOCKER_UNAVAILABLE: no container or process evidence')
        return dict(state='UNVERIFIED', rows=rows, failing=_failing(rows),
                    mode=obs.get('mode'), mode_manager_active=obs.get('mode_unit') == 'active')
    if obs.get('face_ai') is not None:
        ai = obs['face_ai']
        row('face_ai', 'extra', ai['status'], ai['detail'])
    ros = inventory.get(CONTAINER)
    ros_id = ros['id'] if ros else None
    running = bool(ros and ros['state'] == 'running')
    processes = obs.get('processes') if running else None
    scanned = not running or processes is not None
    runtime = obs.get('runtime') if running else None
    nodes = (runtime or {}).get('nodes', {})
    managed, unmanaged = split_processes(processes, session, ros_id)
    conflicts = []
    if unmanaged:
        conflicts.append('processes: ' + roles(unmanaged))
    conflicts += ['container ' + name for name in container_conflicts(inventory, session)]
    # hsmibot-robot.service is the launch owner, so an active unit is a conflict only when this session
    # is not the one that started it: an unattended boot service, or a second operator's session.
    owned_unit = session is not None and session.get('launch_owner') == 'systemd'
    if obs.get('systemd') in ('active', 'activating', 'reloading') and not owned_unit:
        conflicts.append('systemd ' + SYSTEMD_UNIT)
    if obs.get('stationary') == 'ACTIVE':
        conflicts.append('robot-stationary session')
    row('session', 'session', 'OK' if session else 'WARN',
        'managed since %s' % session['created_at_utc'] if session else 'NO_MANAGED_SESSION')
    # Who owns the ROS launch, and in which mode it is running. Reported, never inferred as readiness.
    row('launch_owner', 'session', 'OK' if owned_unit else 'WARN',
        '%s (this session) unit=%s' % (SYSTEMD_UNIT, obs.get('systemd')) if owned_unit else
        'NO_OWNED_LAUNCH; unit %s is %s' % (SYSTEMD_UNIT, obs.get('systemd')))
    mode_state = obs.get('mode_unit')
    row('mode', 'session', 'OK' if mode_state == 'active' else 'WARN',
        '%s; Mode Manager %s=%s' % (obs.get('mode') or 'NAVIGATION', MODE_UNIT, mode_state)
        + ('' if mode_state == 'active' else ' (NAVIGATION/MAPPING switching unavailable)'))
    if not scanned:
        row('process_scan', 'evidence', 'UNKNOWN', 'PROCESS_SCAN_FAILED: conflicts and launch unverified')
    if obs.get('systemd') == 'QUERY_FAILED':
        row('systemd', 'evidence', 'UNKNOWN', 'SYSTEMD_STATE_UNAVAILABLE: ' + SYSTEMD_UNIT)
    check('conflicts', 'conflict', not conflicts, '; '.join(conflicts) or 'none')
    check('ros_container', 'core', running,
          'running' if running else 'ROS_CONTAINER_' + (ros['state'].upper() if ros else 'MISSING'))
    if not scanned:
        row('launch', 'core', 'UNKNOWN', 'PROCESS_SCAN_FAILED')
    else:
        alive = launch_alive(session, processes, ros_id)
        check('launch', 'core', alive,
              '%s pid=%d group=%d processes' % (LAUNCH_FILE, session['launch']['pid'], len(managed)) if alive
              else 'LAUNCH_NOT_RUNNING' if session else 'NO_MANAGED_LAUNCH')
    if running and runtime is None and session is not None:
        row('ros_graph', 'evidence', 'UNKNOWN', 'RUNTIME_PROBE_FAILED')
    report = obs.get('gateway') or {}
    gateway_active = report.get('active') == 'True'
    executing = False
    if runtime is not None:
        def once(*names):
            return [name for name in names if nodes.get(name, 0) != 1]
        missing = once('/hsmibot_sllidar')
        scan = _fresh(runtime, '/scan_raw', 1.0)
        check('lidar', 'core', not missing and scan,
              'missing ' + ','.join(missing) if missing else '/scan_raw ' + ('fresh' if scan else 'STALE'))
        missing = once('/hsmibot_rf2o', '/ekf_filter_node')
        odom = _fresh(runtime, '/odom_rf2o', 1.0) and _fresh(runtime, '/odom', 1.0)
        tf_odom = runtime.get('transforms', {}).get('odom>base_footprint') is True
        check('odometry', 'core', not missing and odom and tf_odom,
              'missing ' + ','.join(missing) if missing else 'RF2O/EKF %s, odom->base_footprint %s'
              % ('fresh' if odom else 'STALE', 'present' if tf_odom else 'MISSING'))
        inactive = [name for name in NAV2
                    if runtime.get('lifecycle', {}).get(name) != 'active' or nodes.get('/' + name, 0) != 1]
        check('nav2', 'core', not inactive,
              'not active: ' + ','.join(inactive) if inactive else '%d lifecycle nodes active' % len(NAV2))
        motor = _motor_status(runtime)
        missing = once('/ros_robot_controller', '/minimal_motor_bridge')
        if missing:
            check('motor_chain', 'core', False, 'missing ' + ','.join(missing))
        elif motor is None or not _fresh(runtime, '/full/motor_status', 1.0):
            check('motor_chain', 'core', False, 'MOTOR_STATUS_SILENT')
        elif motor.get('faulted') is not False:
            reason = motor.get('fault_reason')
            check('motor_chain', 'core', False, 'MOTOR_BRIDGE_FAULTED' +
                  (': ' + reason if isinstance(reason, str) and reason else ''))
        elif motor.get('execution') is not None and not gateway_active and report and not report.get('fresh'):
            # The Gateway container is up but its log is unreadable or silent: a log gap is not proof.
            row('motor_chain', 'core', 'UNKNOWN', 'MOTOR_ARMED_GATEWAY_EXECUTION_UNVERIFIED: no fresh Gateway report')
        elif motor.get('execution') is not None and not gateway_active:
            check('motor_chain', 'core', False, 'MOTOR_ARMED_WITHOUT_GATEWAY_EXECUTION')
        else:
            executing = motor.get('execution') is not None
            check('motor_chain', 'core', True, 'RRC Lite watchdog + bridge ' + (
                'ACTIVE: executing a Backend Mission under the Gateway lease' if executing else
                'READY_IDLE; zero output, Gateway execution has no lease yet' if gateway_active else
                'READY_IDLE; zero output, awaiting Backend Mission lease'))
        # Concurrent status probes and DDS participants without node info are not robot nodes.
        duplicates = sorted(name for name, count in nodes.items() if count > 1 and
                            name != '/hsmibot_robot_status' and '_NODE_NAME_UNKNOWN_' not in name)
        forbidden = sorted(name for name in FORBIDDEN_NODES if nodes.get(name))
        problems = (['duplicate ' + ','.join(duplicates)] if duplicates else []) + (
            ['forbidden ' + ','.join(forbidden)] if forbidden else [])
        check('singletons', 'core', not problems, '; '.join(problems) or 'no duplicate or legacy nodes')
        camera = _fresh(runtime, '/aurora/rgb/image_raw', 2.0) and _fresh(runtime, '/aurora/depth/image_raw', 2.0)
        check('camera', 'extra', camera, 'Aurora930 RGB/depth ' + ('fresh' if camera else 'STALE_OR_MISSING'))
        # Liveness, not detections: an empty room produces no person/face/identity and is not degraded.
        problems = ['missing /hsmibot_vision_worker'] if once('/hsmibot_vision_worker') else []
        ownership = runtime.get('ownership') or {}
        for topic, server in VISION:
            short = topic.rsplit('/', 1)[1]
            if (ownership.get(topic) or {}).get('publishers') != ['/hsmibot_vision_worker']:
                problems.append(short + ' has no single worker publisher')
            status = (runtime.get('vision') or {}).get(topic)
            if status in ('FAILED', 'INVALID'):
                problems.append('%s last result %s' % (short, status))
            if scanned and not any(server in ' '.join(r['argv']) for r in managed):
                problems.append(short + ' inference process absent')
        results = sum(((runtime.get('topics') or {}).get(topic) or {}).get('count', 0) for topic, _ in VISION)
        check('vision', 'extra', not problems, '; '.join(problems) or
              'worker and 3 inference processes alive; %d results in window (none needed when no one is present)'
              % results)
        check('effects', 'extra', not once('/robot_agent_effects'), '/robot_agent_effects ' + (
            'running' if not once('/robot_agent_effects') else 'NOT_SINGLE'))
        environment = None
        try:
            environment = json.loads((runtime.get('text') or {}).get('/environment/telemetry', ''))
        except (TypeError, ValueError):
            pass
        monitor_missing = once('/environment_monitor')
        environment_fresh = _fresh(runtime, '/environment/telemetry', 2.0)
        environment_available = isinstance(environment, dict) and environment.get('available') is True
        check('environment', 'extra', not monitor_missing and environment_fresh and environment_available,
              'missing /environment_monitor' if monitor_missing else
              'environment topic STALE_OR_MISSING' if not environment_fresh else
              'Arduino serial unavailable' if not environment_available else
              'single serial monitor; /environment/telemetry fresh and available')
    if session and session.get('media_capture_enabled', False):
        if runtime is None:
            row('media_capture', 'extra', 'UNKNOWN', 'MEDIA_RUNTIME_UNOBSERVED')
        else:
            capture_ok, detail = capture_health(runtime, managed)
            check('media_capture', 'extra', capture_ok, detail)
    if phase == 'full':
        telemetry = inventory.get(TELEMETRY)
        telemetry_report = obs.get('telemetry') or {}
        if telemetry is None or telemetry['state'] != 'running':
            check('telemetry', 'extra', False,
                  'TELEMETRY_CONTAINER_MISSING' if telemetry is None else 'container ' + telemetry['state'])
        elif telemetry_report.get('unavailable'):
            row('telemetry', 'extra', 'UNKNOWN', 'TELEMETRY_LOGS_UNAVAILABLE')
        else:
            connected = telemetry_report.get('connected') == 'True'
            check('telemetry', 'extra', connected,
                  'container running, ' + ('broker connected' if connected else 'NOT_CONNECTED_OR_SILENT'))
        gateway = inventory.get(GATEWAY)
        blocked = (' ' + report['blocked']) if report.get('blocked') else ''
        if gateway is None:
            check('gateway', 'backend', False, 'GATEWAY_CONTAINER_MISSING')
        elif gateway['state'] != 'running':
            check('gateway', 'backend', False, 'container ' + gateway['state'] + blocked)
        elif report.get('unavailable'):
            row('gateway', 'backend', 'UNKNOWN', 'GATEWAY_LOGS_UNAVAILABLE')
        elif not report.get('fresh'):
            check('gateway', 'backend', False, 'GATEWAY_NOT_REPORTING' + blocked)
        else:
            check('gateway', 'backend', report['mqtt_ready'] == 'True',
                  'MQTT connected' if report['mqtt_ready'] == 'True' else 'MQTT_NOT_CONNECTED')
        # Exact Gateway LocalizationState.status() tokens, fresh, plus the Gateway's own ready() and map TF.
        text = (runtime or {}).get('text', {}).get('/full/localization_status')
        status = text if isinstance(text, str) and text else 'NO_LOCALIZATION_STATUS'
        tokens = status.split()
        start = tokens[0] if tokens else 'START_CONFIG_STATUS_MISSING'
        check('start_config', 'motion', start == 'START_POSE_CONFIGURED', start)
        missing = [name for name, ok in (
            ('status ' + status, status.split() == LOCALIZATION_READY),
            ('status stale', _fresh(runtime, '/full/localization_status', 3.0)),
            ('Gateway localization_ready=%s' % report.get('localization_ready'),
             report.get('localization_ready') == 'True'),
            ('map->base_footprint MISSING', (runtime or {}).get('transforms', {}).get('map>base_footprint') is True))
            if not ok]
        check('localization', 'motion', not missing, '; '.join(missing) or status)
        motor = _motor_status(runtime) or {}
        foreign = ownership_problems((runtime or {}).get('ownership'))
        gate = (report.get('graph_ready') == 'True' and report.get('faulted') == 'False' and
                motor.get('graph_ready') is True and not foreign)
        bridge_reason = motor.get('fault_reason') or motor.get('readiness_reason')
        check('motion_gate', 'motion', gate,
              'Gateway graph_ready=%s faulted=%s; bridge graph_ready=%s%s%s' % (
            report.get('graph_ready'), report.get('faulted'), motor.get('graph_ready'),
            '; bridge reason: ' + bridge_reason if isinstance(bridge_reason, str) and bridge_reason else '',
            '; endpoint mismatch: ' + ', '.join(foreign) if foreign else '; exact endpoint ownership'))
    failing = _failing(rows)
    unknown = [r['name'] for r in rows if r['status'] == 'UNKNOWN']
    statuses = {r['name']: r['status'] for r in rows}
    navigation_subsystem = bool(
        not conflicts and session is not None and runtime is not None and
        all(statuses.get(name) == 'OK' for name in SUBSYSTEM_ROWS) and
        not any(r['status'] == 'UNKNOWN' and r['group'] in ('core', 'evidence') for r in rows) and
        (runtime.get('transforms') or {}).get('map>base_footprint') is True)
    if conflicts:
        state = 'CONFLICT'
    elif session is None and not unknown:
        # Nothing runs: component rows would only list expected absences.
        rows = [r for r in rows if r['group'] in ('session', 'conflict') or r['name'] == 'face_ai']
        next(r for r in rows if r['name'] == 'session')['detail'] += '; ROS container ' + (ros['state'] if ros else 'missing')
        return dict(state='STOPPED', rows=rows, failing=failing,
                    mode=obs.get('mode'), mode_manager_active=obs.get('mode_unit') == 'active')
    elif session is None:
        state = 'UNVERIFIED'
    elif failing['core']:
        state = 'FAILED'
    elif unknown:
        state = 'UNVERIFIED'
    elif failing['extra']:
        state = 'DEGRADED'
    elif phase == 'local' or failing['backend']:
        state = 'LOCAL_READY'
    elif failing['motion']:
        state = 'MOTION_BLOCKED'
    elif executing or gateway_active:
        state = 'EXECUTING'
    else:
        state = 'WAITING_BACKEND'
    return dict(state=state, rows=rows, failing=failing, navigation_subsystem_ready=navigation_subsystem,
                mode=obs.get('mode'), mode_manager_active=obs.get('mode_unit') == 'active')


class FullSession:
    """All external effects pass through run(argv, timeout, stdin); tests substitute a fake host."""

    def __init__(self, run=_run, state_dir=STATE_DIR, effects_env=EFFECTS_ENV, repo=REPO,
                 clock=time.monotonic, sleep=time.sleep, out=None, face_ai_config=face_ai.CONFIG,
                 registered_map=None, mode_dir=MODE_DIR):
        self.run = run
        # Host-side hash verification of active-map.json (read-only); tests substitute a fixed report.
        self.registered_map = registered_map or (lambda: active_map.inspect(self.repo))
        self.active_map = None
        self.approved = False
        self.start_pose_state = None
        self.state_dir = Path(state_dir)
        self.session_file = self.state_dir / 'session.json'
        # Read by hsmibot-robot.service; its absence is what stops the unit starting unattended.
        self.launch_env = self.state_dir / SESSION_ENV_NAME
        self.mode_dir = Path(mode_dir)
        self.effects_env_path = Path(effects_env)
        self.media_capture_enabled = False
        self.media_capture_storage = None
        self.face_ai_config_path = Path(face_ai_config)
        self.face_ai_config = None
        self.repo = Path(repo)
        self.clock = clock
        self.sleep = sleep
        self.out = out if out is not None else sys.stdout

    def say(self, text):
        print(text, file=self.out, flush=True)

    # ---- host observations -------------------------------------------------------------------------
    def docker(self, *args, timeout=20, stdin=None):
        return self.run(('docker',) + args, timeout, stdin)

    def inventory(self):
        code, out, _ = self.docker('ps', '-a', '--no-trunc', '--format', '{{.ID}}\t{{.Names}}\t{{.State}}')
        if code != 0:
            raise Refused('DOCKER_UNAVAILABLE')
        found = {}
        for line in out.splitlines():
            parts = line.split('\t')
            if len(parts) == 3:
                found[parts[1]] = dict(id=parts[0], state=parts[2])
        return found

    def probe(self, mode, *args, ros=True, timeout=60):
        if ros:
            argv = ['exec', '-i', '-u', 'ubuntu', '-w', WS]
            for item in DDS_ENV:
                argv += ['-e', item]
            if mode == 'preflight':
                env = self.effects_env()
                if env:
                    argv += ['--env-file', env]
            argv += [CONTAINER, 'bash', '-c',
                     'set +u; ' + SOURCE_ROS + ' && exec python3 -B - ' + ' '.join((mode,) + args)]
        else:
            argv = ['exec', '-i', '-u', 'ubuntu', CONTAINER, 'python3', '-B', '-', mode]
        code, out, _ = self.docker(*argv, timeout=timeout, stdin=PROBE.read_bytes())
        lines = [line for line in out.splitlines() if line.strip()]
        if code != 0 or not lines:
            return None
        try:
            value = json.loads(lines[-1])
        except ValueError:
            return None
        return value if isinstance(value, dict) else None

    def processes(self):
        value = self.probe('processes', ros=False, timeout=20)
        return value.get('processes') if value else None

    def systemd(self, unit=SYSTEMD_UNIT):
        code, out, _ = self.run(('systemctl', 'is-active', unit), 10, None)
        if code == 127:
            return None  # No systemd on this host: the unit cannot exist.
        return 'QUERY_FAILED' if code == 124 or not out.strip() else out.strip()

    def systemctl(self, verb, unit, timeout=200):
        """start/stop one owned unit. `systemctl stop` is an explicit stop, so Restart=always does not
        relaunch after it; only an exit the operator did not ask for (a mode switch) is restarted."""
        code, _, err = self.run(('systemctl', verb, unit), timeout, None)
        return code, (err or '').strip()

    def mode_resettable(self):
        """Whether the mode file could be rewritten, without writing anything yet."""
        directory, path = self.mode_dir, self.mode_dir / 'mode'
        if not os.access(directory, os.W_OK | os.X_OK):
            return False
        return not path.exists() or (path.is_file() and not path.is_symlink() and os.access(path, os.W_OK))

    def reset_mode(self):
        """Start this session in NAVIGATION, whatever a previous mapping session left recorded.

        Only the mode file is touched. status.json, restarts.json, processed.json, requests/ and
        pending-maps/ belong to the Mode Manager: a map saved but not yet installed, or a request not yet
        executed, must survive a robot-down, a reboot and this reset.
        """
        if self.mode() == 'NAVIGATION':
            return
        path = self.mode_dir / 'mode'
        self.say('MODE_RESET: %s recorded MAPPING; this session starts in NAVIGATION' % path)
        temp = self.mode_dir / 'mode.robot-up.tmp'
        try:
            descriptor = os.open(temp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
            with os.fdopen(descriptor, 'wb') as handle:
                handle.write(b'NAVIGATION\n')
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temp, path)
        except OSError as error:
            try:
                os.unlink(temp)
            except OSError:
                pass
            raise Failed('MODE_RESET_FAILED: %s (%s)' % (path, type(error).__name__))

    def unit_launch_pid(self):
        """The launch pid hsmibot-robot.service's own ExecStart recorded, or None.

        Its wrapper writes `$$` into /tmp/hsmibot-full-launch.pid immediately before it execs
        ros2 launch, and its ExecStop removes the file, so while the unit is up this file is the
        unit's own claim about which process it started. Anything unreadable, non-numeric or out of
        range returns None, which makes adoption fail closed.
        """
        code, out, _ = self.docker('exec', CONTAINER, 'cat', LAUNCH_PID, timeout=15)
        if code != 0:
            return None
        text = (out or '').strip()
        if not text.isdigit():
            return None
        value = int(text)
        return value if 0 < value < 2 ** 31 else None

    def reconcile_launch(self, session, processes):
        """Adopt the launch the owning unit relaunched after a Mode Manager mode switch.

        A switch stops the launch and systemd starts it again, so the new one has a new pid while the
        session record still names the old. Without this the session's own runtime would read as an
        unmanaged conflict and robot-down would refuse to stop it.

        Adoption must *prove* the process belongs to this session's unit, not merely be consistent
        with it: a launch started by hand inside the container would otherwise be adopted, and then
        signalled, whenever it happened to be the only one while the unit was up. The proof is the
        unit's own PID file; everything else here narrows what may be considered at all:

        - this session started the unit (`launch_owner`), and the unit is up now;
        - exactly one launch leads its own process group, so two launches stay an unresolved conflict;
        - the candidate's pid differs from the recorded one, so pid reuse is never adopted;
        - the candidate is the pid the unit recorded for the launch it started.

        If that pid cannot be read, nothing is adopted: an unproven launch is left to be reported as a
        conflict rather than signalled.
        """
        if session is None or session.get('launch_owner') != 'systemd' or processes is None:
            return
        if self.systemd() not in ('active', 'activating', 'reloading'):
            return
        recorded = session.get('launch')
        if recorded and any(row['pid'] == recorded['pid'] and row['ticks'] == recorded['ticks']
                            for row in processes):
            return  # the recorded launch is still the live one
        leaders = [row for row in processes
                   if process_role(row['argv']) in LAUNCH_ROLES and row['pid'] == row['pgid'] == row['sid']]
        if len(leaders) != 1:
            return
        if recorded is not None:
            # A relaunch is a new process: systemd started it, so it has a different pid. The same pid
            # with a different start time is pid reuse, which must never be adopted or signalled.
            if leaders[0]['pid'] == recorded['pid'] or leaders[0]['ticks'] < recorded['ticks']:
                return
        if self.unit_launch_pid() != leaders[0]['pid']:
            return  # not the process the unit started, or no proof at all: fail closed
        session['launch'] = dict(pid=leaders[0]['pid'], ticks=leaders[0]['ticks'])
        self.save(session)

    def mode(self):
        """The mode the launch is running, by the same rule hsmibot-launch.sh uses.

        A missing, unreadable, symlinked or unexpected mode file is NAVIGATION, never a guess."""
        path = self.mode_dir / 'mode'
        try:
            if path.is_symlink() or not path.is_file():
                return 'NAVIGATION'
            text = path.read_text(errors='replace')[:16].strip()
        except OSError:
            return 'NAVIGATION'
        return text if text in MODES else 'NAVIGATION'

    def stationary(self):
        from robot_ops import stationary_runtime
        if not stationary_runtime.STATE.exists():
            return None
        return 'ACTIVE' if stationary_runtime.matches_owner(stationary_runtime.owner()) else 'STALE'

    def mount_source(self, container, destination):
        mounts = self.mounts(container)
        if mounts is None:
            return None
        sources = [m.get('Source') for m in mounts if m.get('Destination') == destination]
        return sources[0] if len(sources) == 1 else None

    def mounts(self, container):
        code, out, _ = self.docker('inspect', '-f', '{{json .Mounts}}', container)
        try:
            mounts = json.loads(out) if code == 0 else []
        except ValueError:
            return None
        return mounts if isinstance(mounts, list) and all(isinstance(m, dict) for m in mounts) else None

    def gateway_mount_problems(self):
        """Require the Gateway to read START/map/code from the ROS container's exact checkout."""
        ros_source = self.mount_source(CONTAINER, WS)
        mounts = self.mounts(GATEWAY)
        if not ros_source or mounts is None:
            return ['GATEWAY_MOUNTS_UNVERIFIED']
        by_destination = {}
        for mount in mounts:
            destination = mount.get('Destination')
            if isinstance(destination, str):
                by_destination.setdefault(destination, []).append(mount)
        expected_sources = {
            '/opt/full-src/robot_mqtt_gateway': ros_source.rstrip('/') + '/src/robot_mqtt_gateway',
            '/opt/full-src/robot_agent': ros_source.rstrip('/') + '/src/robot_agent',
            WS + '/src/navigation/config': ros_source.rstrip('/') + '/src/navigation/config',
            WS + '/src/slam/maps': ros_source.rstrip('/') + '/src/slam/maps',
        }
        problems = []
        for destination, source in expected_sources.items():
            found = by_destination.get(destination, [])
            if len(found) != 1 or found[0].get('Source') != source or found[0].get('RW') is not False:
                problems.append('GATEWAY_MOUNT_MISMATCH: %s' % destination)
        for destination in ('/run/mqtt/gateway.full.json', '/run/mqtt/robot-password',
                            '/run/mqtt/fastdds-udp-only.xml', '/run/mqtt/broker-ca.pem'):
            found = by_destination.get(destination, [])
            if len(found) != 1 or found[0].get('RW') is not False:
                problems.append('GATEWAY_MOUNT_MISSING_OR_WRITABLE: %s' % destination)
        journal = by_destination.get('/var/lib/hsmibot-mqtt', [])
        if len(journal) != 1 or journal[0].get('RW') is not True:
            problems.append('GATEWAY_JOURNAL_MOUNT_MISSING_OR_READ_ONLY')
        return problems

    def logs(self, container, since):
        """Fail closed when Docker's --since silently omits recent, existing log entries.

        Docker 29 on the Pi has returned an empty --since result even while --tail
        showed fresh lines. The fallback only trusts timestamped lines from the
        *current* container start, within the requested recency window.
        """
        code, out, err = self.docker('logs', '--since', since, container, timeout=15)
        if code != 0:
            return None
        if out.strip() or err.strip():
            return out + '\n' + err

        if not re.fullmatch(r'[1-9][0-9]*s', since):
            return None
        window = int(since[:-1])
        code, out, err = self.docker('logs', '--timestamps', '--tail', '200', container, timeout=15)
        if code != 0:
            return None
        code, started, _ = self.docker('inspect', '-f', '{{.State.StartedAt}}', container, timeout=15)
        if code != 0:
            return None
        start = _docker_time(started)
        if start is None:
            return None
        now = datetime.now(timezone.utc)
        if (start - now).total_seconds() > 2:
            return None
        fresh = []
        for line in (out + '\n' + err).splitlines():
            stamp, sep, message = line.partition(' ')
            if not sep:
                continue
            when = _docker_time(stamp)
            if when is None:
                continue
            age = (now - when).total_seconds()
            if -2 <= age <= window and when >= start:
                fresh.append(message)
        return '\n'.join(fresh)

    def gateway_report(self):
        text = self.logs(GATEWAY, '20s')
        if text is None:
            return dict(fresh=False, blocked=None, unavailable=True)
        found = REPORT.findall(text)
        blocked = BLOCKED.findall(text)
        report = dict(fresh=bool(found), blocked=blocked[-1] if blocked else None)
        if found:
            report.update(zip(('graph_ready', 'mqtt_ready', 'active', 'faulted', 'localization_ready'), found[-1]))
        return report

    def telemetry_report(self):
        text = self.logs(TELEMETRY, '30s')
        if text is None:
            return dict(unavailable=True)
        found = TELEMETRY_LINE.findall(text)
        return dict(connected=found[-1]) if found else {}

    def effects_env(self):
        """Optional private env for media upload/live stream; Docker reads it, this CLI never does."""
        try:
            info = os.lstat(self.effects_env_path)
        except FileNotFoundError:
            return None
        if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o077 or not os.access(self.effects_env_path, os.R_OK):
            raise Refused('EFFECTS_ENV_MUST_BE_PRIVATE_REGULAR_READABLE_FILE')
        return str(self.effects_env_path)

    def observe(self, session, phase='full'):
        try:
            inventory = self.inventory()
        except Refused:
            return dict(session=session, inventory=None)
        ros = inventory.get(CONTAINER)
        running = bool(ros and ros['state'] == 'running')
        processes = self.processes() if running else None
        # A Mode Manager switch relaunches the owned launch under a new pid; adopt it before judging,
        # or this session's own runtime would look unmanaged.
        self.reconcile_launch(session, processes)
        # No ROS graph participant is created when nothing robot-related runs.
        sample = running and (session is not None or (
            processes is not None and bool(split_processes(processes, None, None)[1])))
        obs = dict(session=session, inventory=inventory, systemd=self.systemd(), stationary=self.stationary(),
                   mode_unit=self.systemd(MODE_UNIT), mode=self.mode(), processes=processes,
                   runtime=self.probe('runtime', str(PROBE_WINDOW), timeout=60) if sample else None)
        obs['face_ai'] = self.ai_status(session, inventory)
        if phase == 'full':
            gateway, telemetry = inventory.get(GATEWAY), inventory.get(TELEMETRY)
            gateway_up = bool(gateway and gateway['state'] in ('running', 'restarting'))
            obs['gateway'] = self.gateway_report() if gateway_up else None
            obs['telemetry'] = self.telemetry_report() if telemetry and telemetry['state'] == 'running' else None
        return obs

    # ---- session record ----------------------------------------------------------------------------
    def check_state_dir(self, create=False):
        if self.state_dir.is_symlink():
            raise Refused('UNSAFE_STATE_DIRECTORY')
        if create:
            self.state_dir.mkdir(mode=0o700, exist_ok=True)
        if self.state_dir.exists():
            info = self.state_dir.stat()
            if info.st_uid != os.getuid() or info.st_mode & 0o077:
                raise Refused('UNSAFE_STATE_DIRECTORY')

    def load(self):
        self.check_state_dir()
        try:
            value = json.loads(self.session_file.read_text())
        except FileNotFoundError:
            return None
        except (OSError, ValueError):
            raise Refused('SESSION_RECORD_INVALID') from None
        try:
            launch = value['launch']
            valid = (value['schema_version'] == '1.0' and value['profile'] == 'full' and
                     isinstance(value['created_at_utc'], str) and
                     isinstance(value['ros_container']['id'], str) and
                     type(value['ros_container']['started_by_session']) is bool and
                     type(value['launch_requested']) is bool and
                     type(value.get('media_capture_enabled', False)) is bool and
                     (launch is None or (type(launch['pid']) is int and type(launch['ticks']) is int)) and
                     all(isinstance(k, str) and isinstance(v, str) for k, v in value['containers'].items()))
        except (KeyError, TypeError, AttributeError):
            valid = False
        if not valid:
            raise Refused('SESSION_RECORD_INVALID')
        if value.get('face_ai') is not None:
            try:
                ai = value['face_ai']
                face_ai.validate(ai['config'])
                if (not isinstance(ai['id'], str) or not re.fullmatch('[0-9a-f]{64}', ai['id'])
                        or type(ai['started_by_session']) is not bool):
                    raise ValueError()
            except (KeyError, TypeError, ValueError):
                raise Refused('SESSION_RECORD_INVALID') from None
        return value

    def save(self, session):
        temporary = self.state_dir / ('session.%d.tmp' % os.getpid())
        with temporary.open('w') as handle:
            json.dump(session, handle, sort_keys=True)
            handle.flush()
            os.fsync(handle.fileno())
        temporary.replace(self.session_file)

    def locked(self):
        self.check_state_dir(create=True)
        handle = (self.state_dir / 'session.lock').open('a+')
        try:
            fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            handle.close()
            raise Refused('ANOTHER_ROBOT_UP_OR_DOWN_RUNNING') from None
        return handle

    # ---- preflight ---------------------------------------------------------------------------------
    def preflight(self, inventory):
        """Read-only checks; returns (blockers, notes, ros_running)."""
        blockers, notes = [], []
        try:
            self.face_ai_config = face_ai.load(self.face_ai_config_path)
            if self.face_ai_config:
                face_ai.preflight(self.face_ai_config, inventory, self.run)
                notes.append('local AI enabled: existing SCRFD 10G + ArcFace R100 container')
        except Exception:
            blockers.append('FACE_AI_PREFLIGHT_FAILED (inspect private config, SSD, model bind and container)')
        try:
            report = self.registered_map()
        except Exception:
            report = dict(status='BLOCKED', code='MAP_CONFIG_MISSING_OR_INVALID')
        if report.get('status') == 'REGISTERED' and active_map.NAME_RE.fullmatch(str(report.get('map_name'))):
            self.active_map = dict(map_name=report['map_name'], image_sha256=report['image_sha256'])
            notes.append('active map: %s (image sha256 %s, hash-verified registration)'
                         % (report['map_name'], report['image_sha256']))
        else:
            # Never an arbitrary or unregistered path: only the registry the launch itself verifies.
            self.active_map = None
            blockers.append('ACTIVE_MAP_NOT_VERIFIED: %s (register a map with ./scripts/robot-map or Apply Map)'
                            % report.get('code', 'UNKNOWN'))
        ros = inventory.get(CONTAINER)
        if ros is None:
            blockers.append('ROS_CONTAINER_MISSING')
        elif ros['state'] not in ('running', 'exited', 'created'):
            blockers.append('ROS_CONTAINER_' + ros['state'].upper())
        if GATEWAY not in inventory:
            blockers.append('GATEWAY_CONTAINER_MISSING: create it once with ops/bringup/hsmibot-containers.sh create')
        if TELEMETRY not in inventory:
            blockers.append('TELEMETRY_CONTAINER_MISSING: create it once with '
                            'ops/bringup/hsmibot-containers.sh create')
        for name in container_conflicts(inventory, None):
            # Gateway/telemetry use restart unless-stopped: after a reboot Docker restarts them unmanaged.
            blockers.append('UNMANAGED_CONTAINER_RUNNING: %s (if Docker restarted it after a reboot: docker stop %s)'
                            % (name, name))
        if self.systemd() in ('active', 'activating', 'reloading'):
            blockers.append('SYSTEMD_FULL_SERVICE_ACTIVE: ' + SYSTEMD_UNIT)
        # The Mode Manager can stop the launch at any moment to switch mode. robot-up is what starts it,
        # so one already running belongs to nobody and would race this bring-up.
        if self.systemd(MODE_UNIT) in ('active', 'activating', 'reloading'):
            blockers.append('MODE_MANAGER_ACTIVE_WITHOUT_SESSION: %s (stop it with its own owner, or '
                            './scripts/robot-down if a previous session left it)' % MODE_UNIT)
        # A new session is a NAVIGATION session: readiness waits for Nav2, which the MAPPING launch does
        # not start. The reset itself happens after preflight passes, so a refusal changes nothing; here
        # we only prove it will be possible.
        if self.mode() != 'NAVIGATION' and not self.mode_resettable():
            blockers.append('MODE_RESET_FAILED: %s records MAPPING and cannot be reset to NAVIGATION; '
                            'readiness would wait for Nav2 the MAPPING launch never starts'
                            % (self.mode_dir / 'mode'))
        stationary = self.stationary()
        if stationary == 'ACTIVE':
            blockers.append('ROBOT_STATIONARY_SESSION_ACTIVE: ./scripts/robot-stationary down')
        elif stationary == 'STALE':
            notes.append('STALE_ROBOT_STATIONARY_RECORD (no live owner)')
        try:
            env = self.effects_env()
            notes.append('effects env: ' + (env or 'absent (CAPTURE_MEDIA upload and live stream off)'))
        except Refused as exc:
            blockers.append(str(exc))
        if ros is not None and GATEWAY in inventory:
            blockers += self.gateway_mount_problems()
        running = bool(ros and ros['state'] == 'running')
        if running:
            blockers += self.container_preflight()
        elif ros is not None:
            notes.append('in-container checks run after the stopped ROS container is started')
        return blockers, notes, running

    def container_preflight(self):
        blockers = []
        processes = self.processes()
        if processes is None:
            return ['PROCESS_SCAN_FAILED']
        _, unmanaged = split_processes(processes, None, None)
        if unmanaged:
            blockers.append('UNMANAGED_RUNTIME_IN_ROS_CONTAINER: ' + roles(unmanaged))
        if self.active_map is None:
            return blockers + ['ACTIVE_MAP_NOT_VERIFIED']
        try:
            result = self.probe('preflight', self.active_map['map_name'], timeout=60)
        except Refused as exc:
            return blockers + [str(exc)]
        checks = result.get('checks') if result else None
        if not isinstance(checks, list) or not all(
                isinstance(c, dict) and set(c) == {'code', 'ok', 'detail'} and isinstance(c['code'], str) and
                type(c['ok']) is bool and isinstance(c['detail'], str) for c in checks):
            return blockers + ['IN_CONTAINER_PREFLIGHT_INVALID: missing or malformed result']
        codes = [c['code'] for c in checks]
        problems = [label + ' ' + ','.join(items) for label, items in (
            ('missing', [code for code in PREFLIGHT_CHECKS if code not in codes]),
            ('duplicate', sorted({code for code in codes if codes.count(code) > 1})),
            ('unexpected', sorted(set(codes) - set(PREFLIGHT_CHECKS)))) if items]
        if problems:
            blockers.append('IN_CONTAINER_PREFLIGHT_INCOMPLETE: ' + '; '.join(problems))
        enabled = result.get('media_capture_enabled')
        if type(enabled) is not bool:
            blockers.append('IN_CONTAINER_PREFLIGHT_INVALID: capture enable flag missing/invalid')
        else:
            self.media_capture_enabled = enabled
            self.media_capture_storage = result.get('media_capture_storage') if enabled else None
            if enabled:
                blockers += self.capture_mount_problems(self.media_capture_storage)
        blockers += ['%s: %s' % (c['code'], c['detail']) for c in checks if not c['ok']]
        self.start_pose_state = result.get('start_pose_state')
        if self.start_pose_state != 'START_POSE_CONFIGURED':
            if self.approved:
                # The attended approval asserts the robot stands at the measured START of the active map.
                blockers.append('APPROVE_LIVE_REQUIRES_START: %s on %s; start without --approve-live, set the '
                                'initial pose with Save as START, then rerun --approve-live'
                                % (self.start_pose_state or 'START_POSE_STATE_UNKNOWN', self.active_map['map_name']))
            elif self.start_pose_state == 'START_POSE_UNCONFIGURED':
                self.say('  note: START_POSE_UNCONFIGURED on %s: subsystems may start, motion stays blocked until '
                         'an initial pose is saved as START and localization is confirmed'
                         % self.active_map['map_name'])
        return blockers

    def capture_mount_problems(self, storage):
        return capture_host_mount(self.mounts(CONTAINER), storage)

    # ---- robot-up ----------------------------------------------------------------------------------
    def up(self, approved, timeout):
        lock = self.locked()
        try:
            if self.load() is not None:
                raise Refused('MANAGED_SESSION_EXISTS: run ./scripts/robot-status or ./scripts/robot-down first')
            inventory = self.inventory()
            self.approved = approved
            blockers, notes, running = self.preflight(inventory)
            for note in notes:
                self.say('  note: ' + note)
            for blocker in blockers:
                self.say('  blocker: ' + blocker)
            if blockers:
                raise Refused('PREFLIGHT_FAILED; nothing started')
            self.say('PREFLIGHT_PASS: registered map %s, %s, footprint 0.30x0.25, RF2O Robust, Humble Collision Monitor'
                     % (self.active_map['map_name'], self.start_pose_state) if running else
                     'PREFLIGHT_PASS (host); container checks follow its start')
            if not approved:
                self.say('Starting without --approve-live: the measured START is NOT asserted, so navigation '
                         'stays blocked. Rerun robot-down then ./scripts/robot-up --approve-live when the '
                         'robot is physically at the measured START.')
            session = dict(schema_version='1.0', profile='full', created_at_utc=_utc_now(),
                           ros_container=dict(id=inventory[CONTAINER]['id'], started_by_session=not running),
                           launch_requested=False, launch=None, containers={})
            session['media_capture_enabled'] = self.media_capture_enabled
            session['media_capture_storage'] = self.media_capture_storage
            session['active_map'] = self.active_map
            if self.face_ai_config:
                item = inventory[self.face_ai_config['container']]
                session['face_ai'] = dict(config=self.face_ai_config, id=item['id'],
                                          started_by_session=item['state'] != 'running')
            self.save(session)
            return self._start(session, inventory, running, timeout, approved)
        finally:
            lock.close()

    def _start(self, session, inventory, running, timeout, approved=False):
        def interrupted(_signum, _frame):
            raise Failed('OPERATOR_INTERRUPTED')
        previous = {sig: signal.signal(sig, interrupted) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        try:
            self._start_ai(session)
            if not running:
                self.say('STARTING ROS container via start_hsmibot.sh (device aliases)')
                code, _, _ = self.run((str(self.repo / 'start_hsmibot.sh'),), 90, None)
                current = self.inventory().get(CONTAINER)
                if (code != 0 or not current or current['state'] != 'running' or
                        current['id'] != session['ros_container']['id']):
                    raise Failed('ROS_CONTAINER_START_FAILED')
                blockers = self.container_preflight()
                if blockers:
                    for blocker in blockers:
                        self.say('  blocker: ' + blocker)
                    raise Failed('IN_CONTAINER_PREFLIGHT_FAILED')
                session['media_capture_enabled'] = self.media_capture_enabled
                session['media_capture_storage'] = self.media_capture_storage
                self.save(session)
            # Before the unit starts: it reads the mode file to pick its launch file.
            self.reset_mode()
            self._start_launch(session)
            local = self._wait_local(session, self.clock() + timeout)
            self._start_mode_manager(session)
            self._start_containers(session)
            # Subsystems may run unattended; asserting the physical START may not.
            if approved:
                self._confirm_approved_localization(session)
            else:
                self.say('LOCALIZATION_NOT_ASSERTED: started without --approve-live; navigation remains blocked')
            final = self._wait_backend(session)
            if session.get('face_ai') and any(r['name'] == 'face_ai' and r['status'] != 'OK' for r in final['rows']):
                raise Failed('FACE_AI_LOST_DURING_STARTUP')
            if final['state'] == 'CONFLICT':
                raise Failed('CONFLICT_DURING_STARTUP: ' + next(
                    r['detail'] for r in final['rows'] if r['name'] == 'conflicts'))
            if final['state'] == 'FAILED':
                raise Failed('CORE_FAILED_AFTER_GATEWAY_START: ' + ', '.join(final['failing']['core']))
            # Backend not (yet) connected stays LOCAL_READY; an unverifiable ROS core does not.
            if core_unverified(final):
                raise Failed('CORE_UNVERIFIED_AFTER_GATEWAY_START: ' + ', '.join(core_unverified(final)))
        except Exception as exc:
            for sig in previous:
                signal.signal(sig, signal.SIG_IGN)
            code = str(exc) if isinstance(exc, (Failed, Refused)) else 'INTERNAL_ERROR ' + type(exc).__name__
            self.say('ROBOT_UP_FAILED: %s; rolling back only what this session started' % code)
            if self.stop_session(session):
                self.session_file.unlink()
                self.say('ROLLBACK_COMPLETE')
            else:
                self.say('ROLLBACK_INCOMPLETE: session record kept; inspect, then ./scripts/robot-down')
            return 3
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
        self.render(final)
        if local['state'] == 'DEGRADED':
            self.say('note: FULL capability missing at startup; navigation core is running')
        return {'WAITING_BACKEND': 0, 'MOTION_BLOCKED': 0, 'EXECUTING': 0}.get(final['state'], 1)

    def write_launch_env(self, session):
        """The capabilities this session froze, for hsmibot-robot.service to launch with.

        The unit refuses to start without this file, so it doubles as the session marker that keeps a
        reboot, or a stray `systemctl start`, from bringing the robot up unattended. It lives in the
        session's own /tmp directory, which a reboot clears."""
        lines = ['# Written by robot-up; read by ops/bringup/hsmibot-launch.sh. Values only, never a command.',
                 'HSMIBOT_CAPTURE_ENABLED=' + ('true' if session.get('media_capture_enabled') else 'false')]
        if session.get('media_capture_enabled'):
            storage = session['media_capture_storage']
            # The exact container paths whose host bind was validated, despite later env-file edits.
            lines += ['HSMIBOT_CAPTURE_ROOT=' + storage['root'],
                      'HSMIBOT_CAPTURE_SSD_MOUNT=' + storage['ssd_mount'],
                      'HSMIBOT_CAPTURE_HOST_FS_UUID=' + storage.get('host_fs_uuid', '')]
        env = self.effects_env()
        if env:
            lines.append('HSMIBOT_EFFECTS_ENV=' + env)
        raw = ('\n'.join(lines) + '\n').encode()
        temp = self.launch_env.parent / (SESSION_ENV_NAME + '.tmp')
        descriptor = os.open(temp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(descriptor, 'wb') as handle:
            handle.write(raw)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temp, self.launch_env)

    def _start_launch(self, session):
        # Recorded before the unit is asked to start, so a crash in between still leaves a session
        # record that robot-down acts on rather than an orphaned service nobody owns.
        session['launch_requested'] = True
        session['launch_owner'] = 'systemd'
        self.save(session)
        self.write_launch_env(session)
        self.say('STARTING %s via %s (log inside container: %s)' % (LAUNCH_FILE, SYSTEMD_UNIT, LAUNCH_LOG))
        code, err = self.systemctl('start', SYSTEMD_UNIT)
        if code != 0:
            # StartLimitBurst=5 per 600 s covers this start plus the Mode Manager's switches, so a tight
            # robot-down/robot-up loop can exhaust it. Name the remedy instead of leaving "repeated too
            # quickly" to be decoded; it only clears the counter and starts nothing.
            raise Failed('LAUNCH_START_FAILED: %s %s (if the start limit is exhausted: '
                         'systemctl reset-failed %s, then retry)'
                         % (SYSTEMD_UNIT, err or 'systemctl start failed', SYSTEMD_UNIT))
        deadline = self.clock() + 20
        while self.clock() < deadline:
            # Identity needs the exec'd ros2 launch itself; a failed scan is simply retried.
            launches = [row for row in self._launch_processes() or ()
                        if process_role(row['argv']) in LAUNCH_ROLES]
            if len(launches) > 1:
                raise Failed('DUPLICATE_FULL_LAUNCH')
            if launches:
                # Recorded first, so rollback can stop it even when it does not lead its own group.
                session['launch'] = dict(pid=launches[0]['pid'], ticks=launches[0]['ticks'])
                self.save(session)
                if not launches[0]['pid'] == launches[0]['pgid'] == launches[0]['sid']:
                    raise Failed('LAUNCH_NOT_ISOLATED_IN_OWN_PROCESS_GROUP')
                return
            self.sleep(1)
        raise Failed('LAUNCH_IDENTITY_UNVERIFIED')

    def _launch_processes(self):
        """The launch of either mode, also as its setsid/bash wrapper before exec; None when the scan failed.

        Preflight proved no launch existed, so any one seen after the start is this session's. Both mode
        launch files count: after a Mode Manager switch the owned process is the MAPPING one."""
        processes = self.processes()
        if processes is None:
            return None
        return [row for row in processes
                if process_role(row['argv']) in LAUNCH_ROLES or LAUNCH_WRAPPER_MARK in ' '.join(row['argv'])]

    def _wait_local(self, session, deadline):
        while True:
            obs = self.observe(session, phase='local')
            result = evaluate(obs, phase='local')
            names = {r['name']: r for r in result['rows']}
            if names.get('conflicts', {}).get('status') == 'FAIL':
                raise Failed('CONFLICT_DURING_STARTUP: ' + names['conflicts']['detail'])
            # UNKNOWN (failed scan) is not an exit; it simply is not ready yet.
            if names.get('launch', {}).get('status') == 'FAIL':
                raise Failed('LAUNCH_EXITED')
            if names.get('singletons', {}).get('status') == 'FAIL':
                raise Failed('SINGLETON_VIOLATION: ' + names['singletons']['detail'])
            if result['state'] == 'LOCAL_READY':
                self.say('LOCAL_READY: sensors, Nav2, RRC Lite watchdog, READY_IDLE bridge, camera, vision, effects')
                return result
            if self.clock() >= deadline:
                if result['state'] == 'DEGRADED':
                    self.say('DEGRADED at timeout: ' + ', '.join(result['failing']['extra']))
                    return result
                raise Failed('LOCAL_READINESS_TIMEOUT: ' + ', '.join(
                    '%s(%s)' % (r['name'], r['detail']) for r in result['rows']
                    if r['group'] in ('core', 'evidence') and r['status'] in ('FAIL', 'UNKNOWN')))
            self.say('  waiting: ' + ', '.join(result['failing']['core'] + result['failing']['extra']))
            self.sleep(POLL_SECONDS)

    def unit_stopped(self, unit):
        """True only when this unit is *proven* not to be running.

        A timed-out or unreadable query, a transitional state, or anything unexpected is not proof, so
        cleanup reports CLEANUP_INCOMPLETE and keeps the session record instead of claiming STOPPED."""
        state = self.systemd(unit)
        if state is None:
            return True  # no systemd on this host: the unit cannot be running
        return state in STOPPED_UNIT_STATES

    def _stop_units(self, session):
        """Stop the units this session started and prove both are down; True only when proven.

        Mode Manager first, so no mode switch races the shutdown. A failed stop never short-circuits
        the rest of the cleanup: the launch owner is still stopped and the launch still verified, and
        the final state of both units is read back whatever the stop commands returned.

        Also removes launch.env, so nothing can relaunch the service without a new robot-up."""
        if session.get('mode_manager_requested'):
            code, err = self.systemctl('stop', MODE_UNIT, timeout=60)
            if code != 0:
                self.say('  note: MODE_MANAGER_STOP_FAILED %s (%s)' % (MODE_UNIT, err or 'systemctl stop failed'))
        if session.get('launch_owner') == 'systemd':
            self.say('STOPPING %s' % SYSTEMD_UNIT)
            code, err = self.systemctl('stop', SYSTEMD_UNIT)
            if code != 0:
                self.say('  note: SERVICE_STOP_FAILED %s (%s); verifying the launch directly'
                         % (SYSTEMD_UNIT, err or 'systemctl stop failed'))
        try:
            self.launch_env.unlink()
        except OSError:
            pass
        # Verified after both stops, so one failure still leaves the other attempted and reported.
        clean = True
        for requested, unit in ((session.get('mode_manager_requested'), MODE_UNIT),
                                (session.get('launch_owner') == 'systemd', SYSTEMD_UNIT)):
            if requested and not self.unit_stopped(unit):
                self.say('  %s is still %s; cleanup is not complete' % (unit, self.systemd(unit)))
                clean = False
        return clean

    def _start_mode_manager(self, session):
        """Start the Mode Manager so Backend/FE can switch NAVIGATION <-> MAPPING in this session.

        A capability, not navigation core: if it will not start, the robot still drives and this is
        reported instead of failing the bringup. It is never left running by robot-down."""
        session['mode_manager_requested'] = True
        self.save(session)
        code, err = self.systemctl('start', MODE_UNIT, timeout=60)
        if code != 0:
            self.say('  note: MODE_MANAGER_START_FAILED %s (%s); NAVIGATION/MAPPING switching unavailable'
                     % (MODE_UNIT, err or 'systemctl start failed'))
            return
        session['mode_manager'] = True
        self.save(session)
        self.say('MODE_MANAGER_ACTIVE: %s accepts NAVIGATION/MAPPING requests from the Gateway' % MODE_UNIT)

    def _start_containers(self, session):
        inventory = self.inventory()
        for name in (GATEWAY, TELEMETRY):
            item = inventory.get(name)
            if item is None:
                continue
            if item['state'] in ('running', 'restarting'):
                raise Failed('UNMANAGED_CONTAINER_STARTED_MEANWHILE: ' + name)
            session['containers'][name] = item['id']
            self.save(session)
            self.say('STARTING container ' + name)
            if self.docker('start', item['id'], timeout=60)[0] != 0:
                self.say('  warning: docker start %s failed; robot stays LOCAL_READY/DEGRADED' % name)

    def localization_confirmation(self):
        """Confirm only the Gateway's current, live START evidence; this never grants a motor lease."""
        argv = ['exec', '-i', '-u', 'ubuntu', '-w', WS]
        for item in DDS_ENV:
            argv += ['-e', item]
        argv += [CONTAINER, 'bash', '-c',
                 'set +u; ' + SOURCE_ROS + ' && exec python3 -B - confirm-localization']
        code, out, _ = self.docker(*argv, timeout=20, stdin=LOCALIZATION_CONFIRM.read_bytes())
        lines = [line for line in out.splitlines() if line.strip()]
        if code not in (0, 2) or not lines:
            return None
        try:
            value = json.loads(lines[-1])
        except ValueError:
            return None
        if (not isinstance(value, dict) or set(value) != {'success', 'message'} or
                type(value['success']) is not bool or not isinstance(value['message'], str)):
            return None
        return value

    def _confirm_approved_localization(self, session):
        """Use --approve-live as the attended physical-START assertion, after all live evidence exists."""
        if GATEWAY not in session['containers']:
            self.say('LOCALIZATION_NOT_VERIFIED: Gateway container is unavailable; navigation remains blocked')
            return False
        deadline = self.clock() + LOCALIZATION_WAIT_SECONDS
        last = 'waiting for Gateway localization evidence'
        missing_runtime = 0
        while self.clock() < deadline:
            obs = self.observe(session)
            runtime, report = obs.get('runtime') or {}, obs.get('gateway') or {}
            gateway = (obs.get('inventory') or {}).get(GATEWAY) or {}
            if gateway.get('state') != 'running':
                last = 'Gateway container is not running'
                break
            if report.get('blocked'):
                last = 'Gateway blocked: ' + report['blocked']
                break
            missing_runtime = missing_runtime + 1 if not runtime else 0
            if missing_runtime >= FINAL_ATTEMPTS:
                last = 'ROS graph unavailable during localization verification'
                break
            status = (runtime.get('text') or {}).get('/full/localization_status')
            fresh = _fresh(runtime, '/full/localization_status', 3.0)
            map_tf = (runtime.get('transforms') or {}).get('map>base_footprint') is True
            if (status == 'START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY' and fresh and map_tf and
                    report.get('localization_ready') == 'True'):
                self.say('LOCALIZATION_READY: measured START confirmed from fresh AMCL/LiDAR/TF evidence')
                return True
            if isinstance(status, str) and status.startswith(('START_POSE_INVALID', 'START_POSE_UNCONFIGURED')):
                last = status
                break
            if (status == 'START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_UNVERIFIED' and fresh and map_tf and
                    report.get('fresh')):
                result = self.localization_confirmation()
                if result and result['success'] and result['message'] == ' '.join(LOCALIZATION_READY):
                    self.say('LOCALIZATION_CONFIRM_ACCEPTED: live Gateway session accepted measured START')
                    last = 'confirmation accepted; waiting for READY report'
                else:
                    last = 'confirmation rejected or service unavailable' + (
                        ': ' + result['message'] if result else '')
            elif isinstance(status, str):
                last = status + ('; map TF missing' if not map_tf else '')
            self.sleep(POLL_SECONDS)
        self.say('LOCALIZATION_NOT_VERIFIED: %s; navigation remains blocked' % last)
        return False

    def _wait_backend(self, session):
        deadline = self.clock() + GATEWAY_WAIT_SECONDS
        while GATEWAY in session['containers']:
            report = self.gateway_report()
            if report.get('mqtt_ready') == 'True' or report.get('blocked') or self.clock() >= deadline:
                break
            self.sleep(POLL_SECONDS)
        final = evaluate(self.observe(session), phase='full')
        for _ in range(FINAL_ATTEMPTS - 1):
            if not core_unverified(final):
                break
            self.sleep(POLL_SECONDS)  # one failed probe is retried before the whole session is rolled back
            final = evaluate(self.observe(session), phase='full')
        return final

    # ---- robot-down --------------------------------------------------------------------------------
    def down(self):
        lock = self.locked()
        try:
            session = self.load()
            if session is None:
                try:
                    inventory = self.inventory()
                except Refused:
                    inventory = None
                running = (inventory or {}).get(CONTAINER, {}).get('state') == 'running'
                obs = dict(session=None, inventory=inventory, systemd=self.systemd(), stationary=self.stationary(),
                           mode_unit=self.systemd(MODE_UNIT), mode=self.mode(),
                           processes=self.processes() if running else None)
                result = evaluate(obs, phase='local')
                if result['state'] == 'CONFLICT':
                    self.say('NO_MANAGED_SESSION; nothing stopped. Unmanaged runtime left running: ' +
                             next(r['detail'] for r in result['rows'] if r['name'] == 'conflicts'))
                    return 2
                if result['state'] == 'UNVERIFIED':
                    self.say('NO_MANAGED_SESSION; nothing stopped; runtime UNVERIFIED (Docker or process scan failed)')
                    return 2
                self.say('NO_MANAGED_SESSION; nothing to stop')
                return 0
            # A mode switch may have relaunched under a new pid since the record was written, so the
            # backstop below verifies the live launch instead of signalling a pid that is already gone.
            try:
                if self.inventory().get(CONTAINER, {}).get('state') == 'running':
                    self.reconcile_launch(session, self.processes())
            except Refused:
                pass  # Docker unavailable: stop_session reports the unverified state itself.
            if self.stop_session(session):
                self.session_file.unlink()
                self.say('ROBOT_DOWN: managed FULL session stopped')
                return 0
            self.say('CLEANUP_INCOMPLETE: session record kept; rerun ./scripts/robot-down after inspection')
            return 2
        finally:
            lock.close()

    def stop_session(self, session):
        """Gateway first (it revokes authority and cancels Nav2 while the graph exists), then the launch,
        then the ROS container only if this session started it. Never touches anything else."""
        clean = True
        for name in (GATEWAY, TELEMETRY):
            if name in session['containers']:
                clean = self._stop_container(name, session['containers'][name], 15) and clean
        # `systemctl stop` is an explicit stop, so Restart=always does not relaunch after it, which is
        # what separates robot-down from a mode switch. Its result is kept separate from the container
        # and process results below: stopping a container cannot prove a host unit is down.
        units_clean = self._stop_units(session)
        launch_clean = self._stop_launch(session)
        ros = session['ros_container']
        if ros['started_by_session']:
            container_clean = self._stop_container(CONTAINER, ros['id'], 10)
            # A verified-stopped container holds no processes, even when the scan had failed.
            launch_clean = launch_clean or container_clean
            clean = container_clean and clean
        if launch_clean and clean and units_clean:
            ai = session.get('face_ai')
            if ai and ai['started_by_session']:
                clean = self._stop_container(ai['config']['container'], ai['id'], 15) and clean
        return launch_clean and clean and units_clean

    def ai_status(self, session, inventory):
        try:
            ai = (session or {}).get('face_ai')
            config = ai['config'] if ai else face_ai.load(self.face_ai_config_path)
            if not config:
                return None
            item = inventory.get(config['container'])
            if not item or item['state'] != 'running' or (ai and item['id'] != ai['id']):
                return dict(status='FAIL', detail='AI_CONTAINER_STOPPED_MISSING_OR_REPLACED')
            return dict(status='OK', detail=face_ai.probe(config))
        except Failed:
            raise
        except Exception:
            return dict(status='FAIL', detail='AI_READINESS_MODEL_OR_AUTH_FAILED')

    def _start_ai(self, session):
        ai = session.get('face_ai')
        if not ai:
            return
        current = self.inventory().get(ai['config']['container'])
        if not current or current['id'] != ai['id']:
            raise Failed('FACE_AI_CONTAINER_REPLACED')
        if ai['started_by_session']:
            self.say('STARTING local AI container (no build or model download)')
            if self.docker('start', ai['id'], timeout=30)[0] != 0:
                raise Failed('FACE_AI_START_FAILED')
        elif current['state'] != 'running':
            raise Failed('FACE_AI_PREEXISTING_CONTAINER_STOPPED')
        deadline = self.clock() + 180
        while True:
            status = self.ai_status(session, self.inventory())
            if status['status'] == 'OK':
                self.say('FACE_AI_READY: ' + status['detail'])
                return
            if self.clock() >= deadline:
                raise Failed('FACE_AI_READINESS_TIMEOUT')
            self.say('  waiting for local AI readiness/model authentication')
            self.sleep(5)

    def _container_state(self, container_id):
        code, out, err = self.docker('inspect', '-f', '{{.State.Status}}', container_id)
        if code == 0:
            return out.strip()
        return 'missing' if 'No such' in err else 'unknown'

    def _stop_container(self, name, container_id, grace):
        if self._container_state(container_id) in ('running', 'restarting', 'paused', 'unknown'):
            self.say('STOPPING container ' + name)
            self.docker('stop', '-t', str(grace), container_id, timeout=grace + 30)
        state = self._container_state(container_id)
        if state in ('running', 'restarting', 'paused', 'unknown'):
            self.say('  container %s still %s' % (name, state))
            return False
        return True

    def _stop_launch(self, session):
        """Verify the launch group is gone. The unit stop itself is stop_session's, so that its result
        is never masked by the owned ROS container being stopped."""
        if not session['launch_requested']:
            return True
        try:
            ros = self.inventory().get(CONTAINER)
        except Refused:
            self.say('  Docker unavailable: launch state unverified')
            return False
        if not ros or ros['state'] != 'running' or ros['id'] != session['ros_container']['id']:
            return True  # The container (and its process namespace) is gone or replaced.
        launch = session['launch']
        if launch is None:
            # Requested but never identified (start failed/interrupted). Only a successful scan after the
            # wait proves absence; a failed scan proves nothing, so the record must be kept.
            deadline = self.clock() + 10
            found = self._launch_processes()
            while not found and self.clock() < deadline:
                self.sleep(1)
                found = self._launch_processes()
            if found is None:
                self.say('  process scan failed: FULL launch state unverified; nothing signalled')
                return False
            if not found:
                return True
            leaders = [row for row in found if row['pid'] == row['pgid'] == row['sid']] or found
            if len(leaders) > 1:
                self.say('  multiple FULL launches; refusing to guess the owned one')
                return False
            launch = dict(pid=leaders[0]['pid'], ticks=leaders[0]['ticks'])

        def members():
            processes = self.processes()
            return None if processes is None else [
                row for row in processes if row['pgid'] == launch['pid'] or row['pid'] == launch['pid']]

        def leader(rows):
            return any(row['pid'] == launch['pid'] and row['ticks'] == launch['ticks'] for row in rows)

        def signal_rows(sig, rows):
            if rows:
                self.docker('exec', '-u', 'ubuntu', CONTAINER, 'kill', '-' + sig, *[str(row['pid']) for row in rows])

        def wait(seconds, done):
            deadline = self.clock() + seconds
            while True:
                rows = members()
                if rows is None:
                    return None
                if done(rows) or self.clock() >= deadline:
                    return rows
                self.sleep(1)

        rows = members()
        if rows is None:
            return False
        if any(row['pid'] == launch['pid'] and row['ticks'] != launch['ticks'] for row in rows):
            self.say('  launch PID %d was reused by another process group; nothing signalled' % launch['pid'])
            return False
        self.say('STOPPING %s (pid %d, %d processes in its group)' % (LAUNCH_FILE, launch['pid'], len(rows)))
        # SIGINT lets launch stop its children in order (RRC zeroes motors on exit), then escalate.
        for sig, seconds in (('INT', 45), ('TERM', 15)):
            if rows and leader(rows):
                signal_rows(sig, [row for row in rows if row['pid'] == launch['pid']])
                rows = wait(seconds, lambda current: not leader(current))
                if rows is None:
                    return False
        for sig, seconds in (('TERM', 10), ('KILL', 5)):
            if rows:
                signal_rows(sig, rows)
                rows = wait(seconds, lambda current: not current)
                if rows is None:
                    return False
        if rows:
            self.say('  processes still alive in the launch group: ' + roles(rows))
            return False
        return True

    # ---- robot-status ------------------------------------------------------------------------------
    def status(self, as_json=False):
        session = self.load()
        result = evaluate(self.observe(session), phase='full')
        # subsystem_ready stays a full capability summary, so an environment outage still shows here.
        subsystem_ready = not any(row['status'] in ('FAIL', 'UNKNOWN') and row['group'] in ('core', 'extra', 'backend')
                                  for row in result['rows'])
        level = readiness(result)
        ready_for_motion = level == 'MOTION_READY'
        try:
            registry = self.registered_map()
        except Exception:
            registry = dict(status='BLOCKED', code='MAP_CONFIG_MISSING_OR_INVALID')
        registered = (dict(map_name=registry['map_name'], image_sha256=registry['image_sha256'])
                      if registry.get('status') == 'REGISTERED' else None)
        if as_json:
            report = dict(schema_version='1.0', report_kind='full_runtime', profile='full',
                          observed_at_utc=_utc_now(), state=result['state'], exit_code=EXIT[result['state']],
                          managed_session=session is not None, subsystem_ready=subsystem_ready,
                          motion_ready=ready_for_motion, control_authorized=False, rows=result['rows'],
                          readiness=level, navigation_subsystem_ready=bool(result.get('navigation_subsystem_ready')),
                          active_map=registered, active_map_code=registry.get('code'),
                          launch_owner=SYSTEMD_UNIT if (session or {}).get('launch_owner') == 'systemd' else None,
                          mode=result.get('mode'), mode_manager_active=bool(result.get('mode_manager_active')))
            print(json.dumps(report, sort_keys=True), file=self.out)
        else:
            self.say('active map: %s' % ('%s (image sha256 %s, hash-verified)' % (
                registered['map_name'], registered['image_sha256']) if registered else
                'NOT VERIFIED ' + str(registry.get('code'))))
            self.render(result, subsystem_ready, ready_for_motion)
        return EXIT[result['state']]

    def render(self, result, subsystem_ready=None, motion_ready=None):
        self.say('FULL state: %s' % result['state'])
        self.say('READINESS=%s (%s)' % (readiness(result), READINESS_HELP))
        if subsystem_ready is not None:
            # SUBSYSTEM_READY here is the legacy all-capabilities summary (camera, vision, Backend link included).
            self.say('SUBSYSTEM_READY=%s MOTION_READY=%s' %
                     (str(subsystem_ready).lower(), str(motion_ready).lower()))
        for row in result['rows']:
            self.say('  %-13s %-4s %s' % (row['name'], row['status'], row['detail']))
        self.say('next: ' + HINTS[result['state']])
        self.say('control_authorized=false (robot-up/status never arm motors or send goals; only an approved '
                 'robot-up may confirm its current measured START evidence)')


def main(argv=None, session=None):
    parser = argparse.ArgumentParser(prog='robot-full', description=__doc__.split('\n\n')[0])
    sub = parser.add_subparsers(dest='command', required=True)
    up = sub.add_parser('up', help='Preflight; with --approve-live start the managed FULL session.')
    up.add_argument('--approve-live', action='store_true',
                    help='Attended approval: robot is at measured START; start real devices, READY_IDLE motor path, '
                         'Nav2 and existing Gateway/telemetry')
    up.add_argument('--timeout', type=float, default=180.0, help='Local readiness deadline in seconds (default 180)')
    status = sub.add_parser('status', help='Read-only runtime state.')
    status.add_argument('--json', action='store_true')
    sub.add_parser('down', help='Stop only the components this CLI started.')
    args = parser.parse_args(argv)
    session = session if session is not None else FullSession()
    try:
        if args.command == 'up':
            if not 30 <= args.timeout <= 900:
                raise Refused('TIMEOUT_OUT_OF_RANGE_30_900')
            return session.up(args.approve_live, args.timeout)
        if args.command == 'down':
            return session.down()
        return session.status(args.json)
    except Refused as exc:
        print('ROBOT_%s_REFUSED: %s' % (args.command.upper(), exc), file=sys.stderr)
        return 2


LEGACY = {'up': 'up', 'down': 'down', 'status': 'bringup-status'}


def entry(command, argv):
    """scripts/robot-*: FULL by default; --minimal or another profile keeps the SB-01 offline CLI."""
    args = list(argv)
    profile = 'minimal' if '--minimal' in args else 'full'
    for index, arg in enumerate(args):
        if arg == '--profile' and profile == 'full':
            profile = args[index + 1] if index + 1 < len(args) else ''
        elif arg.startswith('--profile=') and profile == 'full':
            profile = arg.split('=', 1)[1]
    if profile != 'full':
        from robot_ops import __main__ as legacy
        return legacy.main([LEGACY[command], *args])
    stripped = []
    skip = False
    for arg in args:
        if skip:
            skip = False
        elif arg == '--profile':
            skip = True
        elif not arg.startswith('--profile='):
            stripped.append(arg)
    return main([command, *stripped])
