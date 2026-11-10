"""Operator-attended, non-motion ROS smoke test. NOT production FULL bringup.

No RRC, Nav2 or Gateway. Optional source-based WAIT-only test Agent
accepts only CONDITION/WAIT for exactly 1 second, never motion or hardware actions.
Owns only a fresh ROS container instance started by this command; down
requests stop of the owner, never docker stop directly.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

CONTAINER = 'gfa26se22-hsmibot-ros'
LEGACY = 'hsmibot-ros'
DOMAIN = '78'
LAUNCH = '/home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_stationary.launch.py'
STATE_DIR = Path('/tmp') / ('hsmibot-stationary-%d' % os.getuid())
STATE = STATE_DIR / 'owner.json'
LOCK = STATE_DIR / 'owner.lock'
LOG = STATE_DIR / 'stationary.log'
WAIT_AGENT_LOG = STATE_DIR / 'wait-only-agent.log'
WAIT_AGENT_SOURCE = '/home/ubuntu/ros2_ws/src/robot_agent/robot_agent/wait_only_test_node.py'
TOPICS = (
    ('LIDAR', '/scan_raw', 'sensor_msgs/msg/LaserScan'),
    ('RF2O', '/odom_rf2o', 'nav_msgs/msg/Odometry'),
    ('EKF', '/odom', 'nav_msgs/msg/Odometry'),
    ('AURORA_RGB', '/aurora/rgb/image_raw', 'sensor_msgs/msg/Image'),
    ('AURORA_DEPTH', '/aurora/depth/image_raw', 'sensor_msgs/msg/Image'),
    ('FACE_DETECTION', '/robot_agent/vision/face_detections', 'std_msgs/msg/String'),
    ('FACE_RECOGNITION', '/robot_agent/vision/face_recognition', 'std_msgs/msg/String'),
)
# LiDAR-only diagnostic probes /scan_raw alone. RF2O and EKF still start with the LiDAR in the
# launch file, but they are deliberately NOT probed, so their errors cannot abort the measurement.
LIDAR_ONLY_TOPICS = tuple(row for row in TOPICS if row[0] == 'LIDAR')
SCAN_REPORT_SOURCE = '/home/ubuntu/ros2_ws/src/bringup/scripts/lidar_only_scan_report.py'
SCAN_SAMPLES = 10
SCAN_TIMEOUT = 40
SCAN_FIELDS = ('rays', 'valid', 'angle_increment', 'angle_min', 'angle_max',
               'range_min', 'range_max')

class Refused(Exception):
    pass


def docker(*args, timeout=20):
    try:
        return subprocess.run(['docker', *args], check=True, capture_output=True,
                              text=True, timeout=timeout).stdout.strip()
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, FileNotFoundError):
        raise Refused('DOCKER_UNAVAILABLE_OR_FAILED') from None


def setup_dir():
    if STATE_DIR.is_symlink():
        raise Refused('UNSAFE_STATE_DIRECTORY')
    STATE_DIR.mkdir(mode=0o700, exist_ok=True)
    st = STATE_DIR.stat()
    if st.st_uid != os.getuid() or (st.st_mode & 0o077):
        raise Refused('UNSAFE_STATE_DIRECTORY')


def process_start(pid):
    """Return Linux proc start tick; PID reuse is rejected by callers."""
    try:
        raw = Path('/proc/%d/stat' % pid).read_text()
        return int(raw.rsplit(')', 1)[1].split()[19])
    except (OSError, ValueError, IndexError):
        return None


def owner():
    try:
        row = json.loads(STATE.read_text())
        if (type(row) is dict and set(row) == {'pid', 'start', 'container_id'} and
                type(row['pid']) is int and row['pid'] > 1 and
                type(row['start']) is int and row['start'] > 0 and
                type(row['container_id']) is str and len(row['container_id']) == 64 and
                all(c in '0123456789abcdef' for c in row['container_id'])):
            return row
    except (OSError, ValueError, TypeError):
        pass
    return None


def matches_owner(row):
    if not row or process_start(row['pid']) != row['start']:
        return False
    try:
        cmd = Path('/proc/%d/cmdline' % row['pid']).read_bytes()
        return b'robot-stationary' in cmd or b'stationary_runtime.py' in cmd
    except OSError:
        return False


def status():
    if STATE_DIR.is_symlink():
        raise Refused('UNSAFE_STATE_DIRECTORY')
    if STATE_DIR.exists() and (STATE_DIR.stat().st_uid != os.getuid() or STATE_DIR.stat().st_mode & 0o077):
        raise Refused('UNSAFE_STATE_DIRECTORY')
    row = owner()
    try:
        container = docker('inspect', '-f', '{{.State.Status}}', CONTAINER)
    except Refused:
        container = 'UNVERIFIED'
    if row and matches_owner(row):
        state = ('OWNER_RUNNING_READINESS_UNVERIFIED' if container == 'running'
                 else 'OWNER_RUNNING_CONTAINER_NOT_RUNNING_BLOCKED')
    elif row:
        state = 'ORPHANED_OWNER_RECORD_BLOCKED'
    else:
        state = 'NO_OWNED_LIVE_SESSION'
    print('STATIONARY=%s; ROS_CONTAINER=%s' % (state, container))
    print('FULL_READY=false; NAVIGATION_READY=false; BACKEND_COMMAND_READY=false')
    return 0 if state == 'OWNER_RUNNING_READINESS_UNVERIFIED' else 2


def preflight():
    if shutil.which('docker') is None:
        raise Refused('DOCKER_NOT_FOUND')
    from robot_ops.active_map import inspect as map_inspect
    deployment_map = map_inspect()
    # The map is intentionally not required for stationary test.
    print('ACTIVE_MAP=%s (%s)' % (deployment_map['status'], deployment_map['code']), flush=True)
    if docker('inspect', '-f', '{{.State.Status}}', CONTAINER) != 'exited':
        raise Refused('ROS_CONTAINER_NOT_EXITED')
    names = docker('ps', '--format', '{{.Names}}').splitlines()
    if LEGACY in names:
        raise Refused('LEGACY_CONTAINER_RUNNING')
    # Fail when any other known robot/gateway container is already running.
    for name in names:
        if name != CONTAINER and ('gateway' in name.lower() or name.startswith('hsmibot-ros')):
            raise Refused('CONFLICTING_ROBOT_CONTAINER')
    # Non-motion launch path is checked again INSIDE the container.


def write_owner(container_id):
    row = {'pid': os.getpid(), 'start': process_start(os.getpid()),
           'container_id': container_id}
    if row['start'] is None:
        raise Refused('PROCESS_IDENTITY_UNAVAILABLE')
    tmp = STATE_DIR / ('owner.%d.tmp' % os.getpid())
    with tmp.open('x') as fd:
        json.dump(row, fd)
        fd.flush()
        os.fsync(fd.fileno())
    tmp.replace(STATE)


def shell_command(command):
    return ['docker', 'exec', '-u', 'ubuntu', '-e', 'ROS_DOMAIN_ID=' + DOMAIN,
            CONTAINER, 'bash', '-lc',
            'source /opt/ros/humble/setup.bash && '
            'source /home/ubuntu/ros2_ws/install/setup.bash && '
            'source /home/ubuntu/deptrum_ws/install/setup.bash && ' + command]


def wait_probe(name, topic, msg_type, child):
    cmd = shell_command('timeout 12s ros2 topic echo %s %s --once --field %s' % (
        topic, msg_type, 'header' if name not in ('FACE_DETECTION', 'FACE_RECOGNITION') else 'data'))
    # Retrying probe handles ROS discovery and first camera inference; no fake pass.
    for _ in range(3):
        if child.poll() is not None:
            raise Refused('LAUNCH_EXITED_BEFORE_' + name)
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=18)
        except subprocess.TimeoutExpired:
            continue
        if res.returncode == 0 and res.stdout.strip():
            print('%s_TOPIC=PASS' % name, flush=True)
            return
    raise Refused(name + '_TOPIC_UNAVAILABLE')


def wait_only_agent_probe(agent, launch):
    """Observe exact WAIT-only ROS graph. Do NOT dispatch any command."""
    command = shell_command('timeout 12s ros2 node info /robot_agent_wait_only_test')
    required = ('/robot_agent/step_request', '/robot_agent/step_result',
                '/robot_agent/cancel_request', '/robot_agent/cancel_result')
    for _ in range(3):
        if agent.poll() is not None:
            raise Refused('WAIT_ONLY_AGENT_EXITED')
        if launch.poll() is not None:
            raise Refused('STATIONARY_LAUNCH_EXITED')
        try:
            result = subprocess.run(command, capture_output=True, text=True, timeout=17)
        except subprocess.TimeoutExpired:
            continue
        if result.returncode == 0 and all(topic in result.stdout for topic in required):
            print('WAIT_ONLY_AGENT_GRAPH=PASS; ACTION_SCOPE=CONDITION_WAIT_1S', flush=True)
            return
    raise Refused('WAIT_ONLY_AGENT_GRAPH_UNVERIFIED')


def wait_only_agent_command():
    # Prefer reviewed source to an unverified/stale installed console-script wrapper.
    # No Robot Agent standard node or hardware-capable adapters are constructed.
    src = '/home/ubuntu/ros2_ws/src/robot_agent'
    return shell_command('test -r ' + WAIT_AGENT_SOURCE + ' && '
                         'exec env PYTHONPATH=' + src + ':${PYTHONPATH:-} '
                         'python3 -B -c "from robot_agent.wait_only_test_node '
                         'import main; main()"')


def summarize_scans(rows):
    """Report measured LiDAR fields as sampled. Fail closed on a short or malformed sample set."""
    if type(rows) is not list or len(rows) != SCAN_SAMPLES:
        raise Refused('LIDAR_SCAN_SAMPLE_INCOMPLETE')
    for row in rows:
        if type(row) is not dict or set(row) != set(SCAN_FIELDS):
            raise Refused('LIDAR_SCAN_FIELDS_UNRECOGNISED')
        if type(row['rays']) is not int or type(row['valid']) is not int:
            raise Refused('LIDAR_SCAN_FIELDS_UNRECOGNISED')
        if any(type(row[field]) not in (int, float) for field in SCAN_FIELDS[2:]):
            raise Refused('LIDAR_SCAN_FIELDS_UNRECOGNISED')
        if row['rays'] <= 0 or not 0 <= row['valid'] <= row['rays']:
            raise Refused('LIDAR_SCAN_COUNTS_IMPLAUSIBLE')

    def measured(field, template='%.6g'):
        low, high = min(r[field] for r in rows), max(r[field] for r in rows)
        return template % low if low == high else (template + '..' + template) % (low, high)

    ratios = [row['valid'] / row['rays'] for row in rows]
    return ['LIDAR_ONLY_SCANS=%d; TOPIC=%s' % (SCAN_SAMPLES, LIDAR_ONLY_TOPICS[0][1]),
            'LIDAR_ONLY_RAYS=%s' % measured('rays', '%d'),
            'LIDAR_ONLY_VALID_RATIO=min=%.4f mean=%.4f max=%.4f'
            % (min(ratios), sum(ratios) / len(ratios), max(ratios)),
            'LIDAR_ONLY_ANGLE_INCREMENT=%s' % measured('angle_increment'),
            'LIDAR_ONLY_ANGLE_MIN=%s; LIDAR_ONLY_ANGLE_MAX=%s'
            % (measured('angle_min'), measured('angle_max')),
            'LIDAR_ONLY_RANGE_MIN=%s; LIDAR_ONLY_RANGE_MAX=%s'
            % (measured('range_min'), measured('range_max'))]


def collect_scans(child):
    """Sample /scan_raw read-only inside the owned container; no data is written back."""
    if child.poll() is not None:
        raise Refused('STATIONARY_LAUNCH_EXITED')
    command = shell_command('test -r ' + SCAN_REPORT_SOURCE +
                            ' && exec python3 -B ' + SCAN_REPORT_SOURCE)
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=SCAN_TIMEOUT)
    except subprocess.TimeoutExpired:
        raise Refused('LIDAR_SCAN_SAMPLING_TIMEOUT') from None
    payload = next((line[len('SCAN_JSON='):] for line in result.stdout.splitlines()
                    if line.startswith('SCAN_JSON=')), None)
    if payload is None:
        raise Refused('LIDAR_SCAN_REPORT_UNAVAILABLE')
    try:
        rows = json.loads(payload)
    except ValueError:
        raise Refused('LIDAR_SCAN_REPORT_UNPARSEABLE') from None
    return summarize_scans(rows)


def up(authorized=False, with_wait_agent=False, lidar_only=False):
    if not authorized:
        raise Refused('EXPLICIT_NON_MOTION_HARDWARE_OPT_IN_REQUIRED')
    if lidar_only and with_wait_agent:
        raise Refused('LIDAR_ONLY_EXCLUDES_WAIT_ONLY_AGENT')
    setup_dir()
    with LOCK.open('a+') as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise Refused('STATIONARY_OWNER_ALREADY_RUNNING') from None
        if STATE.exists():
            raise Refused('STALE_OWNER_RECORD_REVIEW_REQUIRED')
        preflight()
        original_id = docker('inspect', '-f', '{{.Id}}', CONTAINER)
        if len(original_id) != 64:
            raise Refused('CONTAINER_ID_INVALID')
        print('STARTING_OWNED_CONTAINER', flush=True)
        docker('start', CONTAINER)
        started = True
        child = None
        agent = None
        try:
            if docker('inspect', '-f', '{{.Id}}', CONTAINER) != original_id:
                raise Refused('CONTAINER_ID_CHANGED')
            write_owner(original_id)
            arguments = (' lidar:=true camera:=false vision:=false' if lidar_only
                         else ' lidar:=true camera:=true vision:=true')
            cmd = shell_command('test -r ' + LAUNCH + ' && '
                                'exec ros2 launch ' + LAUNCH + arguments)
            with LOG.open('w') as log:
                child = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
                stop = False
                def request_stop(_sig, _frame):
                    nonlocal stop
                    stop = True
                signal.signal(signal.SIGTERM, request_stop)
                signal.signal(signal.SIGINT, request_stop)
                print('STARTING_%s_LAUNCH; LOG=%s'
                      % ('LIDAR_ONLY' if lidar_only else 'SENSOR_AND_VISION', LOG), flush=True)
                # Health probes run sequentially; user can stop via 'down' or Ctrl-C.
                for name, topic, msg_type in (LIDAR_ONLY_TOPICS if lidar_only else TOPICS):
                    if stop:
                        raise Refused('OPERATOR_REQUESTED_STOP')
                    wait_probe(name, topic, msg_type, child)
                if lidar_only:
                    if stop:
                        raise Refused('OPERATOR_REQUESTED_STOP')
                    for line in collect_scans(child):
                        print(line, flush=True)
                    print('LIDAR_ONLY_DIAGNOSTIC=PASS; CAMERA=NOT_STARTED; VISION=NOT_STARTED; '
                          'RF2O_EKF=NOT_PROBED', flush=True)
                if with_wait_agent:
                    with WAIT_AGENT_LOG.open('w') as agent_log:
                        agent = subprocess.Popen(wait_only_agent_command(),
                                                 stdout=agent_log, stderr=subprocess.STDOUT)
                    print('STARTING_WAIT_ONLY_AGENT; LOG=%s' % WAIT_AGENT_LOG, flush=True)
                    wait_only_agent_probe(agent, child)
                print('STATIONARY_LIVE_PROBES=PASS; FULL_READY=false; '
                      'NAVIGATION_READY=false; BACKEND_COMMAND_READY=false', flush=True)
                print('Waiting: Ctrl+C here or ./scripts/robot-stationary down', flush=True)
                while not stop:
                    if child.poll() is not None:
                        raise Refused('STATIONARY_LAUNCH_EXITED')
                    if agent is not None and agent.poll() is not None:
                        raise Refused('WAIT_ONLY_AGENT_EXITED')
                    time.sleep(0.5)
        finally:
            if agent is not None and agent.poll() is None:
                agent.terminate()
                try:
                    agent.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    agent.kill()
                    agent.wait(timeout=2)
            if child is not None and child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    child.kill()
            # Owner alone may stop a container it started, never an adopted container.
            if started:
                try:
                    if docker('inspect', '-f', '{{.Id}}', CONTAINER) == original_id:
                        docker('stop', '-t', '10', CONTAINER, timeout=20)
                except Refused:
                    print('CLEANUP_UNVERIFIED: inspect container manually', file=sys.stderr)
            if STATE.exists() and matches_owner(owner()):
                STATE.unlink()
            print('STATIONARY_OWNER_STOPPED', flush=True)
    return 0


def down():
    if not STATE_DIR.is_dir() or STATE_DIR.is_symlink():
        raise Refused('NO_VERIFIED_OWNED_PROCESS_TO_STOP')
    if STATE_DIR.stat().st_uid != os.getuid() or STATE_DIR.stat().st_mode & 0o077:
        raise Refused('UNSAFE_STATE_DIRECTORY')
    row = owner()
    if not matches_owner(row):
        raise Refused('NO_VERIFIED_OWNED_PROCESS_TO_STOP')
    os.kill(row['pid'], signal.SIGTERM)
    print('STOP_REQUEST_SENT_TO_OWNER; recheck with status')
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description='Operator-attended, non-motion ROS smoke test, not FULL readiness.')
    sub = parser.add_subparsers(dest='command', required=True)
    child = sub.add_parser('up', help='Foreground ROS sensor/AI launch; optional WAIT-only test Agent; NO RRC/Gateway/Nav2')
    child.add_argument('--allow-non-motion-hardware', action='store_true',
                       help='Acknowledge live LiDAR rotation, camera USB and AI workload')
    child.add_argument('--with-wait-only-agent', action='store_true',
                       help='Explicitly start source WAIT-only test Agent; no Gateway, no standard Agent')
    child.add_argument('--lidar-only', action='store_true',
                       help='Diagnostic: LiDAR only (camera/vision off), probe /scan_raw alone, '
                            'then sample %d scans read-only' % SCAN_SAMPLES)
    sub.add_parser('status', help='Read owner state; never imply motion or Backend readiness')
    sub.add_parser('down', help='Request shutdown from current verified owner; never stop Docker directly')
    args = parser.parse_args(argv)
    try:
        if args.command == 'status':
            return status()
        if args.command == 'down':
            return down()
        return up(args.allow_non_motion_hardware, args.with_wait_only_agent, args.lidar_only)
    except Refused as exc:
        print('STATIONARY_BLOCKED: %s' % exc, file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
