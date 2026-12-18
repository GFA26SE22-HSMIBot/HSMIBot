"""FULL robot-up/status/down offline tests: a fake Docker host only; no Docker, ROS, MQTT or devices."""

import ast
from datetime import datetime, timedelta, timezone
import importlib.util
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import types
import unittest
from unittest import mock

from robot_ops import full_probe
from robot_ops import full_session as fs

ROOT = Path(__file__).resolve().parents[2]
ROS_ID, GW_ID, TM_ID = 'a' * 64, 'b' * 64, 'c' * 64
LAUNCH_ARGV = ['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch', fs.LAUNCH, 'camera:=true', 'vision:=true']
MAPPING_LAUNCH_ARGV = ['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch',
                       fs.WS + '/src/bringup/launch/' + fs.MAPPING_LAUNCH_FILE, 'camera:=true', 'vision:=false']
CHILDREN = (
    ['/home/ubuntu/ros2_ws/install/sllidar_ros2/lib/sllidar_ros2/sllidar_node', '--ros-args', '-r', '__node:=hsmibot_sllidar'],
    ['/opt/ros/humble/lib/rclcpp_components/component_container_isolated', '--ros-args', '-r', '__node:=nav2_container'],
    ['flock', '-n', '-F', '/tmp/hsmibot-full-rrc.lock', 'python3', '-B', '-m',
     'ros_robot_controller.ros_robot_controller_node', '--ros-args'],
    ['flock', '-n', '-F', '/tmp/hsmibot-full-bridge.lock', 'python3', '-B', '-m', 'controller.minimal_motor_bridge'],
    ['python3', '-B', '-m', 'robot_agent.environment_monitor'],
    ['python3', '-B', '-m', 'robot_agent.effects_agent'],
    ['python3', '-B', '/home/ubuntu/ros2_ws/vision/scripts/vision_worker.py', '--fps', '1'],
) + tuple(['/home/ubuntu/ros2_ws/vision/.venv/bin/python', '-u', '/home/ubuntu/ros2_ws/vision/scripts/' + server]
          for _, server in fs.VISION)
STATIONARY_ARGV = ['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch',
                   '/home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_stationary.launch.py', 'lidar:=true']
NAV2_ARGV = ['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch',
             'src/navigation/launch/hsmibot_registered_map.launch.py', 'full_navigation:=true']
FOXGLOVE_ARGV = ['/opt/ros/humble/lib/foxglove_bridge/foxglove_bridge', '--ros-args', '-p', 'port:=8765']
READY_GATEWAY = ('FULL_NAVIGATION graph_ready=True mqtt_ready=True active=False faulted=False '
                 'localization_ready=False config_version=3 config_sync_error=None\n')
CONFIRMED_GATEWAY = READY_GATEWAY.replace('localization_ready=False', 'localization_ready=True')
DOCKER_COMMANDS = {'ps', 'inspect', 'exec', 'start', 'stop', 'logs'}
OFFICIAL_REGISTRATION = json.loads((ROOT / 'ros2_ws/src/navigation/config/active-map.json').read_text())['active_map']


def proc(pid, argv, pgid=None, ticks=None, ppid=1):
    group = pid if pgid is None else pgid
    return dict(pid=pid, ppid=ppid, pgid=group, sid=group, ticks=1000 + pid if ticks is None else ticks, argv=argv)


def healthy_runtime(confirmed=False, execution=None):
    nodes = {'/' + name: 1 for name in fs.NAV2}
    nodes.update({name: 1 for name in (
        '/hsmibot_sllidar', '/hsmibot_rf2o', '/ekf_filter_node', '/ros_robot_controller', '/minimal_motor_bridge',
        '/hsmibot_vision_worker', '/environment_monitor', '/robot_agent_effects',
        '/aurora/aurora930_node', '/nav2_container',
        '/hsmibot_robot_status', '/robot_mqtt_gateway_full', '/robot_agent_nav2_adapter')})
    ownership = {topic: dict(publishers=list(publishers), subscribers=list(subscribers or []))
                 for topic, (publishers, subscribers) in fs.OWNERS.items()}
    ownership['/full/cmd_vel_nav']['publishers'] = (['/behavior_server'] * 4 +
                                                   ['/controller_server', '/robot_mqtt_gateway_full'])
    ownership['/full/motor_status']['subscribers'] = ['/hsmibot_robot_status', '/robot_mqtt_gateway_full']
    ownership.update({topic: dict(publishers=['/hsmibot_vision_worker'], subscribers=['/robot_agent_effects'])
                      for topic, _ in fs.VISION})
    status = 'LOCALIZATION_READY' if confirmed else 'LOCALIZATION_UNVERIFIED'
    return dict(window=6.0, nodes=nodes, lifecycle={name: 'active' for name in fs.NAV2},
                topics={topic: dict(count=20, age=0.1) for topic in full_probe.SAMPLED},
                text={'/full/motor_status': json.dumps(dict(deadline=1, execution=execution, faulted=False,
                                                            graph_ready=True)),
                      '/full/localization_status': 'START_POSE_CONFIGURED AMCL_ACTIVE ' + status,
                      '/environment/telemetry': json.dumps(dict(available=True, mq2RawAdc=213,
                          mq135RawAdc=198, temperatureC=27.4, humidityPct=61.0, uptimeMs=2000))},
                vision={topic: 'SUCCEEDED' for topic, _ in fs.VISION},
                ownership=ownership, transforms={'map>base_footprint': True, 'odom>base_footprint': True})


class FakeHost:
    """Docker CLI double: containers, one ROS container process table and canned in-container probes."""

    def __init__(self, ros_state='running', mode_path=None):
        # When given, the unit picks its launch by reading this file, exactly as mode_launch() does.
        self.mode_path = Path(mode_path) if mode_path else None
        self.containers = {fs.CONTAINER: dict(id=ROS_ID, state=ros_state),
                           fs.GATEWAY: dict(id=GW_ID, state='exited'), fs.TELEMETRY: dict(id=TM_ID, state='exited')}
        self.procs = [proc(1, ['sleep', 'infinity']), proc(7, ['bash'])] if ros_state == 'running' else []
        self.confirmed = False
        self.runtime = lambda host: healthy_runtime(confirmed=host.confirmed)
        self.checks = [dict(code=code, ok=True, detail='ok') for code in full_probe.PREFLIGHT_CHECKS]
        self.start_pose_state = 'START_POSE_CONFIGURED'
        # Host-side active_map.inspect() report of the hash-verified registry.
        self.registry = dict(status='REGISTERED', code='MAP_FILES_MATCH_REGISTRATION',
                             map_name=OFFICIAL_REGISTRATION['map_name'],
                             docker_map_path=fs.WS + '/src/slam/maps/' + OFFICIAL_REGISTRATION['map_name'],
                             yaml_sha256=OFFICIAL_REGISTRATION['yaml_sha256'],
                             image_sha256=OFFICIAL_REGISTRATION['image_sha256'])
        self.media_capture_enabled = False
        self.logs = {fs.GATEWAY: READY_GATEWAY, fs.TELEMETRY: 'TELEMETRY connected=True published=3 dropped=0\n'}
        self.mounts = {fs.CONTAINER: [dict(Source='/srv/repo/ros2_ws', Destination=fs.WS, RW=True)],
                       fs.GATEWAY: [
                           dict(Source='/srv/repo/ros2_ws/src/robot_mqtt_gateway',
                                Destination='/opt/full-src/robot_mqtt_gateway', RW=False),
                           dict(Source='/srv/repo/ros2_ws/src/robot_agent',
                                Destination='/opt/full-src/robot_agent', RW=False),
                           dict(Source='/srv/repo/ros2_ws/src/navigation/config',
                                Destination=fs.WS + '/src/navigation/config', RW=False),
                           dict(Source='/srv/repo/ros2_ws/src/slam/maps',
                                Destination=fs.WS + '/src/slam/maps', RW=False),
                           *[dict(Source='/private/' + destination.rsplit('/', 1)[-1],
                                  Destination=destination, RW=False) for destination in (
                                      '/run/mqtt/gateway.full.json', '/run/mqtt/robot-password',
                                      '/run/mqtt/fastdds-udp-only.xml', '/run/mqtt/broker-ca.pem')],
                           dict(Source='/var/lib/hsmibot-mqtt', Destination='/var/lib/hsmibot-mqtt', RW=True),
                       ]}
        self.systemd, self.stationary = 'inactive', None
        # hsmibot-robot.service owns the ROS launch; robot-up starts it, robot-down stops it.
        self.mode_unit, self.mode = 'inactive', None
        self.service_start_rc, self.mode_unit_rc = 0, 0
        # Stop outcomes: a non-zero rc is a failed/timed-out `systemctl stop`; the *_after_stop states
        # are what `is-active` then reports, so a unit can refuse to go down.
        self.service_stop_rc, self.mode_unit_stop_rc = 0, 0
        self.systemd_after_stop, self.mode_unit_after_stop = 'inactive', 'inactive'
        self.unit_stop_clears_launch = False
        self.launch_pgid = None
        # /tmp/hsmibot-full-launch.pid inside the container, written by the unit's ExecStart wrapper.
        self.launch_pid_file = None
        self.pid_file_unreadable = False
        self.calls, self.next_pid, self.start_script_rc = [], 100, 0
        self.stubborn, self.unstoppable, self.fail_processes = set(), set(), 0
        self.setsid, self.ps_fails, self.logs_fail, self.after_launch = True, False, False, None
        self.wrapper_only = False
        self.confirm_success = True
        self.since_empty = False
        self.tail_logs = {}
        self.start_times = {name: (datetime.now(timezone.utc) - timedelta(minutes=1)).isoformat()
                            for name in self.containers}
        self.start_inspect_fail = False

    def current_mode(self):
        """The mode the unit would read now: the file wins, so a reset by robot-up is seen."""
        if self.mode_path is None:
            return self.mode
        if not self.mode_path.is_file() or self.mode_path.is_symlink():
            return 'NAVIGATION'
        text = self.mode_path.read_text(errors='replace')[:16].strip()
        return text if text in ('NAVIGATION', 'MAPPING') else 'NAVIGATION'

    def spawn_launch(self, launch_argv=None):
        """What hsmibot-robot.service's ExecStart produces inside the ROS container.

        `setsid --wait` in ops/bringup/hsmibot-launch.sh is why the launch leads its own process
        group, which is what robot-down's group cleanup depends on. The launch file follows the mode
        file, exactly as the unit's own mode_launch() does."""
        if launch_argv is None and self.current_mode() == 'MAPPING':
            launch_argv = MAPPING_LAUNCH_ARGV
        leader = self.next_pid
        self.next_pid += 10
        self.launch_pgid = leader if self.setsid else 7
        group = self.launch_pgid
        if self.wrapper_only:  # still sourcing ROS in bash, before `exec ros2 launch` (argv as probed)
            self.procs.append(proc(leader, ['bash', '-c', 'echo $$ > /tmp/hsmibot-full-launch.pid && exec ros2 launch'],
                                   pgid=group, ppid=0))
            return
        self.procs.append(proc(leader, list(launch_argv or LAUNCH_ARGV), pgid=group, ppid=0))
        self.procs += [proc(leader + 1 + i, list(child), pgid=group, ppid=leader) for i, child in enumerate(CHILDREN)]
        if self.media_capture_enabled:
            self.procs.append(proc(leader + len(CHILDREN) + 1, ['python3', '-B', '-m', 'robot_agent.media.node'],
                                   pgid=group, ppid=leader))
        if self.after_launch:
            self.after_launch(self)
        if not self.wrapper_only:
            # The unit's wrapper records the pid it started, before exec'ing ros2 launch.
            self.launch_pid_file = leader

    def by_id(self, ident):
        for name, item in self.containers.items():
            if ident in (name, item['id']):
                return name, item
        return None, None

    def mutations(self):
        return [call for call in self.calls if call[0] != 'docker' and call[0] != 'systemctl' or
                len(call) > 1 and (call[1] in ('start', 'stop') or call[1] == 'exec' and ('-d' in call or 'kill' in call))]

    def run(self, argv, timeout, stdin=None):
        argv = tuple(argv)
        self.calls.append(argv)
        assert timeout > 0
        if argv[0] == 'systemctl':
            if self.systemd == 'TIMEOUT':
                return 124, '', ''
            verb, unit = argv[1], argv[2]
            if verb == 'is-active':
                state = self.mode_unit if unit == fs.MODE_UNIT else self.systemd
                return (0 if state == 'active' else 3), state + '\n', ''
            if unit == fs.MODE_UNIT:
                if verb == 'start':
                    if self.mode_unit_rc:
                        return self.mode_unit_rc, '', 'mode manager start failed'
                    self.mode_unit = 'active'
                    return 0, '', ''
                if self.mode_unit_stop_rc:
                    # A failed or timed-out stop leaves the unit where it was.
                    return self.mode_unit_stop_rc, '', 'mode manager stop failed'
                self.mode_unit = self.mode_unit_after_stop
                return 0, '', ''
            if verb == 'start':
                if self.service_start_rc:
                    return self.service_start_rc, '', 'service start failed'
                self.systemd = 'active'
                self.spawn_launch()
                return 0, '', ''
            # `systemctl stop` is the real stop; the session still verifies absence afterwards, so by
            # default the processes survive here and that backstop is what the Down tests exercise.
            if self.service_stop_rc:
                return self.service_stop_rc, '', 'service stop failed'
            self.systemd = self.systemd_after_stop
            self.launch_pid_file = None  # ExecStop removes the pid file
            if self.unit_stop_clears_launch:
                self.procs = [row for row in self.procs if row['pgid'] != self.launch_pgid]
            return 0, '', ''
        if argv[0].endswith('start_hsmibot.sh'):
            if self.start_script_rc == 0:
                self.containers[fs.CONTAINER]['state'] = 'running'
                self.procs = [proc(1, ['sleep', 'infinity'])]
            return self.start_script_rc, '', ''
        assert argv[0] == 'docker' and argv[1] in DOCKER_COMMANDS, argv
        command = argv[1]
        if command == 'ps':
            if self.ps_fails:
                return 1, '', 'Cannot connect to the Docker daemon'
            return 0, ''.join('%s\t%s\t%s\n' % (c['id'], n, c['state']) for n, c in self.containers.items()), ''
        if command == 'inspect':
            if argv[3] == '{{.State.StartedAt}}':
                if self.start_inspect_fail:
                    return 1, '', 'inspect failed'
                return 0, self.start_times[argv[4]] + '\n', ''
            if argv[3] == '{{json .Mounts}}':
                return 0, json.dumps(self.mounts.get(argv[4], [])), ''
            _, item = self.by_id(argv[4])
            return (0, item['state'] + '\n', '') if item else (1, '', 'No such object')
        if command == 'start':
            self.by_id(argv[2])[1]['state'] = 'running'
            return 0, '', ''
        if command == 'stop':
            name, item = self.by_id(argv[-1])
            if name not in self.unstoppable:
                item['state'] = 'exited'
                if name == fs.CONTAINER:
                    self.procs = []
            return 0, '', ''
        if command == 'logs':
            if self.logs_fail:
                return 1, '', 'error'
            if '--timestamps' in argv:
                return 0, self.tail_logs.get(argv[-1], ''), ''
            if self.since_empty:
                return 0, '', ''
            return 0, self.logs.get(argv[-1], ''), ''
        assert self.containers[fs.CONTAINER]['state'] == 'running', argv
        assert fs.CONTAINER in argv and 'pkill' not in argv and 'rm' not in argv
        if '-d' in argv:
            # Nothing starts the launch with `docker exec -d` any more: the unit owns it.
            raise AssertionError('unexpected detached docker exec: ' + ' '.join(argv))
        if 'cat' in argv and fs.LAUNCH_PID in argv:
            # /tmp/hsmibot-full-launch.pid: written by the unit's ExecStart, removed by its ExecStop.
            if self.pid_file_unreadable or self.launch_pid_file is None:
                return 1, '', 'cat: no such file'
            return 0, '%s\n' % self.launch_pid_file, ''
        if 'kill' in argv:
            index = argv.index('kill')
            self.kill(argv[index + 1], [int(pid) for pid in argv[index + 2:]])
            return 0, '', ''
        if ' confirm-localization' in argv[-1]:
            if self.confirm_success:
                self.confirmed = True
                self.logs[fs.GATEWAY] = self.logs[fs.GATEWAY].replace(
                    'localization_ready=False', 'localization_ready=True')
                return 0, json.dumps(dict(success=True, message=' '.join(fs.LOCALIZATION_READY))), ''
            return 2, json.dumps(dict(success=False, message='LOCALIZATION_UNVERIFIED')), ''
        if argv[-1] == 'processes':
            if self.fail_processes:
                self.fail_processes -= 1
                return 1, '', ''
            return 0, json.dumps(dict(processes=self.procs)), ''
        if ' preflight ' in argv[-1]:
            self.preflight_map = argv[-1].split(' preflight ', 1)[1].split()[0]
            return 0, json.dumps(dict(checks=self.checks, media_capture_enabled=self.media_capture_enabled,
                                      media_capture_storage=dict(root='/capture-ssd/media', ssd_mount='/capture-ssd')
                                      if self.media_capture_enabled else None,
                                      start_pose_state=self.start_pose_state)), ''
        if ' runtime ' in argv[-1]:
            value = self.runtime(self)
            return (0, 'ros log noise\n' + json.dumps(value), '') if value is not None else (1, '', '')
        raise AssertionError(argv)

    def kill(self, sig, pids):
        for pid in pids:
            row = next((r for r in self.procs if r['pid'] == pid), None)
            if row is None or (pid in self.stubborn and sig != '-KILL'):
                continue
            if sig == '-INT' and row['argv'] == LAUNCH_ARGV:
                # launch shuts its children down, then exits; a stubborn child survives as an orphan.
                self.procs = [r for r in self.procs
                              if r['pid'] != pid and (r['ppid'] != pid or r['pid'] in self.stubborn)]
            else:
                self.procs = [r for r in self.procs if r['pid'] != pid]

    def launch_leader(self):
        """The running launch of either mode: after a switch the owned one is the MAPPING launch."""
        return next((r for r in self.procs if r['argv'] in (LAUNCH_ARGV, MAPPING_LAUNCH_ARGV)), None)


class FullSessionTestCase(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.tmp = Path(directory.name)
        self.now = 0.0
        self.out = io.StringIO()

    def advance(self, seconds):
        self.now += seconds

    def make(self, host, effects=None):
        session = fs.FullSession(run=host.run, state_dir=self.tmp / 'state',
                                 effects_env=effects or self.tmp / 'absent.env', repo=Path('/srv/repo'),
                                 clock=lambda: self.now, sleep=self.advance, out=self.out,
                                 registered_map=lambda: dict(host.registry),
                                 mode_dir=self.tmp / 'mode')
        session.stationary = lambda: host.stationary
        return session

    def record(self):
        path = self.tmp / 'state' / 'session.json'
        return json.loads(path.read_text()) if path.exists() else None

    def launch_env(self):
        """The capabilities robot-up froze for hsmibot-robot.service, as the unit would read them."""
        path = self.tmp / 'state' / 'launch.env'
        if not path.exists():
            return None
        values = {}
        for line in path.read_text().splitlines():
            if line and not line.startswith('#'):
                key, _, value = line.partition('=')
                values[key] = value
        return values

    def set_mode(self, mode, host=None):
        directory = self.tmp / 'mode'
        directory.mkdir(parents=True, exist_ok=True)
        (directory / 'mode').write_text(mode + '\n')
        if host is not None:
            host.mode = mode  # the unit reads the same file to pick its launch

    def mode_file(self):
        path = self.tmp / 'mode' / 'mode'
        return path.read_text().strip() if path.exists() else None

    def up(self, host, approved=True, timeout=60, effects=None):
        return self.make(host, effects).up(approved, timeout)

    def status(self, host):
        out = io.StringIO()
        session = self.make(host)
        session.out = out
        code = session.status(as_json=True)
        report = json.loads(out.getvalue())
        self.assertEqual(report['exit_code'], code)
        self.assertFalse(report['control_authorized'])
        return report


class ManagedMediaCaptureTests(FullSessionTestCase):
    def make(self, host, effects=None):
        session = super().make(host, effects)
        # This host boundary is exercised separately with real temporary directories/stat doubles.
        session.capture_mount_problems = lambda storage: getattr(host, 'media_mount_problems', [])
        return session

    def media_host(self):
        host = FakeHost()
        host.media_capture_enabled = True

        def runtime(current):
            value = healthy_runtime(confirmed=current.confirmed)
            value['nodes']['/robot_media_capture'] = 1
            value['ownership']['/media/capture/status'] = dict(publishers=['/robot_media_capture'], subscribers=[])
            value['text']['/media/capture/status'] = json.dumps(dict(
                schema_version='1.0', state='RUNNING', progress_age_seconds=0.5))
            return value
        host.runtime = runtime
        return host

    def test_managed_media_is_recorded_and_stopped_with_its_session(self):
        host = self.media_host()
        self.assertEqual(self.up(host), 0)
        self.assertTrue(self.record()['media_capture_enabled'])
        env = self.launch_env()
        self.assertEqual(env['HSMIBOT_CAPTURE_ENABLED'], 'true')
        self.assertEqual(env['HSMIBOT_CAPTURE_ROOT'], '/capture-ssd/media')
        self.assertEqual(env['HSMIBOT_CAPTURE_SSD_MOUNT'], '/capture-ssd')
        report = self.status(host)
        self.assertEqual(report['state'], 'WAITING_BACKEND')
        self.assertEqual(next(r for r in report['rows'] if r['name'] == 'media_capture')['status'], 'OK')
        self.assertEqual(self.make(host).down(), 0)
        self.assertFalse(any(fs.process_role(p['argv']) == 'media_capture' for p in host.procs))

    def test_standalone_media_remains_an_unmanaged_conflict(self):
        host = FakeHost()
        host.procs.append(proc(42, ['python3', '-m', 'robot_agent.media.node']))
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host)
        self.assertIn('media_capture(pid 42)', self.out.getvalue())
        self.assertEqual(host.mutations(), [])

    def test_bad_ssd_preflight_blocks_start_before_launch(self):
        host = self.media_host()
        next(c for c in host.checks if c['code'] == 'MEDIA_CAPTURE').update(ok=False, detail='SSD missing')
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host)
        self.assertIsNone(self.launch_env())
        self.assertEqual(host.mutations(), [])

    def test_host_system_disk_fallback_blocks_even_after_container_preflight_passes(self):
        host = self.media_host()
        host.media_mount_problems = ['MEDIA_HOST_SSD_UNVERIFIED']
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host)
        self.assertIsNone(self.launch_env())
        self.assertEqual(host.mutations(), [])

    def test_enabled_flag_is_frozen_in_launch_and_default_remains_disabled(self):
        host = FakeHost()
        self.assertEqual(self.up(host), 0)
        self.assertFalse(self.record()['media_capture_enabled'])
        self.assertEqual(self.launch_env()['HSMIBOT_CAPTURE_ENABLED'], 'false')
        self.assertFalse(any(r['name'] == 'media_capture' for r in self.status(host)['rows']))

    def test_heartbeat_failures_are_degraded_and_do_not_bypass_motion_gates(self):
        mutations = [
            lambda v: v['text'].__setitem__('/media/capture/status', '{bad json'),
            lambda v: v['text'].__setitem__('/media/capture/status', json.dumps(dict(
                schema_version='1.0', state='RUNNING', progress_age_seconds=121))),
            lambda v: v['text'].__setitem__('/media/capture/status', json.dumps(dict(
                schema_version='1.0', state='PAUSED_LOW_SPACE', progress_age_seconds=1))),
            lambda v: v['topics'].__setitem__('/media/capture/status', dict(count=0, age=None)),
            lambda v: v['ownership']['/media/capture/status'].update(publishers=['/wrong_node']),
            lambda v: v['nodes'].pop('/robot_media_capture'),
        ]
        host = self.media_host()
        self.assertEqual(self.up(host), 0)
        healthy = host.runtime
        for mutate in mutations:
            with self.subTest(mutation=mutate):
                def runtime(current):
                    value = healthy(current)
                    mutate(value)
                    return value
                host.runtime = runtime
                report = self.status(host)
                self.assertEqual(report['state'], 'DEGRADED')
                self.assertTrue(report['motion_ready'])
                self.assertFalse(report['subsystem_ready'])
                self.assertFalse(report['control_authorized'])
        host.runtime = healthy
        host.confirmed = False
        report = self.status(host)
        self.assertFalse(report['motion_ready'])

    def test_missing_worker_and_respawn_restore_capability(self):
        host = self.media_host()
        self.assertEqual(self.up(host), 0)
        process = next(p for p in host.procs if fs.process_role(p['argv']) == 'media_capture')
        host.procs.remove(process)
        self.assertEqual(self.status(host)['state'], 'DEGRADED')
        # ROS launch respawn inherits the same session group, with a new PID/ticks.
        host.procs.append(proc(process['pid'] + 100, process['argv'], pgid=process['pgid'], ppid=process['ppid']))
        self.assertEqual(self.status(host)['state'], 'WAITING_BACKEND')

    def test_down_escalates_owned_media_and_leaves_unmanaged_process_untouched(self):
        host = self.media_host()
        self.assertEqual(self.up(host), 0)
        owned = next(p for p in host.procs if fs.process_role(p['argv']) == 'media_capture')
        host.stubborn.add(owned['pid'])
        outsider = proc(42, ['python3', '-m', 'robot_agent.media.node'])
        host.procs.append(outsider)
        self.assertEqual(self.make(host).down(), 0)
        self.assertIn(outsider, host.procs)
        self.assertNotIn(owned, host.procs)
        killed = [a for a in host.calls if 'kill' in a]
        self.assertTrue(any('-KILL' in a and str(owned['pid']) in a for a in killed))
        self.assertFalse(any('42' in a for a in killed))

    def test_preflight_and_launch_use_private_env_by_path_not_credentials(self):
        host = self.media_host()
        env = self.tmp / 'effects.env'
        env.write_text('HSMIBOT_CAPTURE_ENABLED=true\nHSMIBOT_ROBOT_GATEWAY_KEY=synthetic-secret\n')
        env.chmod(0o600)
        self.assertEqual(self.up(host, effects=env), 0)
        probes = [a for a in host.calls if ' preflight ' in a[-1]]
        self.assertTrue(probes)
        self.assertTrue(all('--env-file' in a and str(env) in a for a in probes))
        self.assertNotIn('synthetic-secret', repr(host.calls) + self.out.getvalue())

    def test_duplicate_media_node_still_hits_existing_singleton_guard(self):
        host = self.media_host()
        self.assertEqual(self.up(host), 0)
        healthy = host.runtime
        def runtime(current):
            value = healthy(current)
            value['nodes']['/robot_media_capture'] = 2
            return value
        host.runtime = runtime
        report = self.status(host)
        self.assertEqual(report['state'], 'FAILED')
        self.assertFalse(report['motion_ready'])


class DockerLogFallbackTests(FullSessionTestCase):
    """The Pi Docker CLI can return no lines for --since despite fresh --tail logs."""

    @staticmethod
    def timestamped(message, when):
        return when.isoformat().replace('+00:00', 'Z') + ' ' + message + '\n'

    def test_recent_gateway_and_telemetry_logs_are_accepted(self):
        host = FakeHost()
        host.since_empty = True
        now = datetime.now(timezone.utc)
        host.tail_logs = {
            fs.GATEWAY: self.timestamped(READY_GATEWAY.strip(), now - timedelta(seconds=2)),
            fs.TELEMETRY: self.timestamped('TELEMETRY connected=True published=760 dropped=0',
                                            now - timedelta(seconds=5)),
        }
        session = self.make(host)
        gateway = session.gateway_report()
        telemetry = session.telemetry_report()
        self.assertTrue(gateway['fresh'])
        self.assertEqual((gateway['graph_ready'], gateway['mqtt_ready']), ('True', 'True'))
        self.assertEqual(telemetry['connected'], 'True')
        self.assertTrue(any(c[:3] == ('docker', 'logs', '--timestamps') for c in host.calls))
        self.assertTrue(any(c[:4] == ('docker', 'inspect', '-f', '{{.State.StartedAt}}') for c in host.calls))

    def test_small_tail_is_read_when_large_tail_only_has_stale_lines(self):
        host = FakeHost()
        host.since_empty = True
        now = datetime.now(timezone.utc)
        stale = self.timestamped('TELEMETRY connected=True published=5539 dropped=1', now - timedelta(hours=17))
        fresh = self.timestamped('TELEMETRY connected=True published=398 dropped=2', now - timedelta(seconds=4))
        original = host.run

        def run(argv, timeout, stdin=None):
            if tuple(argv[:3]) == ('docker', 'logs', '--timestamps'):
                return 0, (fresh if argv[4] == '20' else stale), ''
            return original(argv, timeout, stdin)
        session = fs.FullSession(run=run, state_dir=self.tmp / 'state', out=self.out)
        self.assertEqual(session.telemetry_report()['connected'], 'True')

    def test_full_status_uses_fresh_fallback_not_false_degraded(self):
        host = FakeHost()
        self.assertEqual(self.up(host), 0)
        host.since_empty = True
        now = datetime.now(timezone.utc)
        host.tail_logs = {
            fs.GATEWAY: self.timestamped(READY_GATEWAY.strip(), now - timedelta(seconds=2)),
            fs.TELEMETRY: self.timestamped('TELEMETRY connected=True published=760 dropped=0',
                                            now - timedelta(seconds=3)),
        }
        report = self.status(host)
        self.assertEqual(report['state'], 'MOTION_BLOCKED')
        rows = {row['name']: row for row in report['rows']}
        self.assertEqual(rows['gateway']['status'], 'OK')
        self.assertEqual(rows['telemetry']['status'], 'OK')

    def test_docker_nanosecond_timestamps_are_accepted_on_python_3_10(self):
        def nano(when, digits):  # RFC3339Nano: --timestamps prints 9 digits, StartedAt trims trailing zeros
            return when.strftime('%Y-%m-%dT%H:%M:%S.') + ('%06d987' % when.microsecond)[:digits] + 'Z'
        now = datetime.now(timezone.utc)
        for digits in (9, 8, 5):
            with self.subTest(digits=digits):
                host = FakeHost()
                host.since_empty = True
                host.start_times[fs.GATEWAY] = nano(now - timedelta(minutes=1), digits)
                host.tail_logs[fs.GATEWAY] = nano(now - timedelta(seconds=2), 9) + ' ' + READY_GATEWAY.strip() + '\n'
                self.assertTrue(self.make(host).gateway_report()['fresh'])
        self.assertEqual(fs._docker_time('2026-11-04T12:44:24.123456789Z'),
                         fs._docker_time('2026-11-04T12:44:24.123456+00:00'))
        for invalid in ('2026-11-04T12:44:24.1234567890Z', '2026-11-04T12:44:24', '2026-11-04 12:44:24Z'):
            self.assertIsNone(fs._docker_time(invalid))

    def test_old_logs_cannot_claim_readiness(self):
        host = FakeHost()
        host.since_empty = True
        old = datetime.now(timezone.utc) - timedelta(minutes=2)
        host.tail_logs = {
            fs.GATEWAY: self.timestamped(READY_GATEWAY.strip(), old),
            fs.TELEMETRY: self.timestamped('TELEMETRY connected=True published=1 dropped=0', old),
        }
        session = self.make(host)
        self.assertFalse(session.gateway_report()['fresh'])
        self.assertEqual(session.telemetry_report(), {})

    def test_previous_container_start_logs_cannot_claim_readiness(self):
        host = FakeHost()
        host.since_empty = True
        now = datetime.now(timezone.utc)
        # Fresh relative to the wall clock, but older than the current container instance.
        before_start = now - timedelta(seconds=10)
        host.start_times[fs.GATEWAY] = (now - timedelta(seconds=2)).isoformat()
        host.tail_logs[fs.GATEWAY] = self.timestamped(READY_GATEWAY.strip(), before_start)
        self.assertFalse(self.make(host).gateway_report()['fresh'])

    def test_invalid_timestamp_or_future_or_unverifiable_start_fails_closed(self):
        host = FakeHost()
        host.since_empty = True
        now = datetime.now(timezone.utc)
        host.tail_logs[fs.GATEWAY] = ('NOT_A_DATE ' + READY_GATEWAY +
                                      self.timestamped(READY_GATEWAY.strip(), now + timedelta(minutes=1)))
        self.assertFalse(self.make(host).gateway_report()['fresh'])
        host.tail_logs[fs.GATEWAY] = self.timestamped(READY_GATEWAY.strip(), now)
        host.start_inspect_fail = True
        self.assertTrue(self.make(host).gateway_report().get('unavailable'))

    def test_tail_docker_failure_fails_closed(self):
        host = FakeHost()
        host.since_empty = True
        original_run = host.run
        def run(argv, timeout, stdin=None):
            if tuple(argv[:3]) == ('docker', 'logs', '--timestamps'):
                return 1, '', 'timeout'
            return original_run(argv, timeout, stdin)
        session = fs.FullSession(run=run, state_dir=self.tmp / 'state', out=self.out)
        self.assertTrue(session.gateway_report().get('unavailable'))


class PreflightTests(FullSessionTestCase):
    def test_without_approval_subsystems_start_but_the_measured_start_is_not_asserted(self):
        host = FakeHost()
        self.up(host, approved=False)
        # Every configured subsystem comes up, in the same order as an attended session.
        self.assertEqual(host.mutations(), [
            ('systemctl', 'start', fs.SYSTEMD_UNIT),
            ('systemctl', 'start', fs.MODE_UNIT),
            ('docker', 'start', GW_ID),
            ('docker', 'start', TM_ID),
        ])
        self.assertIsNotNone(self.record())
        text = self.out.getvalue()
        self.assertIn('PREFLIGHT_PASS', text)
        # Starting subsystems is never motion authorization.
        self.assertIn('LOCALIZATION_NOT_ASSERTED', text)
        self.assertNotIn('LOCALIZATION_CONFIRM_ACCEPTED', text)
        for call in host.calls:
            joined = ' '.join(call)
            for forbidden in ('initialpose', 'topic pub', 'lifecycle set', 'authority'):
                self.assertNotIn(forbidden, joined)

    def test_current_pi_stationary_nav2_and_foxglove_are_detected_and_never_overlaid(self):
        host = FakeHost()
        host.procs += [proc(40, STATIONARY_ARGV), proc(41, ['/x/sllidar_node', '--ros-args'], pgid=40),
                       proc(60, NAV2_ARGV), proc(61, ['/opt/ros/humble/lib/rclcpp_components/component_container_isolated'], pgid=60),
                       proc(80, FOXGLOVE_ARGV)]
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host)
        text = self.out.getvalue()
        for role in ('launch:hsmibot_stationary.launch.py', 'launch:hsmibot_registered_map.launch.py',
                     'foxglove_bridge', 'lidar', 'nav2'):
            self.assertIn(role, text)
        self.assertEqual(host.mutations(), [])
        self.assertIsNone(self.record())
        self.assertEqual(self.status(host)['state'], 'CONFLICT')

    def test_unmanaged_gateway_systemd_or_stationary_owner_block(self):
        cases = (
            ('container', lambda host: host.containers[fs.GATEWAY].update(state='running'), 'UNMANAGED_CONTAINER_RUNNING'),
            ('c8', lambda host: host.containers.update({'hsmibot-c8-mqtt-gateway': dict(id='d' * 64, state='running')}),
             'hsmibot-c8-mqtt-gateway'),
            ('systemd', lambda host: setattr(host, 'systemd', 'active'), 'SYSTEMD_FULL_SERVICE_ACTIVE'),
            ('stationary', lambda host: setattr(host, 'stationary', 'ACTIVE'), 'ROBOT_STATIONARY_SESSION_ACTIVE'),
        )
        for name, change, code in cases:
            with self.subTest(name):
                host = FakeHost()
                change(host)
                self.out = io.StringIO()
                with self.assertRaises(fs.Refused):
                    self.up(host)
                self.assertIn(code, self.out.getvalue())
                self.assertEqual(host.mutations(), [])

    def test_failed_in_container_checks_block_before_any_start(self):
        host = FakeHost()
        checks = {c['code']: c for c in host.checks}
        checks['NO_TMP_OVERLAY'].update(ok=False, detail='/tmp/rf2o-robust-install')
        checks['MAP_AND_START'].update(ok=False, detail='map_apartment_20261104.yaml START_POSE_UNCONFIGURED')
        with self.assertRaises(fs.Refused):
            self.up(host)
        self.assertIn('NO_TMP_OVERLAY: /tmp/rf2o-robust-install', self.out.getvalue())
        self.assertIn('START_POSE_UNCONFIGURED', self.out.getvalue())
        self.assertEqual(host.mutations(), [])

    # V3-1: the in-container result must be exactly the required check set.
    def test_preflight_result_must_be_complete_unique_and_well_formed(self):
        def checks(host):
            return host.checks
        cases = (
            ('empty', lambda c: c.clear(), 'INCOMPLETE: missing ' + ','.join(full_probe.PREFLIGHT_CHECKS)),
            ('missing one', lambda c: c.pop(4), 'INCOMPLETE: missing RF2O_ROBUST_INSTALLED'),
            ('duplicate', lambda c: c.append(dict(c[0])), 'INCOMPLETE: duplicate ROS_HUMBLE'),
            ('unexpected', lambda c: c.append(dict(code='EXTRA', ok=True, detail='ok')), 'INCOMPLETE: unexpected EXTRA'),
            ('string ok', lambda c: c[0].update(ok='true'), 'INVALID'),
            ('extra key', lambda c: c[0].update(note='x'), 'INVALID'),
            ('not a dict', lambda c: c.append('ROS_HUMBLE'), 'INVALID'),
        )
        for name, change, code in cases:
            with self.subTest(name):
                host = FakeHost()
                change(checks(host))
                self.out = io.StringIO()
                with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
                    self.up(host)
                self.assertIn('IN_CONTAINER_PREFLIGHT_' + code, self.out.getvalue())
                self.assertEqual(host.mutations(), [])
        host = FakeHost()
        host.checks = None
        with self.assertRaises(fs.Refused):
            self.up(host)
        self.assertIn('IN_CONTAINER_PREFLIGHT_INVALID', self.out.getvalue())

    def test_incomplete_preflight_after_starting_the_container_rolls_it_back(self):
        host = FakeHost(ros_state='exited')
        host.checks = [c for c in host.checks if c['code'] != 'DEVICES']
        self.assertEqual(self.up(host), 3)
        self.assertIn('IN_CONTAINER_PREFLIGHT_INCOMPLETE: missing DEVICES', self.out.getvalue())
        self.assertIsNone(self.launch_env())
        self.assertEqual(host.containers[fs.CONTAINER]['state'], 'exited')
        self.assertIsNone(self.record())

    def test_missing_gateway_container_or_mismatched_checkout_block(self):
        host = FakeHost()
        del host.containers[fs.GATEWAY]
        with self.assertRaises(fs.Refused):
            self.up(host)
        self.assertIn('GATEWAY_CONTAINER_MISSING', self.out.getvalue())
        host = FakeHost()
        host.mounts[fs.GATEWAY][0]['Source'] = '/home/other/checkout/ros2_ws/src/robot_mqtt_gateway'
        with self.assertRaises(fs.Refused):
            self.up(host)
        self.assertIn('GATEWAY_MOUNT_MISMATCH', self.out.getvalue())

    def test_missing_telemetry_container_blocks_full_start(self):
        host = FakeHost()
        del host.containers[fs.TELEMETRY]
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host)
        self.assertIn('TELEMETRY_CONTAINER_MISSING', self.out.getvalue())
        self.assertEqual(host.mutations(), [])

    def test_gateway_start_map_and_secret_mounts_are_exact_and_fail_closed(self):
        destinations = (fs.WS + '/src/navigation/config', fs.WS + '/src/slam/maps',
                        '/run/mqtt/gateway.full.json', '/run/mqtt/robot-password',
                        '/run/mqtt/fastdds-udp-only.xml', '/run/mqtt/broker-ca.pem',
                        '/var/lib/hsmibot-mqtt')
        for destination in destinations:
            with self.subTest(destination=destination):
                host = FakeHost()
                host.mounts[fs.GATEWAY] = [m for m in host.mounts[fs.GATEWAY]
                                           if m['Destination'] != destination]
                self.out = io.StringIO()
                with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
                    self.up(host)
                self.assertIn('GATEWAY_', self.out.getvalue())
                self.assertEqual(host.mutations(), [])
        host = FakeHost()
        next(m for m in host.mounts[fs.GATEWAY]
             if m['Destination'] == fs.WS + '/src/navigation/config')['RW'] = True
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host)
        self.assertIn('GATEWAY_MOUNT_MISMATCH', self.out.getvalue())

    def test_existing_session_is_never_duplicated(self):
        host = FakeHost()
        self.assertEqual(self.up(host), 0)
        before = list(host.calls)
        with self.assertRaisesRegex(fs.Refused, 'MANAGED_SESSION_EXISTS'):
            self.up(host)
        self.assertEqual(host.calls, before)

    def test_effects_env_is_passed_by_path_only_when_private(self):
        env = self.tmp / 'effects.env'
        env.write_text('HSMIBOT_STREAM_PORT=8081\n')
        env.chmod(0o644)
        host = FakeHost()
        with self.assertRaises(fs.Refused):
            self.up(host, effects=env)
        self.assertIn('EFFECTS_ENV_MUST_BE_PRIVATE', self.out.getvalue())
        env.chmod(0o600)
        self.assertEqual(self.up(host, effects=env), 0)
        # Passed to the unit by path, never inlined, so its 0600 contents stay out of the session record.
        self.assertEqual(self.launch_env()['HSMIBOT_EFFECTS_ENV'], str(env))


class LaunchUnitContractTests(FullSessionTestCase):
    """hsmibot-robot.service is the launch owner, so the capabilities robot-up froze must be in its
    ExecStart. These assertions used to cover full_session's own `docker exec`; they move with the
    behaviour rather than disappearing with it."""

    def setUp(self):
        super().setUp()
        self.launch_sh = (Path(fs.__file__).resolve().parents[2] / 'ops/bringup/hsmibot-launch.sh').read_text()
        self.common_sh = (Path(fs.__file__).resolve().parents[2] / 'ops/bringup/common.sh').read_text()

    def test_the_unit_launches_the_same_capabilities_the_session_froze(self):
        self.assertIn('camera:=true vision:=$VISION', self.launch_sh)
        self.assertIn('VISION=true\n[ "$LAUNCH" = "$MAPPING_LAUNCH" ] && VISION=false', self.launch_sh)
        self.assertIn('echo \\$\\$ > $LAUNCH_PID', self.launch_sh)
        for flag in ('ROS_DOMAIN_ID=0', 'ROS_LOCALHOST_ONLY=0', 'RMW_IMPLEMENTATION=rmw_fastrtps_cpp',
                     'need_compile=False', '-u ubuntu'):
            self.assertIn(flag, self.launch_sh)
        # The Aurora overlay is optional but must be sourced when present, as the session did.
        self.assertIn('/home/ubuntu/deptrum_ws/install/setup.bash', self.launch_sh)
        self.assertIn('/home/ubuntu/ros2_ws/install/setup.bash', self.launch_sh)
        # A mode switch relaunches through this same path, so capture and effects travel with it.
        self.assertIn('HSMIBOT_CAPTURE_ENABLED', self.launch_sh)
        self.assertIn('HSMIBOT_CAPTURE_ROOT', self.launch_sh)
        self.assertIn('--env-file', self.launch_sh)
        self.assertIn('HSMIBOT_EFFECTS_ENV', self.launch_sh)

    def test_the_launch_leads_its_own_process_group_in_the_foreground(self):
        # setsid gives robot-down a process group to clean up; --wait keeps the service foreground, so
        # the launch exiting still ends the unit and lets a mode switch relaunch it.
        self.assertIn('setsid --wait bash -c', self.launch_sh)

    def test_the_unit_refuses_to_start_without_a_session(self):
        # No boot start, no stray `systemctl start`: the session file robot-up writes is mandatory.
        self.assertIn('HSMIBOT_NO_MANAGED_SESSION', self.launch_sh)
        self.assertIn('exit 78', self.launch_sh)
        self.assertIn('[ ! -f "$SESSION_ENV" ] || [ -L "$SESSION_ENV" ]', self.launch_sh)
        # The session file lives in the session's own /tmp directory, which a reboot clears.
        self.assertIn('/tmp/hsmibot-full-$(id -u)/launch.env', self.common_sh)
        self.assertEqual(fs.SESSION_ENV_NAME, 'launch.env')

    def test_the_unit_follows_the_mode_manager_for_which_launch_to_run(self):
        self.assertIn('LAUNCH=$(mode_launch)', self.launch_sh)
        self.assertIn('hsmibot_mapping.launch.py', self.common_sh)

    def test_neither_unit_is_enabled_at_boot(self):
        install = (Path(fs.__file__).resolve().parents[2] / 'ops/bringup/install.sh').read_text()
        self.assertNotIn('systemctl enable', install)
        self.assertIn('systemctl disable hsmibot-robot.service hsmibot-mode-manager.service', install)
        # The operator drives the two units without sudo, and only these verbs on only these units.
        self.assertIn('org.freedesktop.systemd1.manage-units', install)
        for verb in ('"start"', '"stop"', '"restart"'):
            self.assertIn(verb, install)
        self.assertNotIn('"enable"', install)

    def test_restart_always_is_what_relaunches_a_mode_switch(self):
        unit = (Path(fs.__file__).resolve().parents[2]
                / 'ops/bringup/systemd/hsmibot-robot.service').read_text()
        self.assertIn('Restart=always', unit)
        # A refused start (no session, exit 78) is final, not retried into the start limit.
        self.assertIn('RestartPreventExitStatus=78', unit)
        launch = (Path(fs.__file__).resolve().parents[2] / 'ops/bringup/hsmibot-launch.sh').read_text()
        self.assertIn('exit 78', launch)
        self.assertNotIn('WantedBy=multi-user.target\nWantedBy', unit)
        self.assertIn('ExecStop=', unit)


class ModeSwitchAndRebootTests(FullSessionTestCase):
    """The Mode Manager switches modes through the owning unit, and a reboot starts nothing."""

    def started(self):
        path = self.tmp / 'state' / 'session.json'
        if path.exists():
            path.unlink()  # each scenario opens its own session
        host = FakeHost(mode_path=self.tmp / 'mode' / 'mode')
        self.assertEqual(self.up(host), 0)
        host.calls.clear()
        self.out = io.StringIO()
        return host

    def mode_manager_switch(self, host, target):
        """What the Mode Manager does: write the mode, stop the launch, let Restart=always relaunch.

        It never starts anything itself (ops/robot_ops/mode_manager.py `_switch`), which is exactly
        why the unit has to be the owner.
        """
        self.set_mode(target, host)
        host.procs = [row for row in host.procs if row['pgid'] != host.launch_pgid]
        host.spawn_launch(MAPPING_LAUNCH_ARGV if target == 'MAPPING' else LAUNCH_ARGV)

    def test_a_mode_switch_keeps_one_owner_and_robot_down_still_stops_it(self):
        host = self.started()
        self.mode_manager_switch(host, 'MAPPING')
        report = self.status(host)
        self.assertEqual(report['mode'], 'MAPPING')
        self.assertEqual(report['launch_owner'], fs.SYSTEMD_UNIT)
        rows = {r['name']: r for r in report['rows']}
        self.assertEqual(rows['conflicts']['detail'], 'none', 'a relaunch in MAPPING is not a second owner')
        # The MAPPING launch is the owned process now, so robot-down stops that one.
        self.assertEqual(self.make(host).down(), 0)
        self.assertEqual(host.systemd, 'inactive')
        self.assertIsNone(self.record())
        self.assertIsNone(self.launch_env())

    def test_the_relaunched_mapping_launch_is_recognised_as_the_owned_process(self):
        host = self.started()
        self.mode_manager_switch(host, 'MAPPING')
        session = self.make(host)
        found = session._launch_processes()
        self.assertEqual([fs.process_role(r['argv']) for r in found],
                         ['launch:' + fs.MAPPING_LAUNCH_FILE])
        # And switching back is recognised just the same.
        self.mode_manager_switch(host, 'NAVIGATION')
        self.assertEqual([fs.process_role(r['argv']) for r in self.make(host)._launch_processes()],
                         ['launch:' + fs.LAUNCH_FILE])

    def test_a_mode_switch_never_needs_a_second_launch_mechanism(self):
        """The Mode Manager's switch runs only the stop script; the relaunch is the unit's own."""
        manager = (Path(fs.__file__).resolve().parents[2] / 'ops/robot_ops/mode_manager.py').read_text()
        self.assertIn("commands = [[self.bringup / 'hsmibot-stop-launch.sh']]", manager)
        self.assertNotIn('docker exec -d', manager)
        self.assertNotIn('full_session', manager)

    def test_a_relaunch_is_adopted_but_a_reused_pid_never_is(self):
        """The discriminator is the pid: systemd's relaunch is a new process, pid reuse is not."""
        host = self.started()
        before = self.record()['launch']['pid']
        self.mode_manager_switch(host, 'MAPPING')
        self.status(host)
        after = self.record()['launch']
        self.assertNotEqual(after['pid'], before, 'the relaunch is a different process')
        # Same pid, different start time: pid reuse, which must never be adopted.
        host = self.started()
        recorded = self.record()['launch']
        host.launch_leader()['ticks'] += 1
        session = self.make(host)
        session.reconcile_launch(self.record(), host.procs)
        self.assertEqual(self.record()['launch'], recorded, 'a reused pid is not this session\'s launch')

    def test_a_launch_the_unit_did_not_start_is_never_adopted(self):
        """The gap the circumstantial checks left: a launch started by hand inside the container.

        The unit is up, the old launch is gone and this is the only one left, so every other condition
        holds. Only the unit's own PID file distinguishes it, and without that match nothing is adopted
        and nothing is signalled.
        """
        host = self.started()
        recorded = self.record()['launch']
        # The unit's launch is gone; something else started one and the unit never recorded it.
        host.procs = [row for row in host.procs if row['pgid'] != host.launch_pgid]
        host.spawn_launch()
        host.launch_pid_file = recorded['pid']  # the unit still claims the launch it started
        session = self.make(host)
        session.reconcile_launch(self.record(), host.procs)
        self.assertEqual(self.record()['launch'], recorded, 'a foreign launch is not this session\'s')
        rows = {r['name']: r for r in self.status(host)['rows']}
        self.assertNotEqual(rows['conflicts']['detail'], 'none', 'it is reported, not adopted')
        # robot-down stops only what this session started and never signals the foreign launch, which
        # keeps running. robot-status then reports it as unmanaged runtime rather than claiming success.
        leader = host.launch_leader()['pid']
        self.assertEqual(self.make(host).down(), 0)
        self.assertFalse([c for c in host.calls if 'kill' in c], 'the foreign launch is never signalled')
        self.assertTrue(any(row['pid'] == leader for row in host.procs), 'it is left running')
        after = self.status(host)
        self.assertEqual((after['state'], after['exit_code']), ('CONFLICT', 3))

    def test_adoption_fails_closed_when_the_unit_cannot_prove_which_launch_it_started(self):
        for name, break_proof in (
            ('pid file unreadable', lambda h: setattr(h, 'pid_file_unreadable', True)),
            ('pid file absent', lambda h: setattr(h, 'launch_pid_file', None)),
        ):
            with self.subTest(name):
                host = self.started()
                recorded = self.record()['launch']
                self.mode_manager_switch(host, 'MAPPING')
                break_proof(host)
                self.make(host).reconcile_launch(self.record(), host.procs)
                self.assertEqual(self.record()['launch'], recorded,
                                 'no proof means no adoption, never a guess')

    def test_a_proven_relaunch_is_adopted(self):
        host = self.started()
        before = self.record()['launch']['pid']
        self.mode_manager_switch(host, 'MAPPING')
        self.assertEqual(host.launch_pid_file, host.launch_leader()['pid'],
                         'the unit recorded the launch it started')
        self.make(host).reconcile_launch(self.record(), host.procs)
        self.assertEqual(self.record()['launch']['pid'], host.launch_leader()['pid'])
        self.assertNotEqual(self.record()['launch']['pid'], before)

    def test_a_pid_file_naming_a_process_that_is_not_a_launch_is_not_proof(self):
        host = self.started()
        recorded = self.record()['launch']
        self.mode_manager_switch(host, 'MAPPING')
        # A stale or wrong claim must not be stretched onto whichever launch happens to be running.
        host.launch_pid_file = 999999
        self.make(host).reconcile_launch(self.record(), host.procs)
        self.assertEqual(self.record()['launch'], recorded)

    def test_an_ambiguous_second_launch_is_never_adopted(self):
        host = self.started()
        recorded = self.record()['launch']
        host.spawn_launch(MAPPING_LAUNCH_ARGV)  # two launches: which one is owned is unknowable
        session = self.make(host)
        session.reconcile_launch(self.record(), host.procs)
        self.assertEqual(self.record()['launch'], recorded)
        rows = {r['name']: r for r in self.status(host)['rows']}
        self.assertNotEqual(rows['conflicts']['detail'], 'none')

    def test_nothing_is_adopted_under_a_unit_this_session_does_not_own(self):
        host = self.started()
        path = self.tmp / 'state' / 'session.json'
        record = json.loads(path.read_text())
        del record['launch_owner']
        recorded = record['launch']
        path.write_text(json.dumps(record))
        self.mode_manager_switch(host, 'MAPPING')
        self.make(host).reconcile_launch(json.loads(path.read_text()), host.procs)
        self.assertEqual(json.loads(path.read_text())['launch'], recorded)

    def test_a_new_session_starts_in_navigation_even_after_a_mapping_session(self):
        """The mode file is persistent, but robot-up waits for FULL Navigation readiness.

        Left at MAPPING, the unit would relaunch slam_toolbox while robot-up waited for Nav2, so the
        session would time out and roll back. A new session is a NAVIGATION session.
        """
        host = self.started()
        self.mode_manager_switch(host, 'MAPPING')
        self.assertEqual(self.make(host).down(), 0)
        self.assertEqual(self.mode_file(), 'MAPPING', 'the Mode Manager owns this file; down leaves it')
        host = self.started()           # a new robot-up, with MAPPING still recorded on disk
        self.assertEqual(self.mode_file(), 'NAVIGATION')
        self.assertEqual(self.status(host)['mode'], 'NAVIGATION')
        self.assertEqual([fs.process_role(r['argv']) for r in self.make(host)._launch_processes()],
                         ['launch:' + fs.LAUNCH_FILE])

    def test_the_mode_reset_survives_a_reboot_that_left_mapping_recorded(self):
        # A reboot clears /tmp (session, launch.env) but not /var/lib/hsmibot-mode/mode.
        self.set_mode('MAPPING')
        host = FakeHost(mode_path=self.tmp / 'mode' / 'mode')
        self.assertEqual(self.up(host), 0)
        self.assertEqual(self.mode_file(), 'NAVIGATION')
        self.assertEqual([fs.process_role(r['argv']) for r in self.make(host)._launch_processes()],
                         ['launch:' + fs.LAUNCH_FILE])

    def test_the_reset_touches_only_the_mode_file(self):
        """Mapping Studio data is the Mode Manager's; robot-up resets the mode and nothing else."""
        self.set_mode('MAPPING')
        directory = self.tmp / 'mode'
        (directory / 'requests').mkdir(parents=True, exist_ok=True)
        (directory / 'pending-maps').mkdir(parents=True, exist_ok=True)
        keep = {
            directory / 'status.json': '{"mode":"MAPPING","state":"ACTIVE"}',
            directory / 'restarts.json': '[1.0]',
            directory / 'processed.json': '{}',
            directory / 'requests/a.json': '{"operation":"SAVE_MAP"}',
            directory / 'pending-maps/home_1.pgm': 'unsaved map bytes',
            directory / 'pending-maps/home_1.yaml': 'image: home_1.pgm',
        }
        for path, text in keep.items():
            path.write_text(text)
        host = FakeHost(mode_path=directory / 'mode')
        self.assertEqual(self.up(host), 0)
        self.assertEqual(self.mode_file(), 'NAVIGATION')
        for path, text in keep.items():
            self.assertTrue(path.exists(), '%s was removed' % path.name)
            self.assertEqual(path.read_text(), text, '%s was rewritten' % path.name)

    def test_a_mode_manager_already_running_is_a_duplicate_owner(self):
        """It can stop the launch mid-bringup, so robot-up refuses rather than racing it."""
        host = FakeHost()
        host.mode_unit = 'active'
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host)
        self.assertIn('MODE_MANAGER_ACTIVE_WITHOUT_SESSION', self.out.getvalue())
        self.assertEqual(host.mutations(), [])
        self.assertIsNone(self.record())
        self.assertEqual(self.mode_file(), None, 'a refused preflight changes nothing')

    def test_an_unwritable_mode_file_blocks_instead_of_launching_the_wrong_mode(self):
        self.set_mode('MAPPING')
        path = self.tmp / 'mode' / 'mode'
        path.chmod(0o444)
        (self.tmp / 'mode').chmod(0o555)
        self.addCleanup(lambda: (self.tmp / 'mode').chmod(0o755))
        host = FakeHost(mode_path=path)
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host)
        self.assertIn('MODE_RESET_FAILED', self.out.getvalue())
        self.assertEqual(host.mutations(), [], 'nothing starts in a mode readiness cannot verify')

    def test_a_navigation_mode_file_is_left_exactly_as_it_is(self):
        self.set_mode('NAVIGATION')
        before = (self.tmp / 'mode' / 'mode').read_bytes()
        host = FakeHost()
        self.assertEqual(self.up(host), 0)
        self.assertEqual((self.tmp / 'mode' / 'mode').read_bytes(), before)

    def test_after_a_reboot_nothing_runs_and_the_unit_cannot_start_itself(self):
        # A reboot clears /tmp: no session record and no launch.env, so there is nothing to relaunch.
        host = FakeHost(ros_state='exited')
        host.systemd, host.mode_unit = 'inactive', 'inactive'
        self.assertIsNone(self.record())
        self.assertIsNone(self.launch_env())
        report = self.status(host)
        self.assertEqual((report['state'], report['exit_code']), ('STOPPED', 4))
        self.assertFalse(report['managed_session'])
        self.assertIsNone(report['launch_owner'])
        # robot-down after a reboot stops nothing and never reports a false cleanup.
        session = self.make(host)
        self.assertEqual(session.down(), 0)
        self.assertIn('NO_MANAGED_SESSION; nothing to stop', self.out.getvalue())
        self.assertEqual(host.mutations(), [])

    def test_a_unit_left_running_across_a_reboot_blocks_instead_of_being_adopted(self):
        # Docker restarts containers unless-stopped, and a wrongly enabled unit would come back too.
        host = FakeHost()
        host.systemd = 'active'
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host)
        self.assertIn('SYSTEMD_FULL_SERVICE_ACTIVE', self.out.getvalue())
        self.assertEqual(host.mutations(), [], 'nothing is started on top of another owner')
        self.assertIsNone(self.record())
        self.assertIsNone(self.launch_env())


class StartupTests(FullSessionTestCase):
    def test_approved_up_starts_once_in_order_and_waits_stationary(self):
        host = FakeHost()
        self.assertEqual(self.up(host), 0)
        # One owner: the launch is started by its unit, then the Mode Manager, then the containers.
        self.assertEqual(host.mutations(), [
            ('systemctl', 'start', fs.SYSTEMD_UNIT),
            ('systemctl', 'start', fs.MODE_UNIT),
            ('docker', 'start', GW_ID),
            ('docker', 'start', TM_ID),
        ])
        # Nothing starts the launch behind the unit's back.
        self.assertFalse([c for c in host.calls if c[0] == 'docker' and '-d' in c])
        record = self.record()
        self.assertEqual(record['launch_owner'], 'systemd')
        self.assertTrue(record['mode_manager'])
        self.assertEqual(record['launch']['pid'], host.launch_leader()['pid'])
        self.assertEqual(record['containers'], {fs.GATEWAY: GW_ID, fs.TELEMETRY: TM_ID})
        self.assertFalse(record['ros_container']['started_by_session'])
        self.assertIn('LOCALIZATION_CONFIRM_ACCEPTED', self.out.getvalue())
        self.assertIn('FULL state: WAITING_BACKEND', self.out.getvalue())
        self.assertIn('READY_IDLE at zero', self.out.getvalue())

    def test_startup_never_creates_containers_publishes_goals_or_grants_motor_authority(self):
        host = FakeHost()
        self.up(host)
        for call in host.calls:
            text = ' '.join(call)
            for forbidden in (' create ', ' run ', ' rm ', 'compose', ' update ',
                              'lifecycle set', 'topic pub', 'initialpose', 'authority', 'robot-password'):
                self.assertNotIn(forbidden, ' %s ' % text)
        confirmations = [call for call in host.calls if ' confirm-localization' in call[-1]]
        self.assertEqual(len(confirmations), 1)
        self.assertFalse(any('/full/execution_lease' in ' '.join(call) for call in host.calls))

    def test_localization_confirmation_failure_keeps_stack_motion_blocked(self):
        host = FakeHost()
        host.confirm_success = False
        self.assertEqual(self.up(host), 0)
        self.assertIn('LOCALIZATION_NOT_VERIFIED', self.out.getvalue())
        self.assertIn('FULL state: MOTION_BLOCKED', self.out.getvalue())
        self.assertIsNotNone(self.record())

    def test_stopped_container_is_started_checked_inside_then_owned(self):
        host = FakeHost(ros_state='exited')
        self.assertEqual(self.up(host), 0)
        self.assertEqual(host.mutations()[0], ('/srv/repo/start_hsmibot.sh',))
        preflight = next(i for i, c in enumerate(host.calls) if ' preflight ' in c[-1])
        launch = host.calls.index(('systemctl', 'start', fs.SYSTEMD_UNIT))
        self.assertLess(preflight, launch, 'the in-container preflight runs before the unit is started')
        self.assertTrue(self.record()['ros_container']['started_by_session'])

    def test_readiness_waits_for_nav2_autostart(self):
        host = FakeHost()
        polls = []

        def runtime(_host):
            polls.append(1)
            value = healthy_runtime()
            if len(polls) < 3:
                value['lifecycle']['bt_navigator'] = 'inactive'
            return value
        host.runtime = runtime
        self.assertEqual(self.up(host), 0)
        self.assertIn('waiting: nav2', self.out.getvalue())

    def test_transient_process_scan_failure_is_not_a_launch_exit(self):
        host = FakeHost()
        polls = []

        def runtime(current):
            polls.append(1)
            if len(polls) == 1:
                current.fail_processes = 1
                return None
            return healthy_runtime()
        host.runtime = runtime
        self.assertEqual(self.up(host), 0)
        self.assertNotIn('ROBOT_UP_FAILED', self.out.getvalue())

    def test_camera_failure_is_degraded_not_ready_and_keeps_session(self):
        host = FakeHost()

        def runtime(_host):
            value = healthy_runtime()
            value['topics']['/aurora/rgb/image_raw'] = dict(count=0, age=None)
            return value
        host.runtime = runtime
        self.assertEqual(self.up(host), 1)
        self.assertIn('FULL state: DEGRADED', self.out.getvalue())
        self.assertIsNotNone(self.record())
        self.assertNotIn('LOCAL_READY: sensors', self.out.getvalue())

    def test_gateway_without_broker_is_local_ready(self):
        host = FakeHost()
        host.logs[fs.GATEWAY] = READY_GATEWAY.replace('mqtt_ready=True', 'mqtt_ready=False')
        self.assertEqual(self.up(host), 1)
        self.assertIn('FULL state: LOCAL_READY', self.out.getvalue())

    def test_blocked_gateway_reports_its_code(self):
        host = FakeHost()
        host.logs[fs.GATEWAY] = 'FULL_NAVIGATION_BLOCKED: FULL_OWNER_ALREADY_RUNNING\n'
        self.assertEqual(self.up(host), 1)
        self.assertIn('GATEWAY_NOT_REPORTING FULL_OWNER_ALREADY_RUNNING', self.out.getvalue())


class RollbackTests(FullSessionTestCase):
    def test_launch_exit_rolls_back_without_starting_gateway(self):
        host = FakeHost()

        def runtime(current):
            # The launch and its children exit; the graph probe meanwhile sees nothing.
            current.procs = [r for r in current.procs if r['pgid'] == r['pid'] and r['argv'] != LAUNCH_ARGV]
            return None
        host.runtime = runtime
        self.assertEqual(self.up(host), 3)
        self.assertIn('ROBOT_UP_FAILED: LAUNCH_EXITED', self.out.getvalue())
        self.assertIn('ROLLBACK_COMPLETE', self.out.getvalue())
        self.assertFalse(any(call[1] == 'start' for call in host.mutations() if call[0] == 'docker'))
        self.assertIsNone(self.record())

    def test_core_timeout_rolls_back_owned_launch_and_container_only(self):
        host = FakeHost(ros_state='exited')

        def runtime(_host):
            value = healthy_runtime()
            value['lifecycle']['amcl'] = 'unconfigured'
            return value
        host.runtime = runtime
        self.assertEqual(self.up(host, timeout=30), 3)
        self.assertIn('LOCAL_READINESS_TIMEOUT: nav2(not active: amcl)', self.out.getvalue())
        self.assertEqual(host.mutations()[-1], ('docker', 'stop', '-t', '10', ROS_ID))
        self.assertEqual(host.containers[fs.CONTAINER]['state'], 'exited')
        self.assertIsNone(self.record())

    def test_conflict_appearing_during_startup_stops_it_and_spares_the_intruder(self):
        host = FakeHost()
        host.after_launch = lambda current: current.procs.append(proc(300, FOXGLOVE_ARGV))
        self.assertEqual(self.up(host), 3)
        self.assertIn('CONFLICT_DURING_STARTUP: processes: foxglove_bridge(pid 300)', self.out.getvalue())
        self.assertNotIn('LOCAL_READY: sensors', self.out.getvalue())
        self.assertFalse(any(call[1] == 'start' for call in host.mutations() if call[0] == 'docker'))
        killed = [int(pid) for call in host.calls if 'kill' in call for pid in call[call.index('kill') + 2:]]
        self.assertNotIn(300, killed)
        self.assertIsNone(host.launch_leader())
        self.assertIsNone(self.record())

    def test_conflict_appearing_after_gateway_start_rolls_back_everything_owned(self):
        host = FakeHost()
        polls = []

        def runtime(current):
            polls.append(1)
            if len(polls) == 1:  # seen by the next (final) observation, after Gateway/telemetry started
                current.stationary = 'ACTIVE'
            return healthy_runtime()
        host.runtime = runtime
        self.assertEqual(self.up(host), 3)
        self.assertIn('CONFLICT_DURING_STARTUP: robot-stationary session', self.out.getvalue())
        self.assertEqual(host.containers[fs.GATEWAY]['state'], 'exited')
        self.assertIsNone(self.record())

    def test_duplicate_node_aborts_and_rolls_back(self):
        host = FakeHost()

        def runtime(_host):
            value = healthy_runtime()
            value['nodes']['/hsmibot_sllidar'] = 2
            value['nodes']['/hsmibot_robot_status'] = 2  # another operator's robot-status is not a duplicate
            return value
        host.runtime = runtime
        self.assertEqual(self.up(host), 3)
        self.assertIn('SINGLETON_VIOLATION: duplicate /hsmibot_sllidar', self.out.getvalue())
        self.assertIsNone(host.launch_leader())

    def test_launch_outside_its_own_process_group_is_stopped_by_pid(self):
        host = FakeHost()
        host.setsid = False
        self.assertEqual(self.up(host), 3)
        self.assertIn('LAUNCH_NOT_ISOLATED_IN_OWN_PROCESS_GROUP', self.out.getvalue())
        self.assertIn('ROLLBACK_COMPLETE', self.out.getvalue())
        self.assertIsNone(host.launch_leader())
        signals = [call[call.index('kill') + 1:] for call in host.calls if 'kill' in call]
        self.assertEqual(signals, [('-INT', '100')])
        self.assertEqual([r['pid'] for r in host.procs], [1, 7])

    # V3-2: a failed process scan is never evidence that the launch stopped.
    def test_scan_failure_after_launch_keeps_record_and_running_launch(self):
        host = FakeHost()
        host.after_launch = lambda current: setattr(current, 'fail_processes', 10 ** 6)
        self.assertEqual(self.up(host), 3)
        text = self.out.getvalue()
        self.assertIn('ROBOT_UP_FAILED: LAUNCH_IDENTITY_UNVERIFIED', text)
        self.assertIn('FULL launch state unverified; nothing signalled', text)
        self.assertIn('ROLLBACK_INCOMPLETE', text)
        self.assertNotIn('ROLLBACK_COMPLETE', text)
        record = self.record()
        self.assertTrue(record['launch_requested'])
        self.assertIsNone(record['launch'])
        self.assertIsNotNone(host.launch_leader())
        self.assertFalse(any('kill' in call for call in host.calls))
        # Once the scan works again, robot-down finds the owned launch and stops it.
        host.fail_processes = 0
        self.out = io.StringIO()
        self.assertEqual(self.make(host).down(), 0)
        self.assertIsNone(host.launch_leader())
        self.assertEqual([r['pid'] for r in host.procs], [1, 7])
        self.assertIsNone(self.record())

    def test_launch_still_in_its_bash_wrapper_is_found_and_stopped(self):
        host = FakeHost()
        host.wrapper_only = True
        self.assertEqual(self.up(host), 3)
        self.assertIn('LAUNCH_IDENTITY_UNVERIFIED', self.out.getvalue())
        self.assertIn('ROLLBACK_COMPLETE', self.out.getvalue())
        self.assertEqual([call[call.index('kill') + 1:] for call in host.calls if 'kill' in call], [('-INT', '100')])
        self.assertEqual([r['pid'] for r in host.procs], [1, 7])

    def test_failed_exec_with_a_verified_empty_scan_is_a_complete_rollback(self):
        host = FakeHost()
        host.service_start_rc = 1
        self.assertEqual(self.up(host), 3)
        self.assertIn('LAUNCH_START_FAILED', self.out.getvalue())
        self.assertIn('ROLLBACK_COMPLETE', self.out.getvalue())
        self.assertIsNone(self.record())

    def test_scan_failure_is_resolved_by_stopping_the_owned_container(self):
        host = FakeHost(ros_state='exited')
        host.after_launch = lambda current: setattr(current, 'fail_processes', 10 ** 6)
        self.assertEqual(self.up(host), 3)
        self.assertIn('ROLLBACK_COMPLETE', self.out.getvalue())
        self.assertEqual(host.containers[fs.CONTAINER]['state'], 'exited')
        self.assertIsNone(self.record())

    # V3-3: an unverifiable ROS core after the Gateway start rolls back; a Backend gap does not.
    def test_ros_graph_lost_right_after_gateway_start_rolls_back(self):
        host = FakeHost()
        host.runtime = lambda current: (None if current.containers[fs.GATEWAY]['state'] == 'running'
                                        else healthy_runtime())
        self.assertEqual(self.up(host), 3)
        text = self.out.getvalue()
        self.assertIn('CORE_UNVERIFIED_AFTER_GATEWAY_START: ros_graph(RUNTIME_PROBE_FAILED)', text)
        self.assertIn('ROLLBACK_COMPLETE', text)
        self.assertEqual(host.containers[fs.GATEWAY]['state'], 'exited')
        self.assertEqual(host.containers[fs.TELEMETRY]['state'], 'exited')
        self.assertIsNone(host.launch_leader())
        self.assertIsNone(self.record())
        self.assertEqual(sum(' runtime ' in call[-1] for call in host.calls), 1 + 2 * fs.FINAL_ATTEMPTS)

    def test_single_failed_probe_after_gateway_start_is_retried(self):
        host = FakeHost()
        polls = []

        def runtime(current):
            polls.append(1)
            return None if len(polls) == 2 else healthy_runtime()
        host.runtime = runtime
        self.assertEqual(self.up(host), 0)
        self.assertIn('FULL state: MOTION_BLOCKED', self.out.getvalue())

    def test_lost_graph_and_process_evidence_after_gateway_start_keeps_record(self):
        host = FakeHost()

        def runtime(current):
            if current.containers[fs.GATEWAY]['state'] != 'running':
                return healthy_runtime()
            current.fail_processes = 10 ** 6
            return None
        host.runtime = runtime
        self.assertEqual(self.up(host), 3)
        self.assertIn('ROLLBACK_INCOMPLETE', self.out.getvalue())
        self.assertIsNotNone(self.record())
        self.assertIsNotNone(host.launch_leader())
        self.assertEqual(host.containers[fs.GATEWAY]['state'], 'exited')  # the Gateway still revoked first

    def test_backend_log_gap_after_gateway_start_keeps_the_session(self):
        host = FakeHost()
        host.logs_fail = True
        self.assertEqual(self.up(host), 1)
        self.assertIn('FULL state: UNVERIFIED', self.out.getvalue())
        self.assertIn('GATEWAY_LOGS_UNAVAILABLE', self.out.getvalue())
        self.assertIsNotNone(self.record())

    def test_failed_container_start_rolls_back_without_launch(self):
        host = FakeHost(ros_state='exited')
        host.start_script_rc = 1
        self.assertEqual(self.up(host), 3)
        self.assertIn('ROS_CONTAINER_START_FAILED', self.out.getvalue())
        self.assertIsNone(self.launch_env())

    def test_incomplete_rollback_keeps_the_record_for_robot_down(self):
        host = FakeHost(ros_state='exited')
        host.unstoppable.add(fs.CONTAINER)

        def runtime(_host):
            value = healthy_runtime()
            value['nodes'].pop('/minimal_motor_bridge')
            return value
        host.runtime = runtime
        self.assertEqual(self.up(host, timeout=30), 3)
        self.assertIn('ROLLBACK_INCOMPLETE', self.out.getvalue())
        self.assertIsNotNone(self.record())


class StatusTests(FullSessionTestCase):
    def started(self):
        path = self.tmp / 'state' / 'session.json'
        if path.exists():
            path.unlink()  # each scenario starts its own session
        host = FakeHost()
        self.assertEqual(self.up(host), 0)
        host.calls.clear()
        return host

    def confirmed(self, host):
        host.runtime = lambda _host: healthy_runtime(confirmed=True)
        host.logs[fs.GATEWAY] = CONFIRMED_GATEWAY

    def test_states(self):
        self.assertEqual(self.status(FakeHost())['state'], 'STOPPED')
        host = self.started()
        self.assertEqual(self.status(host)['state'], 'WAITING_BACKEND')
        host.runtime = lambda _host: healthy_runtime(confirmed=False)
        host.logs[fs.GATEWAY] = READY_GATEWAY
        self.assertEqual(self.status(host)['state'], 'MOTION_BLOCKED')
        self.confirmed(host)
        host.logs[fs.GATEWAY] = CONFIRMED_GATEWAY.replace('mqtt_ready=True', 'mqtt_ready=False')
        self.assertEqual(self.status(host)['state'], 'LOCAL_READY')
        host.logs[fs.GATEWAY] = CONFIRMED_GATEWAY

        def failed_face_pipeline(_host):
            value = healthy_runtime(confirmed=True)
            value['vision']['/robot_agent/vision/face_detections'] = 'FAILED'
            return value
        host.runtime = failed_face_pipeline
        report = self.status(host)
        self.assertEqual(report['state'], 'DEGRADED')
        self.assertIn('face_detections last result FAILED', {r['name']: r for r in report['rows']}['vision']['detail'])
        host.procs = [r for r in host.procs if r['argv'] != LAUNCH_ARGV]
        self.assertEqual(self.status(host)['state'], 'FAILED')

    def test_stopped_status_creates_no_ros_participant(self):
        host = FakeHost()
        report = self.status(host)
        self.assertEqual((report['state'], report['exit_code']), ('STOPPED', 4))
        self.assertEqual({r['group'] for r in report['rows']}, {'session', 'conflict'})
        self.assertFalse(any(' runtime ' in call[-1] for call in host.calls))
        self.assertFalse(any(call[1] == 'logs' for call in host.calls if call[0] == 'docker'))

    def test_motor_armed_without_a_gateway_execution_is_failed(self):
        host = self.started()

        def armed(_host):
            value = healthy_runtime()
            value['text']['/full/motor_status'] = json.dumps(dict(execution='x', faulted=False, graph_ready=True))
            return value
        host.runtime = armed
        report = self.status(host)
        self.assertEqual(report['state'], 'FAILED')
        self.assertIn('MOTOR_ARMED_WITHOUT_GATEWAY_EXECUTION', json.dumps(report['rows']))

    def test_armed_bridge_with_an_unreadable_or_silent_gateway_log_is_unverified(self):
        for gap in ('unreadable', 'silent'):
            with self.subTest(gap):
                host = self.started()
                host.runtime = lambda _host: healthy_runtime(confirmed=True, execution='exec-7')
                if gap == 'unreadable':
                    host.logs_fail = True
                else:
                    host.logs[fs.GATEWAY] = ''
                report = self.status(host)
                rows = {r['name']: r for r in report['rows']}
                self.assertEqual(report['state'], 'UNVERIFIED')
                self.assertEqual(rows['motor_chain']['status'], 'UNKNOWN')
                self.assertIn('MOTOR_ARMED_GATEWAY_EXECUTION_UNVERIFIED', rows['motor_chain']['detail'])
        host.containers[fs.GATEWAY]['state'] = 'exited'  # no Gateway at all: a foreign lease, not a log gap
        self.assertEqual(self.status(host)['state'], 'FAILED')

    def test_status_is_read_only(self):
        host = self.started()
        before = (self.tmp / 'state' / 'session.json').read_bytes()
        self.status(host)
        self.assertEqual(host.mutations(), [])
        self.assertEqual((self.tmp / 'state' / 'session.json').read_bytes(), before)
        self.assertTrue(all(call[0] in ('docker', 'systemctl') for call in host.calls))

    def mutated(self, host, change, confirmed=True):
        def runtime(_host):
            value = healthy_runtime(confirmed=confirmed)
            change(value)
            return value
        host.runtime = runtime
        host.logs[fs.GATEWAY] = CONFIRMED_GATEWAY
        report = self.status(host)
        return report, {r['name']: r for r in report['rows']}

    # Review 1: a conflict inside a managed session blocks readiness.
    def test_the_unit_this_session_started_is_ownership_not_a_conflict(self):
        host = self.started()
        self.confirmed(host)
        self.assertEqual(host.systemd, 'active', 'robot-up started the owning unit')
        report = self.status(host)
        self.assertEqual(report['state'], 'WAITING_BACKEND')
        self.assertEqual(report['launch_owner'], fs.SYSTEMD_UNIT)
        rows = {r['name']: r for r in report['rows']}
        self.assertEqual(rows['conflicts']['detail'], 'none')
        self.assertEqual(rows['launch_owner']['status'], 'OK')
        self.assertIn('this session', rows['launch_owner']['detail'])

    def test_an_active_unit_this_session_does_not_own_is_a_duplicate_owner(self):
        """A boot service or a second operator's session: one mechanism owns the launch, not two."""
        host = self.started()
        self.confirmed(host)
        path = self.tmp / 'state' / 'session.json'
        record = json.loads(path.read_text())
        del record['launch_owner']  # a session that did not start the unit
        path.write_text(json.dumps(record))
        report = self.status(host)
        self.assertEqual((report['state'], report['exit_code']), ('CONFLICT', 3))
        rows = {r['name']: r for r in report['rows']}
        self.assertIn('systemd ' + fs.SYSTEMD_UNIT, rows['conflicts']['detail'])
        self.assertIsNone(report['launch_owner'])
        self.assertEqual(rows['launch_owner']['status'], 'WARN')

    def test_status_reports_the_mode_and_whether_switching_is_available(self):
        host = self.started()
        self.confirmed(host)
        report = self.status(host)
        self.assertEqual(report['mode'], 'NAVIGATION', 'no mode file is NAVIGATION, never a guess')
        self.assertTrue(report['mode_manager_active'])
        self.assertEqual({r['name']: r['status'] for r in report['rows']}['mode'], 'OK')
        self.set_mode('MAPPING')
        self.assertEqual(self.status(host)['mode'], 'MAPPING')
        # Anything else in the file is NAVIGATION, matching ops/bringup/common.sh.
        self.set_mode('SOMETHING')
        self.assertEqual(self.status(host)['mode'], 'NAVIGATION')

    def test_a_stopped_mode_manager_is_reported_not_hidden(self):
        host = self.started()
        self.confirmed(host)
        host.mode_unit = 'inactive'
        report = self.status(host)
        # Switching is a capability: losing it is reported, and it never reads as readiness.
        self.assertFalse(report['mode_manager_active'])
        row = {r['name']: r for r in report['rows']}['mode']
        self.assertEqual(row['status'], 'WARN')
        self.assertIn('switching unavailable', row['detail'])

    def test_conflict_during_a_managed_session_blocks_readiness(self):
        host = self.started()
        self.confirmed(host)
        self.assertEqual(self.status(host)['state'], 'WAITING_BACKEND')
        cases = (
            ('foxglove process', lambda h: h.procs.append(proc(300, FOXGLOVE_ARGV)), 'foxglove_bridge(pid 300)'),
            ('c8 container', lambda h: h.containers.update({'hsmibot-c8-mqtt-gateway': dict(id='d' * 64, state='running')}),
             'container hsmibot-c8-mqtt-gateway'),
            ('stationary', lambda h: setattr(h, 'stationary', 'ACTIVE'), 'robot-stationary session'),
        )
        for name, change, detail in cases:
            with self.subTest(name):
                host = self.started()
                self.confirmed(host)
                change(host)
                report = self.status(host)
                rows = {r['name']: r for r in report['rows']}
                self.assertEqual((report['state'], report['exit_code']), ('CONFLICT', 3))
                self.assertEqual(rows['conflicts']['status'], 'FAIL')
                self.assertIn(detail, rows['conflicts']['detail'])

    # Review 2: motion ownership fails closed.
    def test_motion_ownership_is_exact_and_fails_closed(self):
        host = self.started()
        self.assertEqual(self.mutated(host, lambda v: None)[0]['state'], 'WAITING_BACKEND')

        def endpoints(topic, kind, names):
            return lambda v: v['ownership'][topic].__setitem__(kind, names)
        cases = (
            ('no ownership evidence', lambda v: v.__setitem__('ownership', {}), 'unobserved'),
            ('topic missing', lambda v: v['ownership'].pop('/full/set_motor'), '/full/set_motor unobserved'),
            ('extra reader', endpoints('/full/cmd_vel_safe', 'subscribers', ['/foxglove_bridge', '/minimal_motor_bridge']),
             '/full/cmd_vel_safe'),
            ('duplicate monitor', endpoints('/full/cmd_vel_safe', 'publishers', ['/collision_monitor'] * 2),
             '/full/cmd_vel_safe'),
            ('wrong writer', endpoints('/full/set_motor', 'publishers', ['/teleop']), '/full/set_motor'),
            ('no RRC reader', endpoints('/full/set_motor', 'subscribers', []), '/full/set_motor'),
            ('namespaced impostor', endpoints('/full/cmd_vel_smoothed', 'publishers', ['/x/velocity_smoother']),
             '/full/cmd_vel_smoothed'),
            ('extra velocity source', endpoints('/full/cmd_vel_nav', 'publishers',
                                                ['/behavior_server', '/controller_server',
                                                 '/robot_mqtt_gateway_full', '/teleop']), '/full/cmd_vel_nav'),
            ('goal relay fed', endpoints('/full/disabled_goal_pose', 'publishers', ['/rviz']), '/full/disabled_goal_pose'),
            ('second lease writer', endpoints('/full/execution_lease', 'publishers',
                                              ['/robot_mqtt_gateway_full', '/robot_mqtt_gateway_full']),
             '/full/execution_lease'),
            ('malformed', lambda v: v['ownership'].__setitem__('/full/motor_status', dict(publishers='x')),
             '/full/motor_status unobserved'),
        )
        for name, change, detail in cases:
            with self.subTest(name):
                report, rows = self.mutated(host, change)
                # Without any ownership evidence vision publishers are unproven too (DEGRADED outranks).
                self.assertEqual(report['state'], 'DEGRADED' if name == 'no ownership evidence' else 'MOTION_BLOCKED')
                self.assertEqual(rows['motion_gate']['status'], 'FAIL')
                self.assertIn(detail, rows['motion_gate']['detail'])

    # Review 3: localization READY only from the exact Gateway status plus its own ready() and TF.
    def test_localization_ready_needs_the_exact_fresh_status(self):
        host = self.started()

        def text(value):
            return lambda v: v['text'].__setitem__('/full/localization_status', value)
        cases = (
            ('ready=false', text('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY=false')),
            ('unverified', text('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_UNVERIFIED')),
            ('prefix', text('NOT_LOCALIZATION_READY')),
            ('amcl inactive', text('START_POSE_CONFIGURED AMCL_INACTIVE LOCALIZATION_READY')),
            ('start invalid', text('START_POSE_INVALID AMCL_ACTIVE LOCALIZATION_READY')),
            ('extra token', text('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY LOCALIZATION_UNVERIFIED')),
            ('missing', lambda v: v['text'].pop('/full/localization_status')),
            ('stale', lambda v: v['topics'].__setitem__('/full/localization_status', dict(count=1, age=5.0))),
            ('no map tf', lambda v: v['transforms'].__setitem__('map>base_footprint', False)),
        )
        for name, change in cases:
            with self.subTest(name):
                report, rows = self.mutated(host, change)
                self.assertEqual(report['state'], 'MOTION_BLOCKED')
                self.assertEqual(rows['localization']['status'], 'FAIL')
                if name == 'start invalid':
                    self.assertEqual(rows['start_config']['detail'], 'START_POSE_INVALID')
        host.logs[fs.GATEWAY] = READY_GATEWAY  # Gateway's own ready() says False
        host.runtime = lambda _host: healthy_runtime(confirmed=True)
        rows = {r['name']: r for r in self.status(host)['rows']}
        self.assertIn('Gateway localization_ready=False', rows['localization']['detail'])

    # Review 4: an executing Mission is reported as such, never as DISARMED/WAITING_BACKEND.
    def test_executing_mission_is_explicit(self):
        host = self.started()
        host.runtime = lambda _host: healthy_runtime(confirmed=True, execution='exec-7')
        host.logs[fs.GATEWAY] = CONFIRMED_GATEWAY.replace('active=False', 'active=True')
        report = self.status(host)
        rows = {r['name']: r for r in report['rows']}
        self.assertEqual((report['state'], report['exit_code']), ('EXECUTING', 0))
        self.assertIn('ACTIVE: executing a Backend Mission under the Gateway lease', rows['motor_chain']['detail'])
        self.assertNotIn('DISARMED', rows['motor_chain']['detail'])
        host.runtime = lambda _host: healthy_runtime(confirmed=True)
        rows = {r['name']: r for r in self.status(host)['rows']}
        self.assertIn('READY_IDLE; zero output, Gateway execution has no lease yet', rows['motor_chain']['detail'])
        host.logs[fs.GATEWAY] = CONFIRMED_GATEWAY
        host.runtime = lambda _host: healthy_runtime(confirmed=True, execution='exec-7')
        self.assertEqual(self.status(host)['state'], 'FAILED')

    # Review 5: missing evidence is UNVERIFIED, never STOPPED or READY.
    def test_failed_evidence_is_unverified(self):
        host = FakeHost()
        host.ps_fails = True
        self.assertEqual(self.status(host)['state'], 'UNVERIFIED')
        host = FakeHost()
        host.fail_processes = 1
        report = self.status(host)
        self.assertEqual((report['state'], report['exit_code']), ('UNVERIFIED', 3))
        self.assertFalse(any(' runtime ' in call[-1] for call in host.calls))
        host = FakeHost()
        host.systemd = 'TIMEOUT'
        self.assertEqual(self.status(host)['state'], 'UNVERIFIED')
        cases = (
            ('docker', lambda h: setattr(h, 'ps_fails', True)),
            ('process scan', lambda h: setattr(h, 'fail_processes', 1)),
            ('ros graph', lambda h: setattr(h, 'runtime', lambda _h: None)),
            ('gateway logs', lambda h: setattr(h, 'logs_fail', True)),
            ('systemctl', lambda h: setattr(h, 'systemd', 'TIMEOUT')),
        )
        for name, change in cases:
            with self.subTest(name):
                host = self.started()
                self.confirmed(host)
                change(host)
                report = self.status(host)
                self.assertEqual(report['state'], 'UNVERIFIED')
                self.assertTrue(any(r['status'] == 'UNKNOWN' for r in report['rows']))

    def test_down_without_evidence_never_says_nothing_to_stop(self):
        host = FakeHost()
        host.fail_processes = 1
        self.assertEqual(self.make(host).down(), 2)
        self.assertIn('UNVERIFIED', self.out.getvalue())
        self.assertNotIn('nothing to stop', self.out.getvalue())
        self.assertEqual(host.mutations(), [])

    def test_unverifiable_startup_times_out_instead_of_degraded(self):
        host = FakeHost()
        polls = []

        def runtime(_host):
            polls.append(1)
            return None
        host.runtime = runtime
        self.out = io.StringIO()
        self.assertEqual(self.up(host, timeout=30), 3)
        self.assertIn('LOCAL_READINESS_TIMEOUT: ros_graph(RUNTIME_PROBE_FAILED)', self.out.getvalue())
        self.assertNotIn('DEGRADED', self.out.getvalue())

    # Review 6: vision is judged by liveness; an empty room is not DEGRADED.
    def test_empty_room_is_not_degraded_but_dead_pipelines_are(self):
        host = self.started()

        def empty_room(value):
            for topic, _ in fs.VISION:
                value['topics'][topic] = dict(count=0, age=None)
                value['vision'].pop(topic)
        report, rows = self.mutated(host, empty_room)
        self.assertEqual(report['state'], 'WAITING_BACKEND')
        self.assertIn('0 results in window', rows['vision']['detail'])
        report, rows = self.mutated(host, lambda v: v['vision'].__setitem__(fs.VISION[0][0], 'FAILED'))
        self.assertEqual(report['state'], 'DEGRADED')
        report, rows = self.mutated(host, lambda v: v['ownership'][fs.VISION[1][0]].__setitem__('publishers', []))
        self.assertIn('face_detections has no single worker publisher', rows['vision']['detail'])
        host.procs = [r for r in host.procs if 'infer_face_server.py' not in ' '.join(r['argv'])]
        report, rows = self.mutated(host, lambda v: None)
        self.assertEqual(report['state'], 'DEGRADED')
        self.assertIn('face_detections inference process absent', rows['vision']['detail'])

    # ENV-06B Fix 1: an environment outage is DEGRADED, but it is not a motion gate.
    def test_environment_outage_is_degraded_without_blocking_motion(self):
        host = self.started()
        report, rows = self.mutated(host, lambda v: v['text'].__setitem__(
            '/environment/telemetry', json.dumps(dict(available=False))))
        self.assertEqual(report['state'], 'DEGRADED')
        self.assertIn('Arduino serial unavailable', rows['environment']['detail'])
        self.assertFalse(report['subsystem_ready'], 'the capability summary still reports the outage')
        self.assertTrue(report['motion_ready'], 'Nav2, localization, watchdog and lease all still pass')
        # A silent topic and a missing monitor are the same kind of non-motion failure.
        report, rows = self.mutated(host, lambda v: v['topics'].__setitem__(
            '/environment/telemetry', dict(count=0, age=None)))
        self.assertEqual(report['state'], 'DEGRADED')
        self.assertTrue(report['motion_ready'])
        host.procs = [r for r in host.procs if 'robot_agent.environment_monitor' not in ' '.join(r['argv'])]
        report, rows = self.mutated(host, lambda v: v['nodes'].pop('/environment_monitor', None))
        self.assertEqual(report['state'], 'DEGRADED')
        self.assertIn('missing /environment_monitor', rows['environment']['detail'])
        self.assertTrue(report['motion_ready'])

    def test_a_motion_or_core_failure_still_blocks_motion_with_environment_ready(self):
        host = self.started()
        # Core: Nav2 is not active. Environment is healthy and must not rescue readiness.
        report, rows = self.mutated(host, lambda v: v['lifecycle'].__setitem__('amcl', 'inactive'))
        self.assertEqual(report['state'], 'FAILED')
        self.assertFalse(report['motion_ready'])
        self.assertIn('fresh and available', rows['environment']['detail'])
        # Core: the motor bridge is faulted.
        report, _ = self.mutated(host, lambda v: v['text'].__setitem__(
            '/full/motor_status', json.dumps(dict(deadline=1, execution=None, faulted=True,
                graph_ready=True, fault_reason='SCAN_STAMP_STALE age=0.410s limit=0.430s'))))
        self.assertEqual(report['state'], 'FAILED')
        self.assertFalse(report['motion_ready'])
        rows = {row['name']: row for row in report['rows']}
        self.assertIn('SCAN_STAMP_STALE', rows['motor_chain']['detail'])
        # Core: localization is not confirmed.
        report, _ = self.mutated(host, lambda v: None, confirmed=False)
        self.assertFalse(report['motion_ready'])

    def test_camera_and_environment_outages_do_not_block_motion(self):
        host = self.started()
        report, _ = self.mutated(host, lambda v: v['topics'].__setitem__(
            '/aurora/rgb/image_raw', dict(count=0, age=None)))
        self.assertEqual(report['state'], 'DEGRADED')
        self.assertTrue(report['motion_ready'])
        self.assertFalse(report['control_authorized'])
        def both(value):
            value['topics']['/aurora/rgb/image_raw'] = dict(count=0, age=None)
            value['text']['/environment/telemetry'] = json.dumps(dict(available=False))
        report, _ = self.mutated(host, both)
        self.assertEqual(report['state'], 'DEGRADED')
        self.assertTrue(report['motion_ready'])
        self.assertFalse(report['control_authorized'])

    def test_motion_readiness_truth_table_is_decided_by_core_and_motion_groups(self):
        clean = {'core': [], 'extra': [], 'backend': [], 'motion': []}

        def result(state, **failing):
            return dict(state=state, rows=[], failing={**clean, **failing})
        self.assertTrue(fs.motion_ready(result('WAITING_BACKEND')))
        self.assertTrue(fs.motion_ready(result('EXECUTING')))
        self.assertTrue(fs.motion_ready(result('DEGRADED', extra=['environment'])))
        self.assertTrue(fs.motion_ready(result('DEGRADED', extra=['camera'])))
        self.assertTrue(fs.motion_ready(result('DEGRADED', extra=['environment', 'vision'])))
        self.assertFalse(fs.motion_ready(result('DEGRADED', extra=['unclassified'])))
        # DEGRADED stops the state chain at 'extra', so these groups must be checked explicitly.
        self.assertFalse(fs.motion_ready(result('DEGRADED', extra=['environment'], motion=['geofence'])))
        self.assertFalse(fs.motion_ready(result('DEGRADED', extra=['environment'], backend=['telemetry'])))
        for state in ('FAILED', 'UNVERIFIED', 'CONFLICT', 'STOPPED', 'LOCAL_READY', 'MOTION_BLOCKED'):
            self.assertFalse(fs.motion_ready(result(state)), state)

    def test_human_output_states_no_control_authority(self):
        host = self.started()
        session = self.make(host)
        self.assertEqual(session.status(), 0)
        self.assertIn('control_authorized=false', self.out.getvalue())


class RegisteredMapAndReadinessTests(FullSessionTestCase):
    """multi-map-v1 section 4: robot-up pins the hash-verified registered map; two readiness levels."""
    started, confirmed, mutated = StatusTests.started, StatusTests.confirmed, StatusTests.mutated

    def registered(self, host, name):
        host.registry = dict(host.registry, map_name=name, docker_map_path=fs.WS + '/src/slam/maps/' + name,
                             image_sha256='d' * 64)

    def test_robot_up_uses_the_registered_active_map_not_a_constant(self):
        host = FakeHost()
        self.registered(host, 'home_20261110.yaml')
        self.assertEqual(self.up(host), 0)
        self.assertEqual(host.preflight_map, 'home_20261110.yaml')
        text = self.out.getvalue()
        self.assertIn('active map: home_20261110.yaml (image sha256 ' + 'd' * 64, text)
        self.assertIn('PREFLIGHT_PASS: registered map home_20261110.yaml, START_POSE_CONFIGURED', text)
        self.assertEqual(self.record()['active_map'], dict(map_name='home_20261110.yaml', image_sha256='d' * 64))

    def test_an_unverified_or_unsafe_registration_blocks_before_anything_starts(self):
        cases = (dict(status='BLOCKED', code='ACTIVE_MAP_CHANGED'),
                 dict(status='BLOCKED', code='ACTIVE_MAP_NOT_REGISTERED'),
                 dict(OFFICIAL_REGISTRATION, status='REGISTERED', map_name='../escape.yaml'),
                 dict(OFFICIAL_REGISTRATION, status='REGISTERED', map_name='home; rm -rf ~.yaml'))
        for registry in cases:
            with self.subTest(registry=registry):
                host = FakeHost()
                host.registry = registry
                self.out = io.StringIO()
                with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
                    self.up(host)
                self.assertIn('ACTIVE_MAP_NOT_VERIFIED', self.out.getvalue())
                self.assertFalse(any(' preflight ' in call[-1] for call in host.calls), 'no probe with that name')
                self.assertEqual(host.mutations(), [])
        host = FakeHost()
        host.registry = None

        def broken():
            raise OSError('unreadable')
        session = self.make(host)
        session.registered_map = broken
        self.out = io.StringIO()
        session.out = self.out
        with self.assertRaises(fs.Refused):
            session.up(True, 60)
        self.assertIn('ACTIVE_MAP_NOT_VERIFIED: MAP_CONFIG_MISSING_OR_INVALID', self.out.getvalue())

    def test_approve_live_requires_a_measured_start_but_subsystems_may_start_without_one(self):
        host = FakeHost()
        host.start_pose_state = 'START_POSE_UNCONFIGURED'
        with self.assertRaisesRegex(fs.Refused, 'PREFLIGHT_FAILED'):
            self.up(host, approved=True)
        self.assertIn('APPROVE_LIVE_REQUIRES_START: START_POSE_UNCONFIGURED', self.out.getvalue())
        self.assertEqual(host.mutations(), [])
        self.out = io.StringIO()
        self.assertEqual(self.up(host, approved=False), 0)
        self.assertIn( f"START_POSE_UNCONFIGURED on {OFFICIAL_REGISTRATION['map_name']}: subsystems may start", self.out.getvalue())
        self.assertIn('LOCALIZATION_NOT_ASSERTED', self.out.getvalue())
        self.assertFalse(any('confirm-localization' in call[-1] for call in host.calls))

        def unlocalized(_host):
            value = healthy_runtime()
            value['text']['/full/localization_status'] = 'START_POSE_UNCONFIGURED AMCL_ACTIVE LOCALIZATION_UNVERIFIED'
            value['transforms']['map>base_footprint'] = False  # AMCL has no initial pose yet
            return value
        host.runtime = unlocalized
        report = self.status(host)
        self.assertEqual((report['state'], report['readiness'], report['motion_ready']),
                         ('MOTION_BLOCKED', 'NOT_READY', False))
        host.runtime = lambda _host: dict(unlocalized(_host), transforms={'map>base_footprint': True,
                                                                           'odom>base_footprint': True})
        report = self.status(host)
        self.assertEqual((report['readiness'], report['navigation_subsystem_ready'], report['motion_ready']),
                         ('SUBSYSTEM_READY', True, False))
        (self.tmp / 'state' / 'session.json').unlink()
        for state in ('START_POSE_INVALID', None):
            host = FakeHost()
            host.start_pose_state = state
            self.out = io.StringIO()
            with self.assertRaises(fs.Refused):
                self.up(host, approved=True)
            self.assertIn('APPROVE_LIVE_REQUIRES_START', self.out.getvalue())

    def test_readiness_levels(self):
        host = self.started()
        self.confirmed(host)
        report = self.status(host)
        self.assertEqual((report['state'], report['readiness'], report['navigation_subsystem_ready'],
                          report['motion_ready']), ('WAITING_BACKEND', 'MOTION_READY', True, True))
        self.assertEqual(report['active_map'], dict(map_name=OFFICIAL_REGISTRATION['map_name'],
                                                    image_sha256=OFFICIAL_REGISTRATION['image_sha256']))
        cases = {
            'AMCL inactive': (lambda v: v['lifecycle'].__setitem__('amcl', 'inactive'), True, 'NOT_READY'),
            'map_server inactive': (lambda v: v['lifecycle'].__setitem__('map_server', 'unconfigured'), True,
                                    'NOT_READY'),
            'scan stale': (lambda v: v['topics'].__setitem__('/scan_raw', dict(count=3, age=2.5)), True, 'NOT_READY'),
            'no map TF': (lambda v: v['transforms'].__setitem__('map>base_footprint', False), True, 'NOT_READY'),
            'no odom TF': (lambda v: v['transforms'].__setitem__('odom>base_footprint', False), True, 'NOT_READY'),
            'localization unverified': (lambda v: None, False, 'SUBSYSTEM_READY'),
            'motor faulted': (lambda v: v['text'].__setitem__('/full/motor_status', json.dumps(dict(
                deadline=1, execution=None, faulted=True, graph_ready=True))), True, 'SUBSYSTEM_READY'),
            'camera stale': (lambda v: v['topics'].__setitem__('/aurora/rgb/image_raw', dict(count=0, age=None)), True,
                             'MOTION_READY'),
        }
        for name, (change, confirmed, level) in cases.items():
            with self.subTest(name):
                report, _ = self.mutated(host, change, confirmed=confirmed)
                self.assertEqual(report['readiness'], level)
                self.assertEqual(report['motion_ready'], level == 'MOTION_READY')
                self.assertFalse(report['control_authorized'])
        host.registry = dict(status='BLOCKED', code='ACTIVE_MAP_CHANGED')
        report = self.status(host)
        self.assertEqual((report['active_map'], report['active_map_code']), (None, 'ACTIVE_MAP_CHANGED'))

    def test_human_status_prints_the_level_and_the_active_map(self):
        host = self.started()
        self.confirmed(host)
        self.out = io.StringIO()
        session = self.make(host)
        session.status()
        text = self.out.getvalue()
        self.assertIn('READINESS=MOTION_READY (SUBSYSTEM_READY = map_server/AMCL lifecycle active', text)
        self.assertIn('SUBSYSTEM_READY=true MOTION_READY=true', text)
        self.assertIn(
        f"active map: {OFFICIAL_REGISTRATION['map_name']} "
        f"(image sha256 {OFFICIAL_REGISTRATION['image_sha256']}",
        text
        )
    def test_probe_verifies_the_registry_and_accepts_any_hash_verified_map(self):
        import shutil
        root = self.tmp / 'ros'
        maps, config = root / 'src/slam/maps', root / 'src/navigation/config'
        maps.mkdir(parents=True)
        config.mkdir(parents=True)
        source = ROOT / 'ros2_ws/src/slam/maps'
        shutil.copyfile(source / 'map_apartment_20261104.pgm', maps / 'home_20261110.pgm')
        (maps / 'home_20261110.yaml').write_text((source / 'map_apartment_20261104.yaml').read_text().replace(
            'map_apartment_20261104.pgm', 'home_20261110.pgm'))
        import hashlib
        record = dict(map_name='home_20261110.yaml', image_name='home_20261110.pgm',
                      yaml_sha256=hashlib.sha256((maps / 'home_20261110.yaml').read_bytes()).hexdigest(),
                      image_sha256=hashlib.sha256((maps / 'home_20261110.pgm').read_bytes()).hexdigest())
        (config / 'active-map.json').write_text(json.dumps(dict(schema_version='1.0', active_map=record)))
        path = list(sys.path)
        self.addCleanup(setattr, sys, 'path', path)

        def check(expected):
            with mock.patch.dict(os.environ, {'HSMIBOT_ROS_ROOT': str(root), 'HSMIBOT_START_POSE': ''}):
                result = full_probe.preflight(expected)
            return {c['code']: c for c in result['checks']}['MAP_AND_START'], result['start_pose_state']
        row, state = check('home_20261110.yaml')
        self.assertEqual((row['ok'], state), (True, 'START_POSE_UNCONFIGURED'))
        self.assertEqual(row['detail'], 'home_20261110.yaml START_POSE_UNCONFIGURED')
        row, _ = check(fs.EXPECTED_MAP)
        self.assertFalse(row['ok'])
        self.assertIn('ACTIVE_MAP_INVALID expected map_apartment_20261104.yaml got home_20261110.yaml', row['detail'])
        (config / 'active-map.json').write_text(json.dumps(dict(schema_version='1.0',
                                                                active_map=dict(record, image_sha256='0' * 64))))
        row, state = check('home_20261110.yaml')
        self.assertEqual((row['ok'], state), (False, None))
        self.assertIn('ACTIVE_MAP_INVALID', row['detail'])


class DownTests(FullSessionTestCase):
    def started(self, **kwargs):
        path = self.tmp / 'state' / 'session.json'
        if path.exists():
            path.unlink()  # a scenario that deliberately keeps its record must not block the next one
        host = FakeHost(**kwargs)
        self.assertEqual(self.up(host), 0)
        host.calls.clear()
        self.out = io.StringIO()
        return host

    def down(self, host):
        return self.make(host).down()

    def test_gateway_first_then_launch_group_and_not_a_borrowed_container(self):
        host = self.started()
        leader = host.launch_leader()['pid']
        self.assertEqual(self.down(host), 0)
        mutations = host.mutations()
        self.assertEqual(mutations[0], ('docker', 'stop', '-t', '15', GW_ID))
        self.assertEqual(mutations[1], ('docker', 'stop', '-t', '15', TM_ID))
        # The owner is stopped through its unit: Mode Manager first, so no switch races the shutdown.
        self.assertEqual(mutations[2], ('systemctl', 'stop', fs.MODE_UNIT))
        self.assertEqual(mutations[3], ('systemctl', 'stop', fs.SYSTEMD_UNIT))
        self.assertEqual(host.systemd, 'inactive')
        self.assertEqual(host.mode_unit, 'inactive')
        # `systemctl stop` is explicit, so Restart=always does not bring it back; the session then still
        # proves the launch group is gone rather than trusting the unit's own exit status.
        self.assertEqual(mutations[4][-2:], ('-INT', str(leader)))
        # Nothing can relaunch the unit without a new robot-up.
        self.assertIsNone(self.launch_env())
        self.assertFalse(any(ROS_ID in call for call in mutations))
        self.assertEqual(host.containers[fs.CONTAINER]['state'], 'running')
        self.assertEqual([r['pid'] for r in host.procs], [1, 7])
        self.assertIsNone(self.record())

    def test_a_mode_manager_that_will_not_stop_keeps_the_session_for_retry(self):
        host = self.started()
        host.mode_unit_stop_rc = 1          # `systemctl stop` fails and the unit stays active
        self.assertEqual(self.down(host), 2)
        self.assertIn('MODE_MANAGER_STOP_FAILED', self.out.getvalue())
        self.assertIn('is still active', self.out.getvalue())
        self.assertIn('CLEANUP_INCOMPLETE', self.out.getvalue())
        self.assertNotIn('ROBOT_DOWN', self.out.getvalue())
        self.assertIsNotNone(self.record(), 'the record is kept so robot-down can be retried')
        # The rest of the cleanup still happened: Gateway, telemetry, the launch owner and the launch.
        mutations = host.mutations()
        self.assertEqual(mutations[0], ('docker', 'stop', '-t', '15', GW_ID))
        self.assertEqual(mutations[1], ('docker', 'stop', '-t', '15', TM_ID))
        self.assertIn(('systemctl', 'stop', fs.SYSTEMD_UNIT), mutations)
        self.assertEqual(host.systemd, 'inactive')
        self.assertFalse(host.launch_leader(), 'the launch is still stopped')

    def test_a_retry_after_a_failed_mode_manager_stop_completes(self):
        host = self.started()
        host.mode_unit_stop_rc = 1
        self.assertEqual(self.down(host), 2)
        self.assertIsNotNone(self.record())
        host.mode_unit_stop_rc = 0          # the operator cleared whatever blocked it
        self.out = io.StringIO()
        self.assertEqual(self.down(host), 0)
        self.assertIn('ROBOT_DOWN', self.out.getvalue())
        self.assertEqual(host.mode_unit, 'inactive')
        self.assertIsNone(self.record())

    def test_a_stop_that_returns_zero_but_leaves_the_unit_active_is_not_success(self):
        """Exit status is not proof: the final state of both units is read back."""
        for name, change in (
            ('mode manager', lambda h: setattr(h, 'mode_unit_after_stop', 'active')),
            ('launch owner', lambda h: setattr(h, 'systemd_after_stop', 'active')),
        ):
            with self.subTest(name):
                host = self.started()
                change(host)
                self.out = io.StringIO()
                self.assertEqual(self.down(host), 2)
                self.assertIn('is still active', self.out.getvalue())
                self.assertIn('CLEANUP_INCOMPLETE', self.out.getvalue())
                self.assertIsNotNone(self.record())

    def test_a_unit_still_deactivating_or_unverifiable_is_not_proof_of_a_stop(self):
        for state in ('deactivating', 'activating', 'reloading', 'something-else'):
            with self.subTest(state):
                host = self.started()
                host.mode_unit_after_stop = state
                self.out = io.StringIO()
                self.assertEqual(self.down(host), 2)
                self.assertIsNotNone(self.record())
        # A timed-out `systemctl is-active` is likewise never proof.
        host = self.started()
        host.mode_unit_stop_rc = 1
        host.systemd = 'TIMEOUT'
        self.out = io.StringIO()
        self.assertEqual(self.down(host), 2)
        self.assertIsNotNone(self.record())

    def test_a_stopped_unit_that_reports_failed_is_still_stopped(self):
        # `failed` means it is not running, which is all cleanup needs to prove.
        host = self.started()
        host.mode_unit_after_stop = 'failed'
        host.systemd_after_stop = 'failed'
        self.assertEqual(self.down(host), 0)
        self.assertIsNone(self.record())

    def test_the_owned_ros_container_never_stands_in_as_proof_a_unit_stopped(self):
        """Stopping a container says nothing about a host systemd unit."""
        host = self.started(ros_state='exited')     # this session owns the ROS container
        host.mode_unit_after_stop = 'active'
        self.assertEqual(self.down(host), 2)
        self.assertEqual(host.containers[fs.CONTAINER]['state'], 'exited', 'the container was stopped')
        self.assertIn('CLEANUP_INCOMPLETE', self.out.getvalue())
        self.assertIsNotNone(self.record())

    def test_owned_container_is_stopped_last(self):
        host = self.started(ros_state='exited')
        self.assertEqual(self.down(host), 0)
        self.assertEqual(host.mutations()[-1], ('docker', 'stop', '-t', '10', ROS_ID))

    def test_stubborn_orphan_escalates_to_kill_and_spares_other_processes(self):
        host = self.started()
        leader = host.launch_leader()['pid']
        host.stubborn.add(leader + 3)
        host.procs.append(proc(300, FOXGLOVE_ARGV))
        self.assertEqual(self.down(host), 0)
        signals = [call[call.index('kill') + 1:] for call in host.calls if 'kill' in call]
        self.assertEqual(signals, [('-INT', str(leader)), ('-TERM', str(leader + 3)), ('-KILL', str(leader + 3))])
        self.assertEqual([r['pid'] for r in host.procs], [1, 7, 300])
        self.assertGreaterEqual(self.now, 10)

    def test_cleanup_failure_keeps_the_record(self):
        host = self.started()
        host.unstoppable.add(fs.GATEWAY)
        self.assertEqual(self.down(host), 2)
        self.assertIn('CLEANUP_INCOMPLETE', self.out.getvalue())
        self.assertIsNotNone(self.record())
        host.unstoppable.clear()
        self.assertEqual(self.down(host), 0)
        self.assertIsNone(self.record())

    def test_reused_launch_pid_is_never_signalled(self):
        host = self.started()
        host.launch_leader()['ticks'] += 1
        self.assertEqual(self.down(host), 2)
        self.assertFalse(any('kill' in call for call in host.calls))

    def test_without_session_nothing_is_stopped(self):
        host = FakeHost()
        self.assertEqual(self.down(host), 0)
        host.procs.append(proc(40, STATIONARY_ARGV))
        self.assertEqual(self.down(host), 2)
        self.assertIn('launch:hsmibot_stationary.launch.py(pid 40)', self.out.getvalue())
        self.assertEqual(host.mutations(), [])

    def test_down_removes_only_the_session_record(self):
        host = self.started()
        state = self.tmp / 'state'
        self.assertEqual(self.down(host), 0)
        self.assertEqual(sorted(p.name for p in state.iterdir()), ['session.lock'])


class RoutingTests(unittest.TestCase):
    def test_minimal_and_other_profiles_keep_the_sb01_cli(self):
        with mock.patch('robot_ops.__main__.main', return_value=2) as legacy, mock.patch.object(fs, 'main') as full:
            self.assertEqual(fs.entry('up', ['--minimal', '--json']), 2)
            fs.entry('status', ['--profile', 'minimal'])
            fs.entry('down', ['--profile=minimal'])
            fs.entry('up', ['--profile', 'stationary-observation'])
        self.assertEqual([c.args[0] for c in legacy.call_args_list], [
            ['up', '--minimal', '--json'], ['bringup-status', '--profile', 'minimal'],
            ['down', '--profile=minimal'], ['up', '--profile', 'stationary-observation']])
        full.assert_not_called()

    def test_default_and_explicit_full_use_the_live_cli(self):
        with mock.patch('robot_ops.__main__.main') as legacy, mock.patch.object(fs, 'main', return_value=0) as full:
            fs.entry('up', ['--approve-live'])
            fs.entry('up', ['--profile', 'full', '--approve-live'])
            fs.entry('status', ['--profile=full', '--json'])
            fs.entry('down', [])
        self.assertEqual([c.args[0] for c in full.call_args_list], [
            ['up', '--approve-live'], ['up', '--approve-live'], ['status', '--json'], ['down']])
        legacy.assert_not_called()

    def test_minimal_plan_still_never_touches_the_system(self):
        out = io.StringIO()
        with mock.patch('subprocess.run') as run, mock.patch('subprocess.Popen') as popen, \
                mock.patch('sys.stdout', out), mock.patch('sys.stderr', io.StringIO()):
            code = fs.entry('up', ['--minimal', '--json'])
        report = json.loads(out.getvalue())
        self.assertEqual((code, report['profile'], report['dry_run'], report['actions']), (2, 'minimal', True, []))
        run.assert_not_called()
        popen.assert_not_called()

    def test_cli_refusal_is_exit_2_and_timeout_is_bounded(self):
        session = mock.Mock()
        with mock.patch('sys.stderr', io.StringIO()) as err:
            self.assertEqual(fs.main(['up', '--timeout', '5'], session=session), 2)
        self.assertIn('TIMEOUT_OUT_OF_RANGE', err.getvalue())
        session.up.assert_not_called()
        session.up.side_effect = fs.Refused('OPERATOR_APPROVAL_REQUIRED')
        with mock.patch('sys.stderr', io.StringIO()):
            self.assertEqual(fs.main(['up'], session=session), 2)
        session.up.assert_called_once_with(False, 180.0)

    def test_wrapper_scripts_parse_on_python310_and_call_entry(self):
        for name, command in (('robot-up', 'up'), ('robot-down', 'down'), ('robot-status', 'status')):
            text = (ROOT / 'scripts' / name).read_text()
            ast.parse(text, feature_version=(3, 10))
            self.assertIn("entry('%s', sys.argv[1:])" % command, text)
            self.assertTrue(os.access(ROOT / 'scripts' / name, os.X_OK))


class ProbeTests(unittest.TestCase):
    def test_sources_parse_on_container_python310(self):
        for path in (full_probe.__file__, fs.__file__, fs.LOCALIZATION_CONFIRM):
            ast.parse(Path(path).read_text(), feature_version=(3, 10))

    def test_attended_localization_client_cannot_publish_pose_goal_velocity_or_lease(self):
        source = fs.LOCALIZATION_CONFIRM.read_text()
        self.assertIn("create_client(SetBool, '/full/verify_localization')", source)
        for forbidden in ('create_publisher', '/initialpose', 'NavigateToPose', '/full/execution_lease',
                          '/full/cmd_vel', '/full/set_motor'):
            self.assertNotIn(forbidden, source)

    def test_runtime_probe_never_touches_motion_or_effect_topics(self):
        forbidden = ('/full/set_motor', '/full/cmd_vel_nav', '/full/cmd_vel_smoothed', '/full/cmd_vel_safe',
                     '/full/execution_lease', '/full/effect_request', '/full/effect_result', '/robot_agent/step_request')
        self.assertFalse(set(forbidden) & set(full_probe.SAMPLED))
        source = Path(full_probe.__file__).read_text()
        for call in ('create_publisher', 'ChangeState', 'NavigateToPose', 'ActionClient', 'verify_localization',
                     'initialpose', 'import serial'):
            self.assertFalse(call in source, call)
        self.assertEqual(source.count('create_subscription('), 1)
        self.assertEqual(full_probe.NAV2_LIFECYCLE, fs.NAV2)

    def test_process_roles(self):
        cases = {
            tuple(LAUNCH_ARGV): 'launch:' + fs.LAUNCH_FILE,
            tuple(STATIONARY_ARGV): 'launch:hsmibot_stationary.launch.py',
            ('ros2', 'launch', 'foxglove_bridge', 'foxglove_bridge_launch.xml'): 'launch:foxglove_bridge foxglove_bridge_launch.xml',
            tuple(FOXGLOVE_ARGV): 'foxglove_bridge',
            tuple(CHILDREN[2]): 'rrc', tuple(CHILDREN[3]): 'motor_bridge',
            tuple(CHILDREN[4]): 'environment_monitor', tuple(CHILDREN[5]): 'effects_agent',
            ('/home/ubuntu/ros2_ws/vision/.venv/bin/python', '-u', '/home/ubuntu/ros2_ws/vision/scripts/infer_person_server.py'): 'vision',
            ('python3', '-B', '-m', 'robot_mqtt_gateway.full_runtime', '--run-full-navigation'): 'gateway',
            ('ros2', 'run', 'robot_agent', 'robot_agent_node'): 'agent',
            ('/opt/ros/humble/lib/some_pkg/some_node', '--ros-args'): 'ros_node:some_node',
            ('/usr/bin/python3', '/opt/ros/humble/bin/_ros2_daemon', '--rmw-implementation', 'rmw_fastrtps_cpp'): None,
            ('python3', '-B', '-', 'runtime', '6.0'): None,
            ('bash',): None, ('sleep', 'infinity'): None,
        }
        for argv, role in cases.items():
            with self.subTest(argv=argv):
                self.assertEqual(fs.process_role(list(argv)), role)

    def test_proc_snapshot_skips_zombies_kernel_threads_and_self(self):
        with tempfile.TemporaryDirectory() as root:
            def add(pid, stat, cmdline):
                os.mkdir(os.path.join(root, str(pid)))
                Path(root, str(pid), 'stat').write_text(stat)
                Path(root, str(pid), 'cmdline').write_bytes(cmdline)
            tail = ' '.join(['0'] * 15) + ' 4242 0 0'  # fields 7..21, then starttime (22)
            # A container can give pytest PID 10, 11 or 12. Keep every fake PID
            # distinct from this process so the self-exclusion case remains real.
            launch_pid, zombie_pid, kernel_pid = range(os.getpid() + 1, os.getpid() + 4)
            add(launch_pid, f'{launch_pid} (ros2 (launch)) S 1 {launch_pid} {launch_pid} ' + tail,
                b'ros2\0launch\0x.launch.py\0')
            add(zombie_pid, f'{zombie_pid} (z) Z {launch_pid} {launch_pid} {launch_pid} ' + tail, b'')
            add(kernel_pid, f'{kernel_pid} (kthreadd) S 2 0 0 ' + tail, b'')
            add(os.getpid(), '%d (python) S 1 1 1 %s' % (os.getpid(), tail), b'python3\0')
            os.mkdir(os.path.join(root, 'self'))
            rows = full_probe.processes(root)['processes']
        self.assertEqual(rows, [dict(pid=launch_pid, ppid=1, pgid=launch_pid, sid=launch_pid,
                                    ticks=4242, argv=['ros2', 'launch', 'x.launch.py'])])

    def test_footprint_zones_and_pinned_map_match_the_committed_configuration(self):
        import yaml
        params = yaml.safe_load((ROOT / 'ros2_ws/src/navigation/config/nav2_params.yaml').read_text())
        monitor = params['collision_monitor']['ros__parameters']
        self.assertEqual(full_probe.ZONES, {'stop_zone': (0.20, 0.175), 'slowdown_zone': (0.40, 0.30)})
        for zone, (x, y) in full_probe.ZONES.items():
            self.assertEqual(monitor[zone]['points'], [x, y, x, -y, -x, -y, -x, y])
        active = json.loads((ROOT / 'ros2_ws/src/navigation/config/active-map.json').read_text())
        self.assertEqual(active['active_map']['map_name'],OFFICIAL_REGISTRATION['map_name'])
        from robot_agent import start_pose
        self.assertEqual(start_pose.OFFICIAL_MAP, fs.EXPECTED_MAP)

    def test_preflight_reports_failures_without_raising_off_robot(self):
        path = list(sys.path)
        self.addCleanup(setattr, sys, 'path', path)
        checks = full_probe.preflight(fs.EXPECTED_MAP)['checks']
        self.assertEqual([c['code'] for c in checks], [
            'ROS_HUMBLE', 'NO_TMP_OVERLAY', 'LAUNCH_FILES', 'ROS_PACKAGES', 'RF2O_ROBUST_INSTALLED',
            'COLLISION_MONITOR_HUMBLE', 'FOOTPRINT_ZONES', 'MAP_AND_START', 'VISION_MODELS', 'DEVICES', 'MEDIA_CAPTURE'])
        rows = {c['code']: c for c in checks}
        for code in ('LAUNCH_FILES', 'RF2O_ROBUST_INSTALLED', 'MAP_AND_START', 'VISION_MODELS'):
            self.assertFalse(rows[code]['ok'])
        self.assertTrue(all(type(c['ok']) is bool and len(c['detail']) <= 200 for c in checks))

    def test_rf2o_robust_needs_both_markers_a_workspace_prefix_and_a_build_newer_than_source(self):
        with tempfile.TemporaryDirectory() as ws:
            install = Path(ws, 'install/rf2o_laser_odometry')
            binary = install / 'lib/rf2o_laser_odometry/rf2o_laser_odometry_node'
            binary.parent.mkdir(parents=True)
            root = Path(ws, 'src/rf2o_laser_odometry')
            sources = (root / 'src/ScanPreprocessor.cpp', root / 'CMakeLists.txt',
                       root / 'include/rf2o_laser_odometry/ScanPreprocessor.hpp')
            now = time.time()
            for source in sources:
                source.parent.mkdir(parents=True, exist_ok=True)
                source.write_text('source')
                os.utime(source, (now, now))
            prefix = [str(install)]
            packages = types.ModuleType('ament_index_python.packages')
            packages.PackageNotFoundError = LookupError
            packages.get_package_prefix = lambda _name: prefix[0]

            def missing_share(name):
                raise LookupError(name)
            packages.get_package_share_directory = missing_share

            def rf2o(content, offset):
                binary.write_bytes(content)
                os.utime(binary, (now + offset, now + offset))
                with mock.patch.object(full_probe, 'WS', ws), mock.patch.object(sys, 'path', list(sys.path)), \
                        mock.patch.dict(sys.modules, {'ament_index_python': types.ModuleType('ament_index_python'),
                                                      'ament_index_python.packages': packages}):
                    checks = {c['code']: c for c in full_probe.preflight(fs.EXPECTED_MAP)['checks']}
                return checks['RF2O_ROBUST_INSTALLED']
            robust = b'\0rf2o\0normalized_beams\0INSUFFICIENT_VALID_SCAN_COVERAGE\0'
            self.assertTrue(rf2o(robust, 60)['ok'])
            result = rf2o(b'\0normalized_beams\0', 60)
            self.assertFalse(result['ok'])
            self.assertIn('lacks INSUFFICIENT_VALID_SCAN_COVERAGE', result['detail'])
            self.assertFalse(rf2o(b'legacy rf2o node', 60)['ok'])
            result = rf2o(robust, -60)
            self.assertFalse(result['ok'])
            self.assertIn('OLDER than RF2O source', result['detail'])
            prefix[0] = '/tmp/rf2o-robust-install/rf2o_laser_odometry'
            result = rf2o(robust, 60)
            self.assertFalse(result['ok'])
            self.assertIn('prefix /tmp/', result['detail'])

    def test_unknown_probe_mode_is_usage_error(self):
        with mock.patch('sys.stdout', io.StringIO()):
            self.assertEqual(full_probe.main(['probe', 'reset']), 64)


class RrcStartupTests(unittest.TestCase):
    """FULL must not write servo frames at RRC startup; legacy behaviour is unchanged."""

    def construct(self, full):
        writes = []

        class Board:
            def __getattr__(self, name):
                return lambda *args: writes.append(name)

        class Node:
            def __init__(self, _name):
                pass

            def declare_parameter(self, _name, _value):
                return None

            def get_parameter(self, name):
                return types.SimpleNamespace(value=full if name == 'full_navigation_only' else 'imu_link')

            def __getattr__(self, name):
                return lambda *args, **kwargs: mock.Mock()

        modules = {}
        for name, attributes in {
            'rclpy': dict(init=lambda *a: None, ok=lambda: True), 'rclpy.node': dict(Node=Node),
            'rclpy._rclpy_pybind11': dict(RCLError=RuntimeError, InvalidHandle=RuntimeError),
            'std_srvs': {}, 'std_srvs.srv': dict(Trigger=object),
            'sensor_msgs': {}, 'sensor_msgs.msg': dict(Imu=object, Joy=object),
            'std_msgs': {}, 'std_msgs.msg': dict(UInt16=object, Bool=object),
            'ros_robot_controller.ros_robot_controller_sdk': dict(Board=Board, PacketReportKeyEvents=object),
            'ros_robot_controller_msgs': {},
            'ros_robot_controller_msgs.srv': dict(GetBusServoState=object, GetPWMServoState=object),
            'ros_robot_controller_msgs.msg': {n: object for n in (
                'ButtonState', 'BuzzerState', 'MotorsState', 'BusServoState', 'LedState', 'SetBusServoState',
                'ServosPosition', 'SetPWMServoState', 'Sbus', 'OLEDState', 'RGBStates', 'PWMServoState')},
        }.items():
            module = types.ModuleType(name)
            module.__dict__.update(attributes)
            modules[name] = module
        path = ROOT / 'ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py'
        with mock.patch.dict(sys.modules, modules):
            spec = importlib.util.spec_from_file_location('rrc_node_under_test', path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            with mock.patch.object(module.RosRobotController, 'load_servo_offsets') as offsets:
                node = module.RosRobotController('ros_robot_controller')
                node.stop_publishers()
                node.stop_motors()
        return offsets.called, writes

    def test_full_mode_skips_servo_offsets_and_still_zeroes_motors(self):
        offsets, writes = self.construct(full=True)
        self.assertFalse(offsets)
        self.assertIn('set_motor_speed', writes)
        self.assertNotIn('pwm_servo_set_offset', writes)

    def test_legacy_mode_keeps_servo_offset_initialization(self):
        offsets, writes = self.construct(full=False)
        self.assertTrue(offsets)
        self.assertIn('set_motor_speed', writes)


if __name__ == '__main__':
    unittest.main()
