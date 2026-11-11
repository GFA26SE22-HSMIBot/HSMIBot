"""T06 MAPPING launch and mode selection: ROS launch API doubles and stub commands only; never starts ROS/Docker."""

import ast
import contextlib
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

from test_full_bringup import Process, fake_full_launch
from test_full_map_default import Action, fake_ros, NAV, ROOT

BRINGUP = ROOT / 'ops/bringup'
FULL_LAUNCH = ROOT / 'ros2_ws/src/bringup/launch/hsmibot_full.launch.py'
MAPPING_LAUNCH = ROOT / 'ros2_ws/src/bringup/launch/hsmibot_mapping.launch.py'
SLAM_BASE = ROOT / 'ros2_ws/src/slam/launch/include/slam_base.launch.py'
FULL_PATH = '/home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_full.launch.py'
MAPPING_PATH = '/home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_mapping.launch.py'
# Navigation/localization servers and every legacy motion node FULL already forbids.
FORBIDDEN_NODES = {'amcl', 'map_server', 'bt_navigator', 'controller_server', 'planner_server', 'behavior_server',
                   'controller', 'odom_publisher', 'joystick_control', 'init_pose', 'robot_agent'}


def stub_env(root, **extra):
    env = dict(PATH='%s:/usr/bin:/bin' % (root / 'bin'), HSMIBOT_BRINGUP_ENV=str(root / 'no-bringup.env'),
               HSMIBOT_MODE_DIR=str(root / 'mode'), TEST_CALLS=str(root / 'calls'),
               # The session file robot-up writes; hsmibot-launch.sh refuses to start without it.
               HSMIBOT_SESSION_ENV=str(root / 'launch.env'))
    env.update(extra)
    return env


def stub(root, name, body):
    path = root / 'bin' / name
    path.parent.mkdir(exist_ok=True)
    path.write_text('#!/bin/sh\n' + body)
    path.chmod(0o700)


class ModeSelectionTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        (self.root / 'mode').mkdir()

    def selected(self):
        result = subprocess.run(['bash', '-c', '. "%s"; mode_launch' % (BRINGUP / 'common.sh')],
                                env=stub_env(self.root), text=True, capture_output=True, timeout=10, check=True)
        return result.stdout.strip()

    def test_only_an_exact_mapping_file_selects_the_mapping_launch(self):
        mode = self.root / 'mode/mode'
        self.assertEqual(self.selected(), FULL_PATH)  # no file: today's FULL default
        for content, expected in ((b'MAPPING\n', MAPPING_PATH), (b'MAPPING', MAPPING_PATH),
                                  (b'NAVIGATION\n', FULL_PATH), (b'mapping\n', FULL_PATH), (b'MAPPING \n', FULL_PATH),
                                  (b'MAPPING\nNAVIGATION\n', FULL_PATH), (b'', FULL_PATH), (b'\xffMAPPING', FULL_PATH)):
            mode.write_bytes(content)
            with self.subTest(content=content):
                self.assertEqual(self.selected(), expected)
        mode.unlink()
        target = self.root / 'elsewhere'
        target.write_text('MAPPING\n')
        mode.symlink_to(target)
        self.assertEqual(self.selected(), FULL_PATH)
        mode.unlink()
        mode.mkdir()
        self.assertEqual(self.selected(), FULL_PATH)

    def session(self, **values):
        """What robot-up froze for the unit: capability values only, never a command."""
        lines = ['HSMIBOT_CAPTURE_ENABLED=' + values.pop('capture', 'false')]
        lines += ['%s=%s' % (key, value) for key, value in values.items()]
        (self.root / 'launch.env').write_text('\n'.join(lines) + '\n')

    def run_launch(self, session=True):
        if session:
            self.session()
        repo = self.root / 'repo'
        repo.mkdir(exist_ok=True)
        (repo / 'start_hsmibot.sh').write_text('#!/bin/sh\nprintf "start_hsmibot\\n" >> "$TEST_CALLS"\n')
        (repo / 'start_hsmibot.sh').chmod(0o700)
        stub(self.root, 'sleep', 'exit 0\n')
        # "docker exec ... test -s PID" reports no running launch; the final exec records its argv.
        stub(self.root, 'docker', 'printf "docker %s\\n" "$*" >> "$TEST_CALLS"\n'
                                  'case "$*" in *"test -s"*) exit 1 ;; esac\nexit 0\n')
        result = subprocess.run(['bash', str(BRINGUP / 'hsmibot-launch.sh')], env=stub_env(self.root, HSMIBOT_REPO=str(repo)),
                                text=True, capture_output=True, timeout=30)
        self.result = result
        if session:
            self.assertEqual(result.returncode, 0, result.stderr)
        return (self.root / 'calls').read_text().splitlines() if (self.root / 'calls').exists() else []

    def test_launch_script_execs_the_selected_launch_in_the_ros_container(self):
        calls = self.run_launch()
        self.assertEqual(calls[0], 'start_hsmibot')
        self.assertIn('exec ros2 launch ' + FULL_PATH + ' camera:=true vision:=true', calls[-1])
        (self.root / 'calls').unlink()
        (self.root / 'mode/mode').write_text('MAPPING\n')
        calls = self.run_launch()
        # MAPPING keeps the camera (Camera Live) but not the Vision Worker, whose load starved odometry.
        self.assertIn('exec ros2 launch ' + MAPPING_PATH + ' camera:=true vision:=false', calls[-1])
        self.assertIn('-e need_compile=False', calls[-1])

    def test_the_unit_refuses_to_launch_without_a_robot_up_session(self):
        # Manual bringup: a reboot clears the session file, and a stray `systemctl start` finds none,
        # so neither can bring the robot up unattended.
        self.run_launch(session=False)
        self.assertEqual(self.result.returncode, 78)
        self.assertIn('HSMIBOT_NO_MANAGED_SESSION', self.result.stderr)
        self.assertEqual(self.run_launch(session=False), [], 'nothing was started')
        # A symlinked session file is refused as well, never followed.
        (self.root / 'elsewhere.env').write_text('HSMIBOT_CAPTURE_ENABLED=true\n')
        (self.root / 'launch.env').symlink_to(self.root / 'elsewhere.env')
        result = subprocess.run(['bash', str(BRINGUP / 'hsmibot-launch.sh')],
                                env=stub_env(self.root, HSMIBOT_REPO=str(self.root / 'repo')),
                                text=True, capture_output=True, timeout=30)
        self.assertEqual(result.returncode, 78)

    def test_the_launch_carries_the_capabilities_the_session_froze(self):
        effects = self.root / 'effects.env'
        effects.write_text('HSMIBOT_STREAM_PORT=8081\n')
        self.session(capture='true', HSMIBOT_CAPTURE_ROOT='/capture-ssd/media',
                     HSMIBOT_CAPTURE_SSD_MOUNT='/capture-ssd', HSMIBOT_CAPTURE_HOST_FS_UUID='uuid-1',
                     HSMIBOT_EFFECTS_ENV=str(effects))
        calls = self.run_launch(session=False)
        exec_call = calls[-1]
        for flag in ('-u ubuntu', '-e ROS_DOMAIN_ID=0', '-e RMW_IMPLEMENTATION=rmw_fastrtps_cpp',
                     '-e HSMIBOT_CAPTURE_ENABLED=true', '-e HSMIBOT_CAPTURE_ROOT=/capture-ssd/media',
                     '-e HSMIBOT_CAPTURE_SSD_MOUNT=/capture-ssd', '-e HSMIBOT_CAPTURE_HOST_FS_UUID=uuid-1',
                     '--env-file ' + str(effects), 'setsid --wait bash -c'):
            self.assertIn(flag, exec_call)
        self.assertIn('deptrum_ws/install/setup.bash', exec_call)

    def test_the_launch_hands_the_motor_bridge_the_configured_linear_ceiling(self):
        # The Gateway container gets it from hsmibot-containers.sh; the bridge runs in this exec.
        self.session()
        self.assertNotIn('HSMIBOT_MAX_LINEAR_SPEED', self.run_launch(session=False)[-1])
        (self.root / 'calls').unlink()
        (self.root / 'no-bringup.env').write_text('HSMIBOT_MAX_LINEAR_SPEED=0.30\n')
        self.assertIn('-e HSMIBOT_MAX_LINEAR_SPEED=0.30', self.run_launch(session=False)[-1])

    def test_capture_paths_are_omitted_when_capture_is_off(self):
        self.session()  # capture disabled
        exec_call = self.run_launch(session=False)[-1]
        self.assertIn('-e HSMIBOT_CAPTURE_ENABLED=false', exec_call)
        self.assertNotIn('HSMIBOT_CAPTURE_ROOT', exec_call)
        self.assertNotIn('--env-file', exec_call)

    def test_restart_gateway_restarts_only_the_gateway_container(self):
        stub(self.root, 'docker', 'printf "docker %s\\n" "$*" >> "$TEST_CALLS"\n')
        result = subprocess.run(['bash', str(BRINGUP / 'hsmibot-containers.sh'), 'restart-gateway'],
                                env=stub_env(self.root), text=True, capture_output=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((self.root / 'calls').read_text().splitlines(), ['docker restart -t 15 hsmibot-full-gateway'])

    def test_probe_is_read_only_and_reuses_the_launch_pid_file(self):
        stub(self.root, 'docker', 'printf "docker %s\\n" "$*" >> "$TEST_CALLS"\n'
                                  'echo "42 python3 ros2 launch ' + MAPPING_PATH + '"\n')
        result = subprocess.run(['bash', str(BRINGUP / 'hsmibot-launch-probe.sh')], env=stub_env(self.root),
                                text=True, capture_output=True, timeout=10)
        self.assertEqual(result.stdout.strip(), '42 python3 ros2 launch ' + MAPPING_PATH)
        [call] = (self.root / 'calls').read_text().splitlines()
        self.assertTrue(call.startswith('docker exec gfa26se22-hsmibot-ros bash -c test -s /tmp/hsmibot-full-launch.pid'))
        for forbidden in ('kill -INT', 'kill -TERM', 'rm ', 'pkill'):
            self.assertNotIn(forbidden, call)

    def test_stop_script_reaps_mapping_children_and_containers_mount_the_mode_dir(self):
        stop = (BRINGUP / 'hsmibot-stop-launch.sh').read_text()
        for pattern in ('slam_toolbox_node', 'nav2_velocity_smoother/velocity_smoother',
                        'nav2_collision_monitor/collision_monitor', 'nav2_lifecycle_manager/lifecycle_manager'):
            self.assertIn(pattern, stop)
        containers = (BRINGUP / 'hsmibot-containers.sh').read_text()
        self.assertIn('MODE=(-e "HSMIBOT_MODE_DIR=$MODE_DIR" -v "$MODE_DIR:$MODE_DIR")', containers)
        self.assertIn('TELEMETRY_MODE=(-v "$MODE_DIR:$MODE_DIR:ro")', containers)
        # The ROS launch is still never started from a container script.
        self.assertNotIn('ros2 launch', containers)


@contextlib.contextmanager
def fake_mapping_launch():
    with fake_full_launch():
        module = types.ModuleType('launch_ros.actions')
        module.__dict__.update(Node=Action)
        with mock.patch.dict(sys.modules, {'launch_ros.actions': module}):
            yield


class MappingLaunchTests(unittest.TestCase):
    def setUp(self):
        with fake_mapping_launch():
            self.module = runpy.run_path(str(MAPPING_LAUNCH))
            self.actions = self.module['generate_launch_description']().args[0]
            self.full_chain = runpy.run_path(str(FULL_LAUNCH))['motor_chain']()
        self.timers = {a.kwargs['period']: a.kwargs['actions'] for a in self.actions if 'period' in a.kwargs}

    def includes(self, actions):
        return {a.args[0].args[0]: dict(a.kwargs['launch_arguments']) for a in actions
                if a.args and isinstance(a.args[0], Action) and 'launch_arguments' in a.kwargs}

    def nodes(self, actions):
        return {a.kwargs['name']: a.kwargs for a in actions if 'executable' in a.kwargs}

    def test_parses_on_the_pi_python(self):
        ast.parse(MAPPING_LAUNCH.read_text(), feature_version=(3, 10))

    def test_sensors_as_full_then_async_slam_and_the_full_safety_chain(self):
        stationary = self.includes(self.actions)
        self.assertEqual(list(stationary), ['/home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_stationary.launch.py'])
        arguments = next(iter(stationary.values()))
        self.assertEqual(arguments['lidar'], 'true')
        defaults = {a.args[0]: a.kwargs['default_value'] for a in self.actions if 'default_value' in a.kwargs}
        self.assertEqual(defaults, dict(camera='false', vision='false'))
        self.assertEqual(set(self.timers), {14.0, 20.0})
        slam = self.includes(self.timers[14.0])
        self.assertEqual(list(slam), ['/home/ubuntu/ros2_ws/src/slam/launch/include/slam_base.launch.py'])
        self.assertEqual(slam[list(slam)[0]], dict(use_sim_time='false', map_frame='map', odom_frame='odom',
                                                   base_frame='base_footprint', scan_topic='scan_raw',
                                                   enable_save='true', async_mode='true'))
        nodes = self.nodes(self.timers[14.0])
        self.assertEqual(set(nodes), {'velocity_smoother', 'collision_monitor', 'lifecycle_manager_mapping'})
        lifecycle = nodes['lifecycle_manager_mapping']['parameters'][0]
        self.assertEqual(lifecycle, dict(use_sim_time=False, autostart=True,
                                         node_names=['velocity_smoother', 'collision_monitor']))
        params = '/home/ubuntu/ros2_ws/src/navigation/config/nav2_params.yaml'
        self.assertEqual(nodes['velocity_smoother']['parameters'], [params])
        self.assertEqual(nodes['collision_monitor']['parameters'],
                         [params, {'stop_zone.enabled': False, 'slowdown_zone.enabled': False}])

    def test_safety_chain_remaps_are_identical_to_full_navigation(self):
        with fake_ros(), mock.patch.dict(os.environ, {'need_compile': 'False'}):
            launch = runpy.run_path(str(NAV / 'launch/include/navigation_base.launch.py'))
            full = {n.kwargs['name']: n.kwargs for n in launch['composable_nodes'](
                dict(full_navigation='true', use_namespace='false'))}
        nodes = self.nodes(self.timers[14.0])
        for name in ('velocity_smoother', 'collision_monitor'):
            self.assertEqual(nodes[name]['remappings'], full[name]['remappings'], name)
            self.assertEqual(nodes[name]['package'], full[name]['package'])
        self.assertIn(('cmd_vel', '/full/cmd_vel_nav'), nodes['velocity_smoother']['remappings'])
        self.assertIn(('cmd_vel_smoothed', '/full/cmd_vel_smoothed'), nodes['velocity_smoother']['remappings'])

    def test_motor_chain_is_exactly_the_full_one_and_fatal_on_exit(self):
        actions = self.timers[20.0]
        processes = [a for a in actions if isinstance(a, Process) and a.name != 'hsmibot_effects']
        expected = [a for a in self.full_chain if isinstance(a, Process)]
        self.assertEqual([p.name for p in processes], ['hsmibot_rrc', 'hsmibot_motor_bridge'])
        for actual, reference in zip(processes, expected):
            self.assertEqual(actual.kwargs, reference.kwargs)
        rrc = processes[0].kwargs['cmd']
        self.assertEqual(rrc[:4], ['flock', '-n', '-F', '/tmp/hsmibot-full-rrc.lock'])
        self.assertIn('full_navigation_only:=true', rrc)
        self.assertIn('/ros_robot_controller/set_motor:=/full/set_motor', rrc)
        watched = [a.args[0].kwargs['target_action'].name for a in actions if not isinstance(a, Process)]
        self.assertEqual(sorted(watched), ['hsmibot_motor_bridge', 'hsmibot_rrc'])

    def test_camera_live_comes_from_the_same_effects_agent_as_full(self):
        [effects] = [a for a in self.timers[20.0] if isinstance(a, Process) and a.name == 'hsmibot_effects']
        with fake_mapping_launch():
            reference = runpy.run_path(str(FULL_LAUNCH))['effects_agent']()
        self.assertEqual(effects.kwargs, reference.kwargs)
        self.assertEqual(effects.kwargs['cmd'], ['python3', '-B', '-m', 'robot_agent.effects_agent'])

    def test_no_navigation_servers_and_no_legacy_motion_path(self):
        everything = list(self.actions) + [a for actions in self.timers.values() for a in actions]
        names = set(self.nodes(everything)) | {a.name for a in everything if isinstance(a, Process)}
        self.assertFalse(names & FORBIDDEN_NODES)
        for path in list(self.includes(everything)):
            for forbidden in ('robot.launch.py', 'hsmibot_registered_map', 'navigation', 'slam.launch.py'):
                self.assertNotIn(forbidden, path)
        for node in self.nodes(everything).values():
            for _source, target in node['remappings']:
                if 'cmd_vel' in target:
                    self.assertTrue(target.startswith('/full/'), target)
        text = MAPPING_LAUNCH.read_text()
        code = '\n'.join(line for line in text.splitlines() if not line.lstrip().startswith('#'))
        for forbidden in ("'robot.launch.py'", 'include/robot.launch', 'odom_publisher', 'joystick', 'full_runtime',
                          'amcl', 'map_server', "'cmd_vel_nav'"):
            self.assertNotIn(forbidden, code.split('"""', 2)[-1])


class SlamBaseTests(unittest.TestCase):
    def setup(self, **context):
        rewritten = types.ModuleType('nav2_common.launch')
        rewritten.RewrittenYaml = Action
        with fake_ros(), mock.patch.dict(sys.modules, {'nav2_common.launch': rewritten}), \
                mock.patch.dict(os.environ, {'need_compile': 'False'}):
            launch = runpy.run_path(str(SLAM_BASE))
            return launch['launch_setup'](context)

    def test_async_mode_is_opt_in_and_legacy_default_stays_sync(self):
        node = self.setup()[-1]
        self.assertEqual((node.kwargs['package'], node.kwargs['executable'], node.kwargs['name']),
                         ('slam_toolbox', 'sync_slam_toolbox_node', 'slam_toolbox'))
        node = self.setup(async_mode='true')[-1]
        self.assertEqual(node.kwargs['executable'], 'async_slam_toolbox_node')
        self.assertIn(('/map', 'map'), node.kwargs['remappings'])
        with self.assertRaisesRegex(RuntimeError, 'INVALID_SLAM_ASYNC_MODE_FLAG'):
            self.setup(async_mode='yes')


if __name__ == '__main__':
    unittest.main()
