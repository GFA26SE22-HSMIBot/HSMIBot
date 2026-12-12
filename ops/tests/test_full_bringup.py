"""Boot-time FULL bring-up: start pose seeding, the single launch and host scripts. No ROS, Docker or devices."""

import ast
import contextlib
import json
import math
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

import yaml

from test_full_map_default import Action, Configuration, evaluate, fake_ros, NAV, NEW_MAP, REGISTERED_MAP, ROOT
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_ops import active_map

MAPS = ROOT / active_map.MAPS_REL
BRINGUP = ROOT / 'ops/bringup'
FULL_LAUNCH = ROOT / 'ros2_ws/src/bringup/launch/hsmibot_full.launch.py'
EXAMPLE = NAV / 'config/start-pose.json.example'


class StartPoseTests(unittest.TestCase):
    def setUp(self):
        with fake_ros():
            self.launch = runpy.run_path(str(NAV / 'launch/hsmibot_registered_map.launch.py'))
        self.map = MAPS / NEW_MAP
        self.params = yaml.safe_load(self.map.read_bytes())
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.tmp = Path(self.directory.name)

    def record(self, **changes):
        value = json.loads(EXAMPLE.read_text())
        value.update(changes)
        path = self.tmp / 'start-pose.json'
        path.write_text(json.dumps(value))
        return path

    def pose(self, path):
        return self.launch['start_pose'](path, self.map, self.params)

    def test_example_is_free_test_data_not_a_measured_site_pose(self):
        pose = self.pose(EXAMPLE)
        self.assertEqual(pose, dict(x=1.2, y=-2.3, yaw=0.0, endpoint_key='START'))

    def test_rejects_wrong_map_shape_and_values(self):
        cases = dict(
            wrong_map=dict(map_name='map_other.yaml'), bad_version=dict(schema_version='2.0'),
            bad_key=dict(endpoint_key='START POINT'), string_x=dict(x='1.0'), bool_y=dict(y=True),
            yaw_range=dict(yaw=math.pi + 0.01), outside_x=dict(x=40.0), outside_y=dict(y=-30.0))
        for name, change in cases.items():
            with self.subTest(name), self.assertRaises(ValueError):
                self.pose(self.record(**change))
        value = json.loads(EXAMPLE.read_text())
        for name, text in (('extra_key', json.dumps(dict(value, z=0.0))), ('nan', EXAMPLE.read_text().replace('"x": 1.2,', '"x": NaN,'))):
            path = self.tmp / (name + '.json')
            path.write_text(text)
            with self.subTest(name), self.assertRaises(ValueError):
                self.pose(path)

    def test_map_bounds_follow_origin_resolution_and_image(self):
        width, height, _, _ = self.launch['_validation'].pgm(self.map.parent / self.params['image'])
        ox, oy = self.params['origin'][:2]
        top = (ox + width * self.params['resolution'], oy + height * self.params['resolution'])
        for x, y in ((top[0], oy), (ox, top[1]), top, (top[0] + 0.01, oy)):
            with self.subTest(x=x, y=y), self.assertRaisesRegex(ValueError, 'outside the map'):
                self.pose(self.record(x=x, y=y))

    def test_seeded_params_only_change_amcl_initial_pose(self):
        source = NAV / 'config/nav2_params.yaml'
        before = source.read_bytes()
        target = self.launch['seeded_params'](source, dict(x=1.0, y=-0.5, yaw=1.57), self.tmp)
        self.assertEqual(source.read_bytes(), before)
        original, seeded = yaml.safe_load(before), yaml.safe_load(target.read_bytes())
        amcl = seeded['amcl']['ros__parameters']
        self.assertIs(amcl['set_initial_pose'], True)
        self.assertEqual(amcl['initial_pose'], dict(x=1.0, y=-0.5, z=0.0, yaw=1.57))
        for key in ('set_initial_pose', 'initial_pose'):
            original['amcl']['ros__parameters'].pop(key)
            amcl.pop(key)
        self.assertEqual(seeded, original)


class RegisteredMapFlagTests(unittest.TestCase):
    def invoke(self, pose_config, *, map_config=None, **flags):
        with fake_ros():
            launch = runpy.run_path(str(NAV / 'launch/hsmibot_registered_map.launch.py'))
        function = launch['_verify_map']
        context = dict(map_yaml='', map_yaml_sha256='', map_image_sha256='', **flags)
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(function.__globals__, {
                'MAP_ROOT': MAPS, 'NAVIGATION_ROOT': NAV, 'MAP_CONFIG': map_config or ROOT / active_map.CONFIG_REL,
                'START_POSE_CONFIG': pose_config, 'PARAMS_FILE': NAV / 'config/nav2_params.yaml'}), \
                mock.patch.object(launch['seeded_params'], '__defaults__', (directory,)):
            include = function(context)[0]
            arguments = {key: evaluate(value, {}) for key, value in dict(include.kwargs['launch_arguments']).items()}
            params = yaml.safe_load(Path(arguments['params_file']).read_bytes())
        return arguments, params['amcl']['ros__parameters']

    def test_defaults_keep_autostart_off_and_amcl_unseeded(self):
        arguments, amcl = self.invoke(EXAMPLE)
        self.assertEqual(arguments['autostart'], 'false')
        self.assertEqual(arguments['params_file'], str(NAV / 'config/nav2_params.yaml'))
        self.assertIs(amcl['set_initial_pose'], False)

    def test_full_bringup_flags_seed_amcl_from_the_measured_pose(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'active-map.json'
            config.write_text(json.dumps(dict(schema_version='1.0', active_map=active_map.fingerprint(ROOT, NEW_MAP))))
            arguments, amcl = self.invoke(EXAMPLE, map_config=config, autostart='true', start_pose='auto')
        self.assertEqual(arguments['autostart'], 'true')
        self.assertNotEqual(arguments['params_file'], str(NAV / 'config/nav2_params.yaml'))
        self.assertIs(amcl['set_initial_pose'], True)
        self.assertEqual(amcl['initial_pose'], dict(x=1.2, y=-2.3, z=0.0, yaw=0.0))

    def test_auto_without_a_measured_pose_never_guesses(self):
        arguments, amcl = self.invoke(NAV / 'config/missing-start-pose.json', autostart='true', start_pose='auto')
        self.assertNotEqual(arguments['params_file'], str(NAV / 'config/nav2_params.yaml'))
        self.assertIs(amcl['set_initial_pose'], False)
        self.assertNotIn('initial_pose', amcl)

    def test_auto_invalid_keeps_manual_localization_and_sensor_diagnostics(self):
        with tempfile.TemporaryDirectory() as directory:
            invalid = Path(directory) / 'start-pose.json'
            invalid.write_text('{"schema_version":"bad"}')
            arguments, amcl = self.invoke(invalid, autostart='true', start_pose='auto')
        self.assertEqual(arguments['autostart'], 'true')
        self.assertIs(amcl['set_initial_pose'], False)
        self.assertNotIn('initial_pose', amcl)

    def test_required_pose_missing_or_invalid_flags_abort(self):
        with self.assertRaisesRegex(RuntimeError, 'START_POSE_VERIFICATION_FAILED'):
            self.invoke(NAV / 'config/missing-start-pose.json', start_pose='true')
        for flags in (dict(autostart='yes'), dict(start_pose='on')):
            with self.subTest(flags), self.assertRaisesRegex(RuntimeError, 'INVALID_BRINGUP_FLAG'):
                self.invoke(EXAMPLE, **flags)


class Process(Action):
    @property
    def name(self):
        return self.kwargs['name']


@contextlib.contextmanager
def fake_full_launch():
    with fake_ros():
        extra = {
            'launch.actions': {name: Action for name in (
                'DeclareLaunchArgument', 'EmitEvent', 'IncludeLaunchDescription', 'RegisterEventHandler',
                'TimerAction')} | {'ExecuteProcess': Process},
            'launch.event_handlers': {'OnProcessExit': Action},
        }
        for name, attributes in extra.items():
            module = types.ModuleType(name)
            module.__dict__.update(attributes)
            sys.modules[name] = module
        yield


class FullLaunchTests(unittest.TestCase):
    def setUp(self):
        with fake_full_launch(), mock.patch.dict(os.environ, {'PYTHONPATH': '/opt/ros/humble/lib/python3.10/site-packages'}):
            self.actions = runpy.run_path(str(FULL_LAUNCH))['generate_launch_description']().args[0]
        self.includes = [a for a in self.actions if a.args and type(a.args[0]).__name__ == 'Action' and 'launch_arguments' in a.kwargs]
        self.timers = {a.kwargs['period']: a.kwargs['actions'] for a in self.actions if 'period' in a.kwargs}

    def test_parses_on_the_pi_python(self):
        ast.parse(FULL_LAUNCH.read_text(), feature_version=(3, 10))

    def test_media_capture_is_opt_in_respawned_in_the_launch_group(self):
        with fake_full_launch(), mock.patch.dict(os.environ, {'HSMIBOT_CAPTURE_ENABLED': 'true'}):
            actions = runpy.run_path(str(FULL_LAUNCH))['generate_launch_description']().args[0]
        timer = next(a for a in actions if a.kwargs.get('period') == 20.0)
        media = next(a for a in timer.kwargs['actions'] if isinstance(a, Process)
                     and a.name == 'hsmibot_media_capture')
        self.assertEqual(media.kwargs['cmd'], ['python3', '-B', '-m', 'robot_agent.media.node'])
        self.assertTrue(media.kwargs['respawn'])
        self.assertEqual(media.kwargs['respawn_delay'], 5.0)
        self.assertEqual(media.kwargs['sigterm_timeout'], '10')
        self.assertNotIn('setsid', media.kwargs['cmd'])
        self.assertNotIn('hsmibot_media_capture', [a.name for a in self.timers[20.0] if isinstance(a, Process)])

    def test_invalid_capture_enable_flag_rejects_launch(self):
        with fake_full_launch(), mock.patch.dict(os.environ, {'HSMIBOT_CAPTURE_ENABLED': 'yes'}):
            with self.assertRaisesRegex(ValueError, 'HSMIBOT_CAPTURE_ENABLED'):
                runpy.run_path(str(FULL_LAUNCH))['generate_launch_description']()

    def test_sensors_camera_and_vision_start_first(self):
        include, = self.includes
        self.assertTrue(include.args[0].args[0].endswith('bringup/launch/hsmibot_stationary.launch.py'))
        arguments = dict(include.kwargs['launch_arguments'])
        self.assertEqual(arguments['lidar'], 'true')
        self.assertEqual({arguments['camera'].name, arguments['vision'].name}, {'camera', 'vision'})
        self.assertEqual(arguments['ir_enable'].name, 'ir_enable')
        defaults = {a.args[0]: a.kwargs['default_value'] for a in self.actions if 'default_value' in a.kwargs}
        self.assertEqual(defaults, dict(camera='true', vision='true', ir_enable='false'))

    def test_nav2_waits_for_odometry_then_autostarts_on_the_full_graph(self):
        (nav2,) = self.timers[14.0]
        self.assertTrue(nav2.args[0].args[0].endswith('navigation/launch/hsmibot_registered_map.launch.py'))
        self.assertEqual(dict(nav2.kwargs['launch_arguments']),
                         dict(full_navigation='true', autostart='true', start_pose='auto'))

    def test_actuation_chain_is_singleton_and_fatal_on_exit(self):
        actions = self.timers[20.0]
        processes = {a.name: a for a in actions if isinstance(a, Process)}
        self.assertEqual(set(processes), {'hsmibot_rrc', 'hsmibot_motor_bridge',
                                          'hsmibot_environment', 'hsmibot_effects'})
        rrc = processes['hsmibot_rrc'].kwargs['cmd']
        self.assertEqual(rrc[:4], ['flock', '-n', '-F', '/tmp/hsmibot-full-rrc.lock'])
        self.assertIn('full_navigation_only:=true', rrc)
        self.assertIn('/ros_robot_controller/set_motor:=/full/set_motor', rrc)
        self.assertIn('controller.minimal_motor_bridge', processes['hsmibot_motor_bridge'].kwargs['cmd'])
        self.assertFalse(processes['hsmibot_rrc'].kwargs['respawn'])
        self.assertFalse(processes['hsmibot_motor_bridge'].kwargs['respawn'])
        self.assertTrue(processes['hsmibot_effects'].kwargs['respawn'])
        self.assertTrue(processes['hsmibot_environment'].kwargs['respawn'])
        self.assertIn('robot_agent.environment_monitor', processes['hsmibot_environment'].kwargs['cmd'])
        watched = [a.args[0].kwargs['target_action'].name for a in actions if not isinstance(a, Process)]
        self.assertEqual(sorted(watched), ['hsmibot_motor_bridge', 'hsmibot_rrc'])

    def test_sources_are_prepended_without_dropping_the_ros_path(self):
        path = self.timers[20.0][0].kwargs['additional_env']['PYTHONPATH'].split(':')
        self.assertEqual(path[0], '/home/ubuntu/ros2_ws/src/robot_mqtt_gateway')
        self.assertEqual(path[-1], '/opt/ros/humble/lib/python3.10/site-packages')

    def test_launch_never_starts_the_gateway_or_legacy_motion(self):
        text = FULL_LAUNCH.read_text()
        for forbidden in ('full_runtime', 'odom_publisher', 'ros_robot_controller.launch.py', 'cmd_vel'):
            self.assertNotIn(forbidden, text)


class HostScriptTests(unittest.TestCase):
    SCRIPTS = sorted(BRINGUP.glob('*.sh')) + [BRINGUP / name for name in ('robot-up', 'robot-down', 'robot-status')]

    def run_live_up(self, *arguments, service_exit=0, containers_exit=0):
        """Run the real wrapper with only stub commands/helpers reachable."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            script = root / 'robot-up'
            script.write_bytes((BRINGUP / 'robot-up').read_bytes())
            commands = root / 'bin'
            commands.mkdir()
            calls = root / 'calls'
            stubs = {
                commands / 'readlink': 'printf "readlink\\n" >> "$TEST_CALLS"\nprintf "%s\\n" "$2"\n',
                commands / 'dirname': 'printf "dirname\\n" >> "$TEST_CALLS"\nprintf "%s\\n" "${1%/*}"\n',
                commands / 'sudo': 'printf "sudo:%s\\n" "$*" >> "$TEST_CALLS"\nexit "$TEST_SERVICE_EXIT"\n',
                root / 'hsmibot-containers.sh':
                    'printf "containers:%s\\n" "$*" >> "$TEST_CALLS"\nexit "$TEST_CONTAINERS_EXIT"\n',
            }
            for path, body in stubs.items():
                path.write_text('#!/bin/sh\n' + body)
                path.chmod(0o700)
            env = dict(PATH=str(commands), TEST_CALLS=str(calls),
                       TEST_SERVICE_EXIT=str(service_exit), TEST_CONTAINERS_EXIT=str(containers_exit))
            result = subprocess.run(['/bin/bash', str(script), *arguments], cwd=root, env=env,
                                    text=True, capture_output=True, timeout=5)
            return result, calls.read_text().splitlines() if calls.exists() else []

    def test_live_up_rejects_every_argument_before_any_bringup_command(self):
        cases = (('--minimal',), ('--profile', 'minimal'), ('--full',), ('--help',),
                 ('--',), ('unexpected',), ('',), ('--minimal', '--json'),
                 ('synthetic-private-marker',))
        for arguments in cases:
            with self.subTest(arguments=arguments):
                result, calls = self.run_live_up(*arguments)
                self.assertEqual(result.returncode, 64, result.stderr)
                self.assertEqual(calls, [])
                self.assertEqual(result.stdout, '')
                self.assertIn('unsupported arguments', result.stderr)
                self.assertIn('usage: robot-up', result.stderr)
                self.assertIn('FULL only', result.stderr)
                self.assertNotIn('synthetic-private-marker', result.stderr)

    def test_live_up_without_arguments_keeps_full_start_order(self):
        result, calls = self.run_live_up()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, ['readlink', 'dirname',
                                'sudo:systemctl start hsmibot-robot.service', 'containers:start'])
        self.assertIn('robot-up: started; localization remains UNVERIFIED', result.stdout)
        self.assertEqual(result.stderr, '')

    def test_live_up_service_failure_never_starts_containers(self):
        result, calls = self.run_live_up(service_exit=23)
        self.assertEqual(result.returncode, 23)
        self.assertEqual(calls, ['readlink', 'dirname', 'sudo:systemctl start hsmibot-robot.service'])
        self.assertNotIn('robot-up: started', result.stdout)

    def test_live_up_container_failure_never_claims_started(self):
        result, calls = self.run_live_up(containers_exit=24)
        self.assertEqual(result.returncode, 24)
        self.assertEqual(calls[-1], 'containers:start')
        self.assertNotIn('robot-up: started', result.stdout)

    def test_scripts_parse_and_are_executable(self):
        for script in self.SCRIPTS:
            with self.subTest(script.name):
                subprocess.run(['bash', '-n', str(script)], check=True)
                if script.name != 'common.sh':
                    self.assertTrue(os.access(script, os.X_OK))

    def test_status_never_subscribes_to_the_motor_command_topic(self):
        code = [l for l in (BRINGUP / 'hsmibot-status.sh').read_text().splitlines() if not l.lstrip().startswith('#')]
        self.assertNotIn('/full/set_motor', '\n'.join(code))

    def test_unit_is_templated_and_restarts_the_whole_stack(self):
        unit = (BRINGUP / 'systemd/hsmibot-robot.service').read_text()
        for line in ('ExecStart=@REPO@/ops/bringup/hsmibot-launch.sh', 'ExecStop=@REPO@/ops/bringup/hsmibot-stop-launch.sh',
                     'User=@USER@', 'Restart=always', 'Requires=docker.service', 'WantedBy=multi-user.target'):
            self.assertIn(line, unit)

    def test_containers_neither_require_nor_mount_an_expiring_authority_review(self):
        text = (BRINGUP / 'hsmibot-containers.sh').read_text()
        self.assertNotIn('authority-full-review.json', text)
        self.assertNotIn('authority-full-review.json', (BRINGUP / 'bringup.env.example').read_text())
        self.assertIn('gateway.full.json:/run/mqtt/gateway.full.json:ro', text)
        example = json.loads((ROOT / 'ops/mqtt/gateway.full.json.example').read_bytes())
        self.assertNotIn('authority_review_file', example)
        self.assertEqual(example['profile'], 'full_navigation')

    def test_containers_never_restart_themselves_and_use_a_new_v2_journal(self):
        text = (BRINGUP / 'hsmibot-containers.sh').read_text()
        # Manual bring-up: robot-up starts these and robot-down stops them, so an unexpected reboot
        # must not reconnect the Robot to the Broker with no ROS stack behind it. Both systemd units
        # are disabled for the same reason.
        self.assertIn('--restart no', text)
        for policy in ('unless-stopped', 'always', 'on-failure'):
            self.assertNotIn('--restart ' + policy, text)
        # One policy for both containers: they are created from the same hardened argument list, so
        # the flag is set exactly once in code (comments aside) and both creates reuse it.
        code = [line for line in text.splitlines() if not line.lstrip().startswith('#')]
        self.assertEqual(sum(line.count('--restart') for line in code), 1)
        self.assertTrue(any(line.startswith('HARDENED=(--restart no ') for line in code))
        self.assertIn('"${HARDENED[@]}"', text)
        self.assertEqual(text.count('"${HARDENED[@]}"'), 2, 'gateway and telemetry')
        self.assertIn('--cap-drop ALL', text)
        self.assertIn('/var/lib/hsmibot-v2/journal', (BRINGUP / 'common.sh').read_text())
        self.assertNotIn('hsmibot-c8', (BRINGUP / 'common.sh').read_text() + (BRINGUP / 'bringup.env.example').read_text())

    def test_the_broker_and_face_ai_keep_their_own_restart_policies(self):
        """Only the Gateway/telemetry pair changed; nothing else was swept along with it."""
        self.assertIn('restart: unless-stopped', (ROOT / 'ops/mqtt/broker/compose.yaml').read_text())
        # Local Face AI is retired from FULL bringup; robot-up no longer owns its restart policy.
        face_ai = (BRINGUP / 'FACE-AI.md').read_text()
        self.assertIn('Local Face AI retired', face_ai)
        self.assertNotIn('unless-stopped', face_ai)

    def run_status(self, rows, register=True):
        """The real hsmibot-status.sh with fake docker/systemctl and a temporary checkout; nothing runs."""
        import shutil
        import sys
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            maps, config = root / 'ros2_ws/src/slam/maps', root / 'ros2_ws/src/navigation/config'
            maps.mkdir(parents=True)
            config.mkdir(parents=True)
            for filename in (REGISTERED_MAP['map_name'], REGISTERED_MAP['image_name']):
                shutil.copyfile(MAPS / filename, maps / filename)
            if register:
                shutil.copyfile(ROOT / 'ros2_ws/src/navigation/config/active-map.json', config / 'active-map.json')
            (config / 'start-pose.json').write_text('{}')
            bin_dir = root / 'bin'
            bin_dir.mkdir()
            (bin_dir / 'systemctl').write_text('#!/bin/sh\necho active\n')
            # The host interpreter of the Mode Manager (with PyYAML), here the test interpreter.
            (bin_dir / 'python3').write_text('#!/bin/sh\nexec "%s" "$@"\n' % sys.executable)
            (root / 'rows').write_text('\n'.join(rows) + '\n')
            (bin_dir / 'docker').write_text('#!' + sys.executable + '\n' + '''
import os, sys
args = sys.argv[1:]
if args[0] == 'inspect':
    print('true' if '.State.Running' in args[2] else 'running restart=unless-stopped restarts=0')
elif args[0] == 'logs':
    print('FULL_NAVIGATION graph_ready=True mqtt_ready=True active=False faulted=False')
elif args[0] == 'exec' and '-e' in args:
    print('START_POSE_CONFIGURED')
elif args[0] == 'exec':
    print(open(os.environ['FAKE_ROWS']).read(), end='')
else:
    raise SystemExit('unexpected fake Docker command')
''')
            for script in bin_dir.iterdir():
                script.chmod(0o700)
            env_file = root / 'bringup.env'
            env_file.write_text('HSMIBOT_REPO=' + str(root) + '\n')
            env = dict(os.environ, HSMIBOT_BRINGUP_ENV=str(env_file), FAKE_ROWS=str(root / 'rows'),
                       PATH=str(bin_dir) + ':' + os.environ['PATH'])
            result = subprocess.run(['bash', str(BRINGUP / 'hsmibot-status.sh')], env=env, text=True,
                                    capture_output=True, timeout=20)
        return result

    def test_status_reports_the_registered_map_and_two_readiness_levels(self):
        nodes = ['node:%s OK' % name for name in ('hsmibot_sllidar', 'hsmibot_rf2o', 'ekf_filter_node',
                                                  'ros_robot_controller', 'minimal_motor_bridge', 'robot_agent_effects')]
        nav = ['lifecycle:%s OK active [3] %s' % (name, 'AMCL_ACTIVE' if name == 'amcl' else '')
               for name in ('map_server', 'amcl', 'planner_server', 'controller_server', 'bt_navigator',
                            'velocity_smoother', 'collision_monitor')]
        base = nodes + nav + ['topic:/scan_raw OK message within 5 s', 'tf:map->base_footprint OK present (TF only)',
                              'topic:/full/motor_status OK {}']
        result = self.run_status(base + ['localization OK START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY'])
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('active_map             OK    ' + REGISTERED_MAP['map_name'] + ' image sha256 ', result.stdout)
        self.assertEqual(result.stdout.splitlines()[-1].split()[0], 'READINESS=MOTION_READY')
        result = self.run_status(base + ['localization FAIL START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_UNVERIFIED'])
        self.assertEqual(result.returncode, 1)
        self.assertEqual(result.stdout.splitlines()[-1].split()[0], 'READINESS=SUBSYSTEM_READY')
        motorless = [r for r in base if 'minimal_motor_bridge' not in r] + ['node:minimal_motor_bridge FAIL']
        result = self.run_status(motorless + ['localization OK START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY'])
        self.assertEqual(result.stdout.splitlines()[-1].split()[0], 'READINESS=SUBSYSTEM_READY')
        for broken in (['lifecycle:amcl FAIL inactive'], ['topic:/scan_raw FAIL no message within 5 s'],
                       ['tf:map->base_footprint FAIL missing TF']):
            name = broken[0].split()[0]
            rows = [r for r in base if r.split()[0] != name] + broken + [
                'localization OK START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY']
            with self.subTest(name):
                result = self.run_status(rows)
                self.assertEqual(result.stdout.splitlines()[-1].split()[0], 'READINESS=NOT_READY')
        result = self.run_status(base + ['localization OK START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY'],
                                 register=False)
        self.assertIn('active_map             FAIL  MAP_CONFIG_MISSING_OR_INVALID', result.stdout)
        self.assertEqual(result.stdout.splitlines()[-1].split()[0], 'READINESS=NOT_READY')

    def test_robot_down_stops_the_gateway_before_the_ros_graph(self):
        lines = (BRINGUP / 'robot-down').read_text().splitlines()
        self.assertLess(next(i for i, l in enumerate(lines) if 'hsmibot-containers.sh" stop' in l),
                        next(i for i, l in enumerate(lines) if 'systemctl stop' in l))


if __name__ == '__main__':
    unittest.main()
