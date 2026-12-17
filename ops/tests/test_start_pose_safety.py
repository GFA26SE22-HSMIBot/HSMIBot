"""Synthetic occupancy grids and runtime evidence doubles only; never starts ROS."""

from concurrent.futures import Future
import contextlib
import hashlib
import io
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

from test_full_map_default import fake_ros, NAV, ROOT

sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_agent'))
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_mqtt_gateway'))
from robot_agent.start_pose import OFFICIAL_MAP, configured_start, pgm, start_pose
from robot_mqtt_gateway.localization import LocalizationGuard, LocalizationState


class OccupancyTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.map = self.root / OFFICIAL_MAP
        self.image = self.root / 'map.pgm'
        # PGM top row: occupied/unknown/free; bottom row: free/occupied/unknown.
        self.image.write_bytes(b'P5\n# asymmetric grid\n3 2\n255\n' + bytes([0, 127, 255, 255, 0, 127]))
        self.params = dict(image='map.pgm', resolution=1.0, origin=[0, 0, 0],
                           negate=0, free_thresh=0.25, occupied_thresh=0.65, mode='trinary')
        self.config = self.root / 'start.json'

    def record(self, **changes):
        record = dict(schema_version='1.0', map_name=self.map.name, endpoint_key='START', x=0.5, y=0.5, yaw=0)
        record.update(changes)
        self.config.write_text(json.dumps(record))
        return self.config

    def validate(self, **changes):
        return start_pose(self.record(**changes), self.map, self.params)

    def test_correct_image_orientation_and_cell_centres(self):
        self.assertEqual(self.validate()['x'], 0.5)
        self.assertEqual(self.validate(x=2.5, y=1.5)['y'], 1.5)
        for x, y, reason in ((0.5, 1.5, 'OCCUPIED'), (1.5, 0.5, 'OCCUPIED'),
                             (1.5, 1.5, 'UNKNOWN'), (2.5, 0.5, 'UNKNOWN')):
            with self.subTest(x=x, y=y), self.assertRaisesRegex(ValueError, reason):
                self.validate(x=x, y=y)

    def test_lower_edges_included_and_upper_edges_excluded_without_clamping(self):
        self.validate(x=0, y=0)
        self.validate(x=0.999999, y=0.999999)
        for x, y in ((3, 0), (0, 2), (3, 2), (-0.001, 0), (0, -0.001)):
            with self.subTest(x=x, y=y), self.assertRaisesRegex(ValueError, 'outside'):
                self.validate(x=x, y=y)
        with self.assertRaisesRegex(ValueError, 'OCCUPIED'):
            self.validate(x=1, y=0)

    def test_nonzero_origin_resolution_and_rotated_origin(self):
        self.params.update(resolution=0.5, origin=[10, 20, math.pi / 2])
        self.validate(x=9.75, y=20.25)
        with self.assertRaisesRegex(ValueError, 'OCCUPIED'):
            self.validate(x=9.25, y=20.25)
        with self.assertRaisesRegex(ValueError, 'outside'):
            self.validate(x=10, y=21.5)

    def test_negate_and_threshold_equality_follow_nav2_trinary(self):
        self.params['negate'] = 1
        self.validate(x=0.5, y=1.5)
        with self.assertRaisesRegex(ValueError, 'OCCUPIED'):
            self.validate()
        self.params['negate'] = 0
        self.image.write_bytes(b'P2\n3 2\n100\n75 35 100\n100 0 75\n')
        for x in (0.5, 1.5):
            with self.subTest(x=x), self.assertRaisesRegex(ValueError, 'UNKNOWN'):
                self.validate(x=x, y=1.5)
        self.validate(x=2.5, y=1.5)

    def test_missing_malformed_schema_and_duplicate_keys_rejected(self):
        with self.assertRaises(FileNotFoundError):
            start_pose(self.config, self.map, self.params)
        for raw in ('null', '[]', '1', '{}', '{',
                    self.record().read_text().replace('"x": 0.5', '"x": 0.5, "x": 1')):
            self.config.write_text(raw)
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                start_pose(self.config, self.map, self.params)
        for changes in (dict(map_name='other.yaml'), dict(schema_version='2'), dict(endpoint_key='bad key')):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.validate(**changes)

    def test_nonfinite_and_wrong_numeric_types_and_yaw_units_rejected(self):
        for field in ('x', 'y', 'yaw'):
            for value in (None, True, '0', float('nan'), float('inf'), float('-inf')):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    self.validate(**{field: value})
        for yaw in (-math.pi, math.pi):
            self.validate(yaw=yaw)
        for yaw in (math.pi + 0.001, -math.pi - 0.001, 90):
            with self.subTest(yaw=yaw), self.assertRaises(ValueError):
                self.validate(yaw=yaw)

    def test_invalid_metadata_is_never_used_for_division_or_indexing(self):
        for key, value in (('resolution', 0), ('resolution', True), ('resolution', float('nan')),
                           ('origin', [0, 0]), ('origin', [0, 0, float('inf')]), ('mode', 'raw'),
                           ('free_thresh', 0.8), ('occupied_thresh', float('nan')), ('negate', 2)):
            params = dict(self.params, **{key: value})
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                start_pose(self.record(), self.map, params)

    def test_pgm_binary_first_pixel_not_parsed_as_header_or_comment(self):
        for first in (10, 32, 35):
            self.image.write_bytes(b'P5\n1 1\n255\n' + bytes([first]))
            self.assertEqual(pgm(self.image), (1, 1, 255, bytes([first])))
        self.image.write_bytes(b'P5\r\n1 1\r\n65535\r\n\xff\xff')
        self.assertEqual(pgm(self.image), (1, 1, 65535, [65535]))
        self.validate()

    def test_truncated_or_invalid_pgm_rejected(self):
        for data in (b'P5\n3 2\n255\n\xff', b'P5\n0 2\n255\n', b'P2\n1 1\n100\n101',
                     b'P6\n1 1\n255\n\xff\xff\xff', b'P5\n1 1\n255\n\xff\xff'):
            self.image.write_bytes(data)
            with self.subTest(data=data), self.assertRaises(ValueError):
                self.validate()

    def test_runtime_configuration_checks_official_registry_hashes_and_missing_state(self):
        nav = self.root / 'navigation'
        (nav / 'config').mkdir(parents=True)
        config = nav / 'config/start-pose.json'
        self.assertEqual(configured_start(nav, self.root), ('START_POSE_UNCONFIGURED', None))
        self.map.write_text(yaml.safe_dump(self.params))
        registry = dict(schema_version='1.0', active_map=dict(map_name=self.map.name, image_name=self.image.name,
            yaml_sha256=hashlib.sha256(self.map.read_bytes()).hexdigest(),
            image_sha256=hashlib.sha256(self.image.read_bytes()).hexdigest()))
        (nav / 'config/active-map.json').write_text(json.dumps(registry))
        config.write_text(self.record().read_text())
        state, identity = configured_start(nav, self.root)
        self.assertEqual(state, 'START_POSE_CONFIGURED')
        self.assertEqual(len(identity), 64)
        self.image.write_bytes(self.image.read_bytes()[:-1] + b'\xff')
        with self.assertRaisesRegex(ValueError, 'hash mismatch'):
            configured_start(nav, self.root)

    def registry(self, nav, map_path, **changes):
        record = dict(map_name=map_path.name, image_name=self.image.name,
                      yaml_sha256=hashlib.sha256(map_path.read_bytes()).hexdigest(),
                      image_sha256=hashlib.sha256(self.image.read_bytes()).hexdigest())
        record.update(changes)
        (nav / 'config/active-map.json').write_text(json.dumps(dict(schema_version='1.0', active_map=record)))

    def test_pin_follows_the_hash_verified_registry_not_a_constant(self):
        nav = self.root / 'navigation'
        (nav / 'config').mkdir(parents=True)
        other = self.root / 'home_20261110.yaml'
        other.write_text(yaml.safe_dump(self.params))
        self.registry(nav, other)
        config = nav / 'config/start-pose.json'
        config.write_text(json.dumps(dict(schema_version='1.0', map_name=other.name, endpoint_key='START',
                                          x=0.5, y=0.5, yaw=0)))
        self.assertEqual(configured_start(nav, self.root)[0], 'START_POSE_CONFIGURED')
        # A START recorded for another map is INVALID for the registered one.
        config.write_text(self.record().read_text())
        with self.assertRaisesRegex(ValueError, 'invalid start pose record'):
            configured_start(nav, self.root)
        config.write_text(json.dumps(dict(schema_version='1.0', map_name=other.name, endpoint_key='START',
                                          x=0.5, y=0.5, yaw=0)))
        self.registry(nav, other, yaml_sha256='0' * 64)
        with self.assertRaisesRegex(ValueError, 'hash mismatch'):
            configured_start(nav, self.root)
        for name in ('../home.yaml', 'home.yml', '1home.yaml', 'home map.yaml', None):
            self.registry(nav, other, map_name=name)
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, 'registered active map'):
                configured_start(nav, self.root)
        (nav / 'config/active-map.json').write_text('{"schema_version":"1.0","active_map":null}')
        with self.assertRaisesRegex(ValueError, 'registered active map'):
            configured_start(nav, self.root)


class DecisionTests(unittest.TestCase):
    def test_file_active_and_tf_are_not_physical_verification(self):
        state = LocalizationState()
        for config in ('START_POSE_UNCONFIGURED', 'START_POSE_INVALID', 'START_POSE_CONFIGURED'):
            state.update(config, 'map/session', True, True)
            self.assertIn('LOCALIZATION_UNVERIFIED', state.status())
            self.assertFalse(state.ready())
            if config != 'START_POSE_CONFIGURED':
                self.assertFalse(state.verify(True))
        self.assertTrue(state.verify(True))
        self.assertIn('AMCL_ACTIVE LOCALIZATION_READY', state.status())

    def test_evidence_loss_map_change_and_new_session_require_new_confirmation(self):
        state = LocalizationState()
        for config, identity, active, evidence in (
                ('START_POSE_UNCONFIGURED', 'pin', True, True), ('START_POSE_INVALID', 'pin', True, True),
                ('START_POSE_CONFIGURED', 'pin', False, True), ('START_POSE_CONFIGURED', 'pin', True, False),
                ('START_POSE_CONFIGURED', 'different-map-or-amcl', True, True)):
            state.update('START_POSE_CONFIGURED', 'pin', True, True)
            self.assertTrue(state.verify(True))
            state.update(config, identity, active, evidence)
            self.assertFalse(state.ready())
            state.update('START_POSE_CONFIGURED', 'pin', True, True)
            self.assertFalse(state.ready())


@contextlib.contextmanager
def monitor_ros():
    """Message classes, service futures and TF buffer only; no ROS/Docker runtime."""
    buffer = mock.Mock(side_effect=lambda *, cache_time: mock.Mock())
    names = {
        'geometry_msgs.msg': dict(PoseWithCovarianceStamped=object),
        'lifecycle_msgs.srv': dict(GetState=types.SimpleNamespace(Request=types.SimpleNamespace)),
        'rclpy.qos': dict(DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1),
                         ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1),
                         QoSProfile=lambda **kwargs: kwargs, qos_profile_sensor_data=object()),
        'rclpy.duration': dict(Duration=lambda *, seconds: types.SimpleNamespace(seconds=seconds)),
        'rclpy.time': dict(Time=lambda: 0), 'sensor_msgs.msg': dict(LaserScan=object),
        'std_srvs.srv': dict(SetBool=object),
        'tf2_ros': dict(Buffer=buffer, TransformListener=lambda *args, **kwargs: mock.Mock()),
    }
    modules = {}
    for name, attributes in names.items():
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        modules[name] = module
    with mock.patch.dict(sys.modules, modules):
        yield buffer


class RuntimeEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.mono, self.ros_time = 100.0, 100.0
        self.node = mock.Mock()
        self.node.get_clock.return_value.now.side_effect = lambda: types.SimpleNamespace(nanoseconds=int(self.ros_time * 1e9))
        self.endpoint = types.SimpleNamespace(node_name='amcl', node_namespace='/', endpoint_gid=b'current-amcl')
        self.node.get_publishers_info_by_topic.return_value = [self.endpoint]
        self.node.get_node_names_and_namespaces.return_value = [('amcl', '/')]
        future = Future()
        future.set_result(types.SimpleNamespace(current_state=types.SimpleNamespace(id=3)))
        self.node.create_client.return_value.call_async.return_value = future
        self.inspect = mock.Mock(return_value=('START_POSE_CONFIGURED', 'pinned-map-and-start'))
        with monitor_ros() as buffer:
            self.guard = LocalizationGuard(self.node, types.SimpleNamespace, lambda: self.mono, self.inspect)
        buffer.assert_called_once_with(cache_time=types.SimpleNamespace(seconds=35))
        self.tf = types.SimpleNamespace(header=types.SimpleNamespace(stamp=self.stamp()), transform=types.SimpleNamespace(
            translation=types.SimpleNamespace(x=0, y=0, z=0), rotation=types.SimpleNamespace(x=0, y=0, z=0, w=1)))
        self.guard.buffer.lookup_transform.return_value = self.tf
        self.guard._poll()
        self.sensors()

    def stamp(self):
        return types.SimpleNamespace(sec=int(self.ros_time), nanosec=0)

    def sensors(self):
        self.guard._scan(types.SimpleNamespace(header=types.SimpleNamespace(frame_id='laser', stamp=self.stamp()),
                        range_min=0.1, range_max=10.0, ranges=[1.0, 2.0]))
        self.guard._pose(types.SimpleNamespace(header=types.SimpleNamespace(frame_id='map', stamp=self.stamp()),
            pose=types.SimpleNamespace(covariance=[0.1] * 36, pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=1, y=2, z=0), orientation=types.SimpleNamespace(x=0, y=0, z=0, w=1)))))

    def verify(self, flag=True):
        return self.guard._verify(types.SimpleNamespace(data=flag), types.SimpleNamespace())

    def test_monitor_wires_manual_confirmation_and_no_action_or_velocity_publisher(self):
        self.node.create_service.assert_called_once()
        self.assertEqual(self.node.create_service.call_args.args[1], '/full/verify_localization')
        self.node.create_publisher.assert_called_once_with(types.SimpleNamespace, '/full/localization_status', 1)
        self.assertFalse(self.guard.ready())
        self.assertTrue(self.verify().success)
        self.assertTrue(self.guard.ready())
        self.assertTrue(self.verify(False).success)
        self.assertFalse(self.guard.ready())

    def test_missing_or_invalid_start_never_reports_ready_or_accepts_confirmation(self):
        for status in ('START_POSE_UNCONFIGURED', 'START_POSE_INVALID'):
            self.inspect.return_value = (status, None)
            self.guard._poll()
            self.assertFalse(self.verify().success)
            self.assertIn(status, self.guard.state.status())
            self.assertIn('LOCALIZATION_UNVERIFIED', self.node.create_publisher.return_value.publish.call_args.args[0].data)

    def test_tf_and_amcl_active_without_pose_and_scan_cannot_pass(self):
        self.guard.last_pose = None
        self.guard.pose_seen = False
        self.assertFalse(self.verify().success)
        self.sensors()
        self.guard.scan_received = float('-inf')
        self.assertFalse(self.verify().success)

    def test_missing_tf_does_not_hide_amcl_active_but_never_proves_ready(self):
        self.guard.buffer.lookup_transform.side_effect = RuntimeError('no TF')
        self.assertFalse(self.verify().success)
        self.assertIn('AMCL_ACTIVE LOCALIZATION_UNVERIFIED', self.guard.state.status())

    def test_scan_from_future_is_not_accepted_as_fresh(self):
        self.guard.scan_stamp = types.SimpleNamespace(sec=101, nanosec=0)
        self.assertFalse(self.verify().success)

    def test_config_invalidation_is_checked_at_admission_without_waiting_for_timer(self):
        self.assertTrue(self.verify().success)
        self.inspect.side_effect = ValueError('START became invalid')
        self.assertFalse(self.guard.ready())
        self.assertIn('START_POSE_INVALID', self.guard.state.status())

    def test_stale_evidence_revokes_and_recovery_never_auto_reconfirms(self):
        self.assertTrue(self.verify().success)
        self.mono += 4
        self.ros_time += 4
        self.assertFalse(self.guard.ready())
        self.guard._poll()
        self.sensors()
        self.tf.header.stamp = self.stamp()
        self.assertFalse(self.guard.ready())
        self.assertTrue(self.verify().success)

    def test_amcl_restart_pose_reset_and_config_change_revoke(self):
        self.assertTrue(self.verify().success)
        self.endpoint.endpoint_gid = b'restarted-amcl'
        self.assertFalse(self.guard.ready())
        self.sensors()
        self.assertTrue(self.verify().success)
        self.guard._reset()  # /initialpose callback
        self.assertFalse(self.guard.ready())
        self.sensors()
        self.assertTrue(self.verify().success)
        self.inspect.return_value = ('START_POSE_CONFIGURED', 'changed-start')
        self.guard._poll()
        self.assertFalse(self.guard.ready())

    def test_inactive_unreachable_amcl_bad_tf_or_wrong_publisher_block(self):
        self.assertTrue(self.verify().success)
        for change in (lambda: setattr(self.guard, 'active', False),
                       lambda: setattr(self.guard, 'lifecycle_checked', 0),
                       lambda: setattr(self.tf.transform.translation, 'x', float('nan')),
                       lambda: setattr(self.endpoint, 'node_name', 'other')):
            change()
            self.assertFalse(self.guard.ready())
            self.assertFalse(self.verify().success)

    def test_new_gateway_session_never_inherits_confirmation(self):
        self.assertTrue(self.verify().success)
        with monitor_ros():
            other = LocalizationGuard(self.node, types.SimpleNamespace, lambda: self.mono, self.inspect)
        self.assertFalse(other.ready())


class LaunchEvidenceTests(unittest.TestCase):
    def test_unconfigured_and_invalid_launch_messages_never_claim_localization_ready(self):
        from test_full_bringup import RegisteredMapFlagTests
        tests = RegisteredMapFlagTests()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'start.json'
            for raw, expected in ((None, 'START_POSE_UNCONFIGURED'), ('{}', 'START_POSE_INVALID')):
                if raw is not None:
                    path.write_text(raw)
                output = io.StringIO()
                with contextlib.redirect_stdout(output):
                    _, amcl = tests.invoke(path, start_pose='auto', autostart='true')
                self.assertIn(expected, output.getvalue())
                self.assertIn('LOCALIZATION_UNVERIFIED', output.getvalue())
                self.assertNotIn('LOCALIZATION_READY', output.getvalue())
                self.assertIs(amcl['set_initial_pose'], False)
                self.assertNotIn('initial_pose', amcl)

    def test_no_production_start_record_is_created_from_the_example(self):
        self.assertFalse((NAV / 'config/start-pose.json').exists())
        before = (NAV / 'config/nav2_params.yaml').read_bytes()
        with fake_ros():
            launch = runpy.run_path(str(NAV / 'launch/hsmibot_registered_map.launch.py'))
        with tempfile.TemporaryDirectory() as directory:
            launch['seeded_params'](NAV / 'config/nav2_params.yaml', None, directory)
        self.assertEqual((NAV / 'config/nav2_params.yaml').read_bytes(), before)
        self.assertFalse((NAV / 'config/start-pose.json').exists())


class StatusCommandTests(unittest.TestCase):
    def test_status_rejects_config_active_tf_without_physical_verification(self):
        """Execute the actual shell status with fake Docker/systemctl executables."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            bin_dir = root / 'bin'
            bin_dir.mkdir()
            (bin_dir / 'systemctl').write_text('#!/bin/sh\necho active\n')
            docker = bin_dir / 'docker'
            docker.write_text('#!' + sys.executable + '\n' + '''
import os, sys
args = sys.argv[1:]
if args[0] == 'inspect':
    print('true' if '.State.Running' in args[2] else 'running restart=unless-stopped restarts=0')
elif args[0] == 'logs':
    print('FULL_NAVIGATION graph_ready=True mqtt_ready=True active=False faulted=False')
elif args[0] == 'exec' and '-e' in args:
    print('START_POSE_CONFIGURED')
elif args[0] == 'exec':
    print('lifecycle:amcl OK AMCL_ACTIVE')
    print('tf:map->base_footprint OK present (TF only)')
    print('localization FAIL LOCALIZATION_UNVERIFIED')
else:
    raise SystemExit('unexpected fake Docker command')
''')
            for script in bin_dir.iterdir():
                script.chmod(0o700)
            env_file = root / 'bringup.env'
            env_file.write_text('HSMIBOT_REPO=' + str(root) + '\n')
            env = dict(os.environ, HSMIBOT_BRINGUP_ENV=str(env_file), PATH=str(bin_dir) + ':' + os.environ['PATH'])
            config = root / 'ros2_ws/src/navigation/config/start-pose.json'
            for configured in (False, True):
                if configured:
                    config.parent.mkdir(parents=True)
                    config.write_text('{}')  # Shape is tested above; fake Docker returns config-only success.
                result = subprocess.run(['bash', str(ROOT / 'ops/bringup/hsmibot-status.sh')], env=env,
                                        text=True, capture_output=True, timeout=10)
                self.assertEqual(result.returncode, 1, result.stderr)
                self.assertIn('START_POSE_CONFIGURED' if configured else 'START_POSE_UNCONFIGURED', result.stdout)
                self.assertIn('AMCL_ACTIVE', result.stdout)
                self.assertIn('LOCALIZATION_UNVERIFIED', result.stdout)
                self.assertNotIn('LOCALIZATION_READY', result.stdout)
