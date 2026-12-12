"""Multi-Map per House on the Robot (docs/contracts/multi-map-v1.md section 4): hash-pinned APPLY_MAP, telemetry
activeMapSha256, UNKNOWN-cell safety of saved maps and Robot ownership. Temporary repository/mode directory, fake
launch probe and script runner only; never starts ROS, Docker, systemd, a broker or the real Mode Manager service."""

from array import array
from dataclasses import replace
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import yaml

from helpers import GatewayCase, ROOT

sys.path.insert(0, str(ROOT / 'ops'))
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_agent'))

from robot_agent.configuration import LocalMap, target_permitted
from robot_agent.start_pose import pgm, validate_map_point
from robot_mqtt_gateway import full_protocol, mapping
from robot_mqtt_gateway.config_sync import UnconfiguredRuntime
from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.full_ros import FullRos
from robot_mqtt_gateway.mapping import MappingSupport
from robot_mqtt_gateway.protocol import VALIDATOR, Rejected, canonical
from robot_mqtt_gateway.telemetry import TelemetryState

REQUEST = '7d0c2a8e-6b1d-4c1e-9a55-0d7f1d7f6a02'
WALL = 1800000000.0
OFFICIAL = 'map_apartment_20261104'
FULL_LAUNCH = 'python3 /opt/ros/humble/bin/ros2 launch /home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_full.launch.py'
MAPPING_LAUNCH = FULL_LAUNCH.replace('hsmibot_full', 'hsmibot_mapping')
# OccupancyGrid rows, row 0 = bottom (lowest y): FREE 0..25, UNKNOWN -1 and 26..64 (map_saver), OCCUPIED >= 65.
FIXTURE = ([-1, 0, 25, 26, 64],
           [65, 100, 0, 0, -1],
           [0, 0, 0, -1, 100])
WIDTH, HEIGHT, RESOLUTION, ORIGIN_X, ORIGIN_Y = 5, 3, 0.05, -1.0, -2.0


def iso(wall):
    return datetime.fromtimestamp(wall, timezone.utc).isoformat(timespec='milliseconds').replace('+00:00', 'Z')


def operation(kind, params, request=REQUEST, wall=WALL):
    return dict(schemaVersion=2, type='OPERATION', robotId='hsmibot', requestId=request, operation=kind,
                sentAt=iso(wall), expiresAt=iso(wall + 10), params=params)


def expected_class(value):
    return 'UNKNOWN' if value < 0 or 25 < value < 65 else 'OCCUPIED' if value >= 65 else 'FREE'


def cell_center(col, row):
    """Map coordinates of OccupancyGrid cell (col, row), row 0 at the bottom."""
    return ORIGIN_X + (col + 0.5) * RESOLUTION, ORIGIN_Y + (row + 0.5) * RESOLUTION


def occupancy_message(rows=FIXTURE):
    data = array('b', [value for row in rows for value in row])
    return SimpleNamespace(header=SimpleNamespace(frame_id='map'), data=data, info=SimpleNamespace(
        width=len(rows[0]), height=len(rows), resolution=RESOLUTION,
        origin=SimpleNamespace(position=SimpleNamespace(x=ORIGIN_X, y=ORIGIN_Y, z=0.0),
                               orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))))


def nav2_humble_trinary_load(yaml_path):
    """Pure re-implementation of nav2_map_server map_io.cpp loadMapFromFile (Humble), trinary mode.

    shade = pixel / max (Magick scaleQuantumToDouble of the grey channel); occ = negate ? shade : 1 - shade;
    occupied_thresh < occ -> 100, occ < free_thresh -> 0, else -1; image row y -> grid row height - y - 1;
    info.origin = YAML origin (x, y, yaw)."""
    params = yaml.safe_load(Path(yaml_path).read_text())
    assert params.get('mode', 'trinary') == 'trinary'
    width, height, maximum, pixels = pgm(Path(yaml_path).parent / params['image'])
    data = [None] * (width * height)
    for y in range(height):
        for x in range(width):
            shade = pixels[y * width + x] / maximum
            occ = shade if params['negate'] else 1.0 - shade
            cell = 100 if params['occupied_thresh'] < occ else 0 if occ < params['free_thresh'] else -1
            data[width * (height - y - 1) + x] = cell
    return dict(width=width, height=height, resolution=params['resolution'], origin=params['origin'], data=data)


def loaded_class(value):
    return {0: 'FREE', 100: 'OCCUPIED', -1: 'UNKNOWN'}[value]


def start_pose_class(yaml_path, params, x, y):
    try:
        validate_map_point(yaml_path, params, x, y)
        return 'FREE'
    except ValueError as exc:
        return 'OCCUPIED' if 'OCCUPIED' in str(exc) else 'UNKNOWN' if 'UNKNOWN' in str(exc) else str(exc)


class RobotCase(unittest.TestCase):
    """A temporary Robot checkout (official map + registry + START validator) and Mode Manager directory."""

    def setUp(self):
        from robot_ops import active_map
        from robot_ops.mode_manager import ModeManager
        self.active_map = active_map
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.base = Path(directory.name).resolve()
        self.repo, self.mode_dir = self.base / 'repo', self.base / 'mode'
        self.maps = self.repo / active_map.MAPS_REL
        self.nav = (self.repo / active_map.CONFIG_REL).parent.parent
        self.maps.mkdir(parents=True)
        (self.repo / active_map.CONFIG_REL).parent.mkdir(parents=True)
        for suffix in ('.yaml', '.pgm'):
            shutil.copyfile(ROOT / active_map.MAPS_REL / (OFFICIAL + suffix), self.maps / (OFFICIAL + suffix))
        (self.repo / active_map.CONFIG_REL).write_text(json.dumps(dict(schema_version='1.0', active_map=None)))
        active_map.register(OFFICIAL + '.yaml', self.repo)
        agent = self.repo / 'ros2_ws/src/robot_agent/robot_agent'
        agent.mkdir(parents=True)
        shutil.copyfile(ROOT / 'ros2_ws/src/robot_agent/robot_agent/start_pose.py', agent / 'start_pose.py')
        for name in ('requests', 'pending-maps'):
            (self.mode_dir / name).mkdir(parents=True)
        self.wall, self.mono, self.launch, self.calls = WALL, 100.0, (7, FULL_LAUNCH), []

        def runner(argv):
            self.calls.append([str(part) for part in argv])
            return 0

        class SyncJob:
            def __init__(self, run, commands):
                self.codes = [run(argv) for argv in commands]

            def alive(self):
                return False

            @property
            def failed(self):
                return any(self.codes)

        self.manager = ModeManager(self.mode_dir, self.repo, runner=runner, probe=lambda: self.launch,
                                   clock=lambda: self.wall, monotonic=lambda: self.mono, job=SyncJob,
                                   log=lambda message: None)
        self.manager.tick()
        self.support = MappingSupport(self.mode_dir, clock=lambda: self.wall, monotonic=lambda: self.mono,
                                      map_root=self.maps)

    def status(self):
        return json.loads((self.mode_dir / 'status.json').read_text())

    def to_mapping(self):
        self.assertEqual(self.support.request('START_MAPPING', {}, '00000000-0000-4000-8000-000000000001'),
                         'MODE_CHANGE_REQUESTED')
        self.manager.tick()
        self.launch = (8, MAPPING_LAUNCH)
        self.manager.tick()
        self.assertEqual((self.status()['mode'], self.status()['state']), ('MAPPING', 'ACTIVE'))

    def save_fixture(self, name='home_20261110'):
        self.to_mapping()
        self.support.on_map(occupancy_message())
        self.assertEqual(self.support.request('SAVE_MAP', {'name': name}, '00000000-0000-4000-8000-000000000002'),
                         'MAP_SAVE_REQUESTED')
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'MAP_SAVED')
        return self.maps / (name + '.yaml')

    def apply(self, name, image_sha256, request_id=REQUEST):
        params = full_protocol.validate_operation(operation('APPLY_MAP', dict(name=name, imageSha256=image_sha256),
                                                            request=request_id, wall=self.wall), self.wall + 1)['params']
        return self.support.request('APPLY_MAP', params, request_id)


class ApplyMapHashTests(RobotCase):
    def test_saved_map_is_applied_only_with_its_pgm_hash_and_reported_in_status_and_telemetry(self):
        yaml_path = self.save_fixture()
        image_sha256 = hashlib.sha256((self.maps / 'home_20261110.pgm').read_bytes()).hexdigest()
        self.assertEqual(mapping.catalog_image_sha256(self.maps, 'home_20261110'), image_sha256)
        with self.assertRaisesRegex(Rejected, '^MAP_HASH_MISMATCH$'):
            self.apply('home_20261110', '0' * 64)
        self.assertEqual(list((self.mode_dir / 'requests').iterdir()), [], 'a mismatch never reaches the host')
        self.assertEqual(self.apply('home_20261110', image_sha256), 'MAP_APPLY_REQUESTED')
        request = json.loads((self.mode_dir / 'requests' / (REQUEST + '.json')).read_text())
        self.assertEqual(request['params'], dict(name='home_20261110', imageSha256=image_sha256))
        self.manager.tick()
        self.launch = (9, FULL_LAUNCH)
        self.manager.tick()
        value = self.status()
        self.assertEqual((value['mode'], value['state'], value['activeMap'], value['activeMapSha256'],
                          value['previousMap'], value['lastRequestId'], value['lastResult']),
                         ('NAVIGATION', 'ACTIVE', 'home_20261110', image_sha256, OFFICIAL, REQUEST, 'MAP_APPLIED'))
        self.assertEqual(self.active_map.inspect(self.repo)['image_sha256'], image_sha256)
        telemetry = TelemetryState(monotonic=lambda: 1.0, mode_status_path=str(self.mode_dir / 'status.json'))
        sample = telemetry.snapshot('a' * 32, 1, self.wall)
        self.assertIsNone(next(VALIDATOR.iter_errors(sample), None))
        self.assertEqual((sample['mode']['activeMap'], sample['mode']['activeMapSha256']), ('home_20261110', image_sha256))
        self.assertTrue(yaml_path.exists())

    def test_the_mode_manager_re_verifies_a_bundle_changed_after_the_gateway_check(self):
        self.save_fixture()
        image_sha256 = mapping.catalog_image_sha256(self.maps, 'home_20261110')
        self.assertEqual(self.apply('home_20261110', image_sha256), 'MAP_APPLY_REQUESTED')
        image = self.maps / 'home_20261110.pgm'
        image.chmod(0o644)
        image.write_bytes(image.read_bytes()[:-1] + b'\xfe' if image.read_bytes()[-1:] != b'\xfe' else
                          image.read_bytes()[:-1] + b'\x00')
        self.manager.tick()
        self.assertEqual((self.status()['lastResult'], self.status()['activeMap']), ('MAP_HASH_MISMATCH', OFFICIAL))
        self.assertEqual(self.calls[-1:], [[str(self.repo / 'ops/bringup/hsmibot-stop-launch.sh')]],
                         'nothing restarted for the refused apply (last call is the START_MAPPING stop)')

    def test_gateway_refuses_missing_unsafe_or_different_bundles(self):
        self.write_bundle('good_map', b'P5\n1 1\n255\n\xfe')
        good = hashlib.sha256(b'P5\n1 1\n255\n\xfe').hexdigest()
        self.assertEqual(mapping.catalog_image_sha256(self.maps, 'good_map'), good)
        with self.assertRaisesRegex(Rejected, '^MAP_NOT_FOUND$'):
            mapping.catalog_image_sha256(self.maps, 'missing_map')
        outside = self.base / 'outside.pgm'
        outside.write_bytes(b'P5\n1 1\n255\n\xfe')
        (self.maps / 'link_map.pgm').symlink_to(outside)
        (self.maps / 'link_map.yaml').write_text('image: link_map.pgm\n')
        (self.maps / 'escape_map.yaml').write_text('image: ../../outside.pgm\n')
        (self.maps / 'png_map.yaml').write_text('image: good_map.png\n')
        (self.maps / 'noimage_map.yaml').write_text('resolution: 0.05\n')
        (self.maps / 'yamllink_map.yaml').symlink_to(self.maps / 'good_map.yaml')
        for name in ('link_map', 'escape_map', 'png_map', 'noimage_map', 'yamllink_map'):
            with self.subTest(name=name), self.assertRaisesRegex(Rejected, '^MAP_HASH_MISMATCH$'):
                mapping.catalog_image_sha256(self.maps, name)
        status = dict(self.status())
        (self.mode_dir / 'status.json').write_text(json.dumps(status))
        with self.assertRaisesRegex(Rejected, '^MAP_NOT_FOUND$'):
            self.apply('missing_map', good)
        self.assertEqual(self.apply('good_map', good), 'MAP_APPLY_REQUESTED')

    def write_bundle(self, name, raw):
        (self.maps / (name + '.pgm')).write_bytes(raw)
        (self.maps / (name + '.yaml')).write_text('image: %s.pgm\nresolution: 0.05\n' % name)


class ContractCopyTests(unittest.TestCase):
    def test_contract_copy_is_verbatim_from_backend_when_beside(self):
        copy = ROOT / 'docs/contracts/multi-map-v1.md'
        self.assertIn('## 4. Robot / MQTT changes', copy.read_text())
        for backend in (ROOT.parent / 'BE-HSMIBot-multimap/docs/integration/multi-map-v1.md',
                        ROOT.parent / 'BE-HSMIBot/docs/integration/multi-map-v1.md'):
            if backend.exists():
                self.assertEqual(backend.read_bytes(), copy.read_bytes())


class StatusCompatibilityTests(unittest.TestCase):
    def status(self, **changes):
        value = dict(mode='NAVIGATION', state='ACTIVE', activeMap=OFFICIAL, activeMapSha256='c' * 64, previousMap=None,
                     maps=[OFFICIAL], lastRequestId=None, lastResult=None, updatedAt=WALL)
        value.update(changes)
        return json.dumps(value)

    def test_new_and_legacy_status_files_parse_and_bad_hashes_fail_closed(self):
        self.assertEqual(mapping.parse_status(self.status())['activeMapSha256'], 'c' * 64)
        legacy = json.loads(self.status())
        del legacy['activeMapSha256']
        self.assertIsNone(mapping.parse_status(json.dumps(legacy))['activeMapSha256'], 'older Mode Manager')
        self.assertIsNone(mapping.parse_status(self.status(activeMapSha256=None))['activeMapSha256'])
        for bad in ('C' * 64, 'c' * 63, 7, ''):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                mapping.parse_status(self.status(activeMapSha256=bad))
        with self.assertRaises(ValueError):
            mapping.parse_status(self.status(activeMap=None))  # a hash without an active map

    def test_long_catalog_with_the_hash_still_fits_the_telemetry_envelope(self):
        names = ['m%02d_' % i + 'x' * 59 for i in range(32)]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'status.json'
            path.write_text(self.status(maps=names, activeMap=names[0], previousMap=names[31]))
            state = TelemetryState(monotonic=lambda: 1.0, environment_source=True, localization_source=True,
                                   mode_status_path=str(path))
            state.on_plan('map', [(-123.45 + i, 456.78 - i) for i in range(64)])
            state.on_pose('map', -123.45, 456.78, 0.1, 0.99)
            state.on_localization_status('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_UNVERIFIED')
            value = state.snapshot('a' * 32, 1, WALL)
        self.assertLessEqual(len(canonical(value).encode()), 4096)
        self.assertEqual(value['mode']['activeMapSha256'], 'c' * 64)
        self.assertIn(names[0], value['mode']['maps'])
        self.assertIn(names[31], value['mode']['maps'])
        self.assertIsNone(next(VALIDATOR.iter_errors(value), None))

    def test_schema_keeps_older_robot_telemetry_valid(self):
        from robot_mqtt_gateway.protocol import SCHEMA
        telemetry = next(b for b in SCHEMA['oneOf'] if b['properties']['type'].get('const') == 'TELEMETRY')
        mode = telemetry['properties']['mode']['oneOf'][1]
        self.assertIn('activeMapSha256', mode['properties'])
        self.assertNotIn('activeMapSha256', mode['required'])
        apply = next(b for b in SCHEMA['oneOf']
                     if b['properties'].get('operation', {}).get('const') == 'APPLY_MAP' and
                     b['properties']['type'].get('const') == 'OPERATION')
        self.assertEqual(apply['properties']['params']['required'], ['name', 'imageSha256'])


class UnknownCellSafetyTests(RobotCase):
    """UNKNOWN stays UNKNOWN from the live /map to the reloaded saved map: never FREE, never a goal."""

    def test_saved_map_reloads_with_identical_classes_in_the_robot_and_nav2_loaders(self):
        yaml_path = self.save_fixture()
        params = yaml.safe_load(yaml_path.read_text())
        self.assertEqual((params['mode'], params['negate'], params['occupied_thresh'], params['free_thresh']),
                         ('trinary', 0, 0.65, 0.196))
        self.assertEqual(params['origin'], [ORIGIN_X, ORIGIN_Y, 0.0])
        width, height, maximum, pixels = pgm(self.maps / params['image'])
        self.assertEqual((width, height, maximum), (WIDTH, HEIGHT, 255))
        self.assertEqual(set(pixels), {0, 205, 254}, 'map_saver trinary values only')
        loaded = nav2_humble_trinary_load(yaml_path)
        self.assertEqual((loaded['width'], loaded['height'], loaded['origin']), (WIDTH, HEIGHT, [ORIGIN_X, ORIGIN_Y, 0.0]))
        for row, values in enumerate(FIXTURE):
            for col, value in enumerate(values):
                expected = expected_class(value)
                x, y = cell_center(col, row)
                with self.subTest(col=col, row=row, value=value):
                    self.assertEqual(loaded_class(loaded['data'][row * WIDTH + col]), expected, 'Nav2 map_io')
                    self.assertEqual(start_pose_class(yaml_path, params, x, y), expected, 'start_pose')
        unknown = [v for v in loaded['data'] if v == -1]
        self.assertEqual(len(unknown), sum(expected_class(v) == 'UNKNOWN' for row in FIXTURE for v in row))

    def test_the_official_map_keeps_its_own_thresholds_and_205_is_free_there_only(self):
        official = yaml.safe_load((ROOT / 'ros2_ws/src/slam/maps' / (OFFICIAL + '.yaml')).read_text())
        self.assertEqual((official['free_thresh'], official['occupied_thresh']), (0.25, 0.65))
        self.assertLess(1 - 205 / 255, 0.25, 'official map: 205 loads FREE (unchanged)')
        self.assertGreater(1 - 205 / 255, 0.196, 'saved maps: 205 loads UNKNOWN')

    def test_goals_and_every_patrol_leg_on_unknown_or_occupied_cells_are_refused(self):
        self.save_fixture()
        image_sha256 = mapping.catalog_image_sha256(self.maps, 'home_20261110')
        self.apply('home_20261110', image_sha256)
        self.manager.tick()
        self.launch = (9, FULL_LAUNCH)
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'MAP_APPLIED')
        local = LocalMap(nav_root=self.nav, map_root=self.maps)
        self.assertEqual(local.record['map_name'], 'home_20261110.yaml')
        cells = {expected_class(v): cell_center(col, row) for row, values in enumerate(FIXTURE)
                 for col, v in enumerate(values)}
        for kind, (x, y) in cells.items():
            with self.subTest(kind=kind):
                self.assertEqual(target_permitted(local, dict(x=x, y=y, yaw=0.0, frame_id='map')), kind == 'FREE')
        runtime = UnconfiguredRuntime(local_map=local)
        adapter = Mock()
        adapter.has_active_goal.return_value = False
        release = threading.Event()
        self.addCleanup(release.set)
        adapter.move_to_point.side_effect = lambda **_: release.wait(2) and SimpleNamespace(success=True)
        node = Mock()
        ros = FullRos(node, SimpleNamespace, adapter, localization=Mock(), configuration=runtime)
        ros.ready, ros.effects_ready = (lambda: True), (lambda: True)
        person = dict(timeout_seconds=3, min_confidence=0.6, max_age_seconds=2, capture_seconds=3)

        def patrol(*points):
            waypoints = [dict(x=x, y=y, yaw=0.0, media_id=40 + i) for i, (x, y) in enumerate(points)]
            return dict(workflow_id='mission-2', step_id='step-3', type='NAVIGATE', action='PATROL_ZONE',
                        params=full_protocol.patrol_parameters(dict(
                            waypoints=waypoints, leg_timeout_seconds=30, max_speed=0.15, frame_id='map',
                            sensors=['SMOKE'], person=person)))
        for bad in ('UNKNOWN', 'OCCUPIED'):
            with self.subTest(leg=bad), self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
                ros.dispatch(patrol(cells['FREE'], cells[bad]))
        with self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
            ros.dispatch(dict(workflow_id='m', step_id='s', type='NAVIGATE', action='MOVE_TO_POINT',
                              params=full_protocol.parameters(dict(x=cells['UNKNOWN'][0], y=cells['UNKNOWN'][1],
                                                                   yaw=0.0, timeout_seconds=30, frame_id='map',
                                                                   max_speed=0.1))))
        adapter.move_to_point.assert_not_called()
        self.assertIsNone(ros.patrol)
        ros.dispatch(patrol(cells['FREE']))
        adapter.move_to_point.assert_called_once()
        release.set()
        ros.execution.thread.join(2)


class OwnershipAndNoDispatchTests(GatewayCase):
    """The Robot holds no House/Map ownership; an Active Map change never starts a Mission or a goal."""

    def setUp(self):
        super().setUp()
        self.config = replace(self.config, profile='full_navigation')
        self.ros.faulted, self.ros.active = False, None
        self.ros.stop = lambda step=None, fault=False: None
        self.ros.renew = lambda *args: None
        self.ros.poll = lambda: None
        self.ros.clear_fault = Mock(return_value=True)
        self.ros.mapping_operation = Mock(return_value='MAP_APPLY_REQUESTED')
        self.engine = FullEngine(self.config, self.journal, self.transport, self.ros, self.authority,
                                 clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        self.topics = full_protocol.topics(self.config.topic_prefix)

    def send(self, value):
        return self.engine.receive(topic=self.topics['OPERATION'], raw=canonical(value), qos=1, retained=False,
                                   epoch=self.transport.epoch)

    def test_apply_map_never_dispatches_and_requires_an_empty_journal(self):
        params = dict(name='home_20261110', imageSha256='a' * 64)
        self.send(operation('APPLY_MAP', params, wall=self.clock.wall))
        for _ in range(3):
            self.clock.advance(1)
            self.engine.tick()
        self.ros.mapping_operation.assert_called_once_with('APPLY_MAP', params, REQUEST)
        self.assertEqual(self.ros.requests, [], 'no Mission step or Nav2 goal after a map change')
        self.assertEqual(self.journal.rows('RECEIVED', 'IN_FLIGHT', 'SUCCEEDED', 'FAILED'), [])
        self.assertEqual({topic for topic, _ in self.transport.publications}, {self.topics['OPERATION_ACK']})
        self.engine.receive(topic=self.topics['COMMAND'], raw=canonical(self.cmd), qos=1, retained=False,
                            epoch=self.transport.epoch)
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.send(operation('APPLY_MAP', params, request=REQUEST.replace('7d0c', '8d0c'), wall=self.clock.wall))
        self.assertEqual(self.ros.mapping_operation.call_count, 1)

    def test_apply_map_carries_no_house_or_map_identity_and_the_host_side_owns_none(self):
        for extra in ('houseId', 'mapId', 'robotId'):
            params = dict(name='home_20261110', imageSha256='a' * 64, **{extra: 1})
            with self.subTest(extra=extra), self.assertRaisesRegex(Rejected, '^INVALID_OPERATION$'):
                full_protocol.validate_operation(operation('APPLY_MAP', params), WALL + 1)
        # The host side never touches the Gateway journal, a Mission or a Nav2 goal; neither side stores a House.
        manager = (ROOT / 'ops/robot_ops/mode_manager.py').read_text().lower()
        for forbidden in ('house', 'journal', 'mission', 'navigate_to_pose', 'robot_mqtt_gateway'):
            self.assertNotIn(forbidden, manager)
        self.assertNotIn('house', (ROOT / 'ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/mapping.py').read_text().lower())


if __name__ == '__main__':
    unittest.main()
