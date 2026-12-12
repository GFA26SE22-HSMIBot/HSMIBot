"""T06 Mapping Studio on the Gateway (docs/contracts/mapping-studio-v1.md): fake ROS graph, fake HTTPS client,
temporary mode directory. Never starts ROS, a broker, Docker or the host Mode Manager service."""

from array import array
from dataclasses import replace
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import shutil
import stat
import sys
import tempfile
import threading
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import urllib.error
import urllib.parse

import yaml

from helpers import GatewayCase, ROOT

sys.path.insert(0, str(ROOT / 'ops'))
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_agent'))

from robot_agent.start_pose import pgm, validate_map_point
from robot_mqtt_gateway import full_protocol, mapping
from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.full_ros import FullRos
from robot_mqtt_gateway.mapping import Grid, MappingSupport, MapUploader
from robot_mqtt_gateway.protocol import SCHEMA, VALIDATOR, Rejected, canonical
from robot_mqtt_gateway.telemetry import TelemetryConfig, TelemetryState

REQUEST = '3f0c2a8e-6b1d-4c1e-9a55-0d7f1d7f6a01'
WALL = 1800000000.0


def iso(wall):
    return datetime.fromtimestamp(wall, timezone.utc).isoformat(timespec='milliseconds').replace('+00:00', 'Z')


HASH = 'a' * 64


def operation(kind, params=None, request=REQUEST, wall=WALL):
    if params is None:
        params = ({'name': 'home_20261110'} if kind == 'SAVE_MAP' else
                  {'name': 'home_20261110', 'imageSha256': HASH} if kind == 'APPLY_MAP' else {})
    return dict(schemaVersion=2, type='OPERATION', robotId='hsmibot', requestId=request, operation=kind,
                sentAt=iso(wall), expiresAt=iso(wall + 10), params=params)


def status(**changes):
    value = dict(mode='NAVIGATION', state='ACTIVE', activeMap='map_apartment_20261104', previousMap=None,
                 maps=['map_apartment_20261104'], lastRequestId=None, lastResult=None, updatedAt=WALL)
    value.update(changes)
    return value


def occupancy(width, height, data, frame='map', x=-1.0, y=-2.0, resolution=0.05, qz=0.0, qw=1.0):
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame), data=data, info=SimpleNamespace(
        width=width, height=height, resolution=resolution,
        origin=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0),
                               orientation=SimpleNamespace(x=0.0, y=0.0, z=qz, w=qw))))


class ModeDirCase(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.base = Path(self.directory.name).resolve()
        self.mode_dir = self.base / 'mode'
        for name in ('requests', 'pending-maps'):
            (self.mode_dir / name).mkdir(parents=True)
        self.map_root = self.base / 'maps'
        self.map_root.mkdir()
        self.wall = WALL
        self.support = MappingSupport(self.mode_dir, clock=lambda: self.wall, monotonic=lambda: self.mono,
                                      map_root=self.map_root)
        self.mono = 100.0

    def write_status(self, **changes):
        (self.mode_dir / 'status.json').write_text(json.dumps(status(**changes)))

    def requests(self):
        return {p.name: json.loads(p.read_text()) for p in (self.mode_dir / 'requests').iterdir()}


class ProtocolTests(unittest.TestCase):
    def test_mapping_operations_validate_and_match_the_schema(self):
        for kind in full_protocol.MAPPING_OPERATIONS:
            value = operation(kind)
            self.assertEqual(full_protocol.validate_operation(value, WALL + 1), value)
            self.assertIsNone(next(VALIDATOR.iter_errors(value), None), kind)
            for code in ('MODE_CHANGE_REQUESTED', 'MAP_NAME_INVALID', 'MODE_MANAGER_UNAVAILABLE'):
                ack = full_protocol.operation_ack(REQUEST, kind, code != 'MODE_MANAGER_UNAVAILABLE', code, iso(WALL))
                self.assertIsNone(next(VALIDATOR.iter_errors(ack), None))

    def test_names_and_params_are_strict(self):
        for name in ('ab', 'Home', '1home', 'home-map', 'home map', '../home', 'a' * 49, 'home.yaml'):
            with self.subTest(name=name), self.assertRaisesRegex(Rejected, '^MAP_NAME_INVALID$'):
                full_protocol.validate_operation(operation('SAVE_MAP', {'name': name}), WALL + 1)
            self.assertTrue(list(VALIDATOR.iter_errors(operation('SAVE_MAP', {'name': name}))))
        # APPLY_MAP names any catalog stem (imported maps too), always pinned by the PGM hash.
        for name in ('abc', 'map_apartment_20261104', 'Map-1', 'M'):
            params = {'name': name, 'imageSha256': HASH}
            self.assertEqual(full_protocol.validate_operation(operation('APPLY_MAP', params), WALL + 1)['params'],
                             params)
            self.assertIsNone(next(VALIDATOR.iter_errors(operation('APPLY_MAP', params)), None))
        for name in ('1map', 'home map', '../home', 'a' * 65, 'home.yaml', ''):
            with self.subTest(name=name), self.assertRaisesRegex(Rejected, '^MAP_NAME_INVALID$'):
                full_protocol.validate_operation(operation('APPLY_MAP', {'name': name, 'imageSha256': HASH}), WALL + 1)
        for kind, params in (('SAVE_MAP', {}), ('SAVE_MAP', {'name': 7}), ('APPLY_MAP', {'name': 'abc', 'x': 1}),
                             ('APPLY_MAP', {'name': 'abc'}), ('APPLY_MAP', {'name': 'abc', 'imageSha256': 'A' * 64}),
                             ('APPLY_MAP', {'name': 'abc', 'imageSha256': HASH[:-1]}),
                             ('APPLY_MAP', {'name': 'abc', 'imageSha256': HASH, 'houseId': 1}),
                             ('SAVE_MAP', {'name': 'abc', 'imageSha256': HASH}),
                             ('START_MAPPING', {'name': 'abc'}), ('START_MAPPING', {'driveMode': 'FAST'}),
                             ('ROLLBACK_MAP', {'force': True}),
                             ('STOP_MAPPING', [])):
            with self.subTest(kind=kind, params=params), self.assertRaisesRegex(Rejected, '^INVALID_OPERATION$'):
                full_protocol.validate_operation(operation(kind, params), WALL + 1)
        for params in ({}, {'driveMode': 'MANUAL'}, {'driveMode': 'AUTO'}):
            value = operation('START_MAPPING', params)
            self.assertEqual(full_protocol.validate_operation(value, WALL + 1), value)
            self.assertIsNone(next(VALIDATOR.iter_errors(value), None), params)
        with self.assertRaisesRegex(Rejected, '^REQUEST_EXPIRED$'):
            full_protocol.validate_operation(operation('START_MAPPING'), WALL + 10)

    def test_schema_lists_the_new_operations_and_telemetry_mode(self):
        branches = [b for b in SCHEMA['oneOf'] if b['properties']['type'].get('const') == 'OPERATION']
        kinds = set()
        for branch in branches:
            spec = branch['properties']['operation']
            kinds |= {spec['const']} if 'const' in spec else set(spec['enum'])
        self.assertEqual(kinds, set(full_protocol.OPERATIONS))
        ack = next(b for b in SCHEMA['oneOf'] if b['properties']['type'].get('const') == 'OPERATION_ACK')
        self.assertEqual(set(ack['properties']['operation']['enum']), set(full_protocol.OPERATIONS))
        telemetry = next(b for b in SCHEMA['oneOf'] if b['properties']['type'].get('const') == 'TELEMETRY')
        self.assertIn('mode', telemetry['properties'])
        self.assertNotIn('mode', telemetry['required'])

    def test_contract_copy_is_verbatim_from_backend_when_beside(self):
        copy = ROOT / 'docs/contracts/mapping-studio-v1.md'
        self.assertIn('## 2. OPERATION additions', copy.read_text())
        for backend in (ROOT.parent / 'BE-HSMIBot/docs/integration/mapping-studio-v1.md',
                        ROOT.parent / 'BE-HSMIBot-t06/docs/integration/mapping-studio-v1.md'):
            if backend.exists():
                self.assertEqual(backend.read_bytes(), copy.read_bytes())


class EngineRoutingTests(GatewayCase):
    def setUp(self):
        super().setUp()
        self.config = replace(self.config, profile='full_navigation')
        self.ros.faulted, self.ros.active = False, None
        self.ros.stop = lambda step=None, fault=False: None
        self.ros.renew = lambda *args: None
        self.ros.poll = lambda: None
        self.ros.clear_fault = Mock(return_value=True)
        self.ros.mapping_operation = Mock(return_value='MODE_CHANGE_REQUESTED')
        self.engine = FullEngine(self.config, self.journal, self.transport, self.ros, self.authority,
                                 clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        self.topics = full_protocol.topics(self.config.topic_prefix)

    def send(self, value):
        return self.engine.receive(topic=self.topics['OPERATION'], raw=canonical(value), qos=1, retained=False,
                                   epoch=self.transport.epoch)

    def acks(self):
        return [(v['operation'], v['accepted'], v['status']) for t, v in self.transport.publications
                if t == self.topics['OPERATION_ACK']]

    def test_mapping_operations_route_to_the_mode_manager_request_once(self):
        value = operation('START_MAPPING', wall=self.clock.wall)
        self.send(value)
        self.send(value)  # redelivery: original ACK, no second request
        self.ros.mapping_operation.assert_called_once_with('START_MAPPING', {}, REQUEST)
        self.assertEqual(self.acks(), [('START_MAPPING', True, 'MODE_CHANGE_REQUESTED')] * 2)

    def test_busy_or_unresolved_rejects_before_any_host_request(self):
        self.engine.receive(topic=self.topics['COMMAND'], raw=canonical(self.cmd), qos=1, retained=False,
                            epoch=self.transport.epoch)
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.send(operation('APPLY_MAP', wall=self.clock.wall))
        self.ros.mapping_operation.assert_not_called()

    def test_stop_mapping_allowed_while_only_auto_teleop_busy(self):
        """Engine idle gate must not treat the reserved AUTO lease as human Teleop busy."""
        self.ros.idle = Mock(return_value=False)
        self.ros.auto_mapping_only_busy = Mock(return_value=True)
        self.send(operation('STOP_MAPPING', wall=self.clock.wall))
        self.ros.mapping_operation.assert_called_once_with('STOP_MAPPING', {}, REQUEST)
        self.assertEqual(self.acks(), [('STOP_MAPPING', True, 'MODE_CHANGE_REQUESTED')])

    def test_stop_mapping_still_busy_for_other_non_idle(self):
        self.ros.idle = Mock(return_value=False)
        self.ros.auto_mapping_only_busy = Mock(return_value=False)
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.send(operation('STOP_MAPPING', wall=self.clock.wall))
        self.ros.mapping_operation.assert_not_called()

    def test_rejections_and_invalid_names_are_acked(self):
        self.ros.mapping_operation.side_effect = Rejected('MODE_MANAGER_UNAVAILABLE')
        with self.assertRaisesRegex(Rejected, 'MODE_MANAGER_UNAVAILABLE'):
            self.send(operation('ROLLBACK_MAP', wall=self.clock.wall))
        with self.assertRaisesRegex(Rejected, 'MAP_NAME_INVALID'):
            self.send(operation('SAVE_MAP', {'name': 'X'}, request=REQUEST.replace('3f0c', '4f0c'), wall=self.clock.wall))
        self.assertEqual(self.acks(), [('ROLLBACK_MAP', False, 'MODE_MANAGER_UNAVAILABLE'),
                                       ('SAVE_MAP', False, 'MAP_NAME_INVALID')])
        self.assertEqual(self.ros.mapping_operation.call_count, 1)


class RequestTests(ModeDirCase):
    def request(self, kind, params=None):
        if params is None:
            params = ({'name': 'home_20261110'} if kind == 'SAVE_MAP' else
                      {'name': 'home_20261110', 'imageSha256': self.catalog_hash} if kind == 'APPLY_MAP' else {})
        return self.support.request(kind, params, REQUEST)

    catalog_hash = HASH

    def catalog_map(self, name='home_20261110', pgm_raw=b'P5\n1 1\n255\n\xfe'):
        import hashlib
        (self.map_root / (name + '.pgm')).write_bytes(pgm_raw)
        (self.map_root / (name + '.yaml')).write_text('image: %s.pgm\nresolution: 0.05\n' % name)
        self.catalog_hash = hashlib.sha256(pgm_raw).hexdigest()
        return self.catalog_hash

    def assert_refused(self, code, kind, params=None):
        with self.assertRaisesRegex(Rejected, '^%s$' % code):
            self.request(kind, params)
        self.assertEqual(self.requests(), {})

    def test_manager_must_be_present_fresh_and_writable(self):
        self.assert_refused('MODE_MANAGER_UNAVAILABLE', 'START_MAPPING')
        self.write_status(updatedAt=WALL - 10.5)
        self.assert_refused('MODE_MANAGER_UNAVAILABLE', 'START_MAPPING')
        (self.mode_dir / 'status.json').write_text('{"mode":"MAPPING"}')
        self.assert_refused('MODE_MANAGER_UNAVAILABLE', 'START_MAPPING')
        self.write_status()
        shutil.rmtree(self.mode_dir / 'requests')
        with self.assertRaisesRegex(Rejected, 'MODE_MANAGER_UNAVAILABLE'):
            self.request('START_MAPPING')

    def test_switching_and_mode_preconditions(self):
        self.write_status(state='SWITCHING')
        for kind in full_protocol.MAPPING_OPERATIONS:
            self.assert_refused('MODE_SWITCH_IN_PROGRESS', kind)
        self.write_status()
        self.assert_refused('MODE_MISMATCH', 'STOP_MAPPING')
        self.assert_refused('MODE_MISMATCH', 'SAVE_MAP')
        self.write_status(mode='MAPPING')
        self.assert_refused('MODE_MISMATCH', 'START_MAPPING')

    def test_request_file_is_atomic_readable_and_accepted_by_the_mode_manager(self):
        from robot_ops.mode_manager import validate_request
        self.write_status(state='FAILED')  # a failed switch can be retried
        self.assertEqual(self.request('START_MAPPING'), 'MODE_CHANGE_REQUESTED')
        path = self.mode_dir / 'requests' / (REQUEST + '.json')
        self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o644)
        self.assertEqual(json.loads(path.read_text()), dict(schema_version=1, request_id=REQUEST,
                                                            operation='START_MAPPING', params={}, created_at=WALL))
        self.assertEqual(validate_request(path.read_bytes(), path.name, WALL + 1)[1], None)
        self.assertEqual([p.name for p in (self.mode_dir / 'requests').iterdir()], [path.name])

    def test_apply_and_rollback_use_the_status_catalog(self):
        self.write_status(mode='MAPPING')
        self.assert_refused('MAP_NOT_FOUND', 'APPLY_MAP')
        self.assert_refused('NO_PREVIOUS_MAP', 'ROLLBACK_MAP')
        self.write_status(maps=['home_20261110', 'map_apartment_20261104'], previousMap='home_20261110')
        self.assert_refused('MAP_NOT_FOUND', 'APPLY_MAP')  # listed, but the catalog directory decides
        self.catalog_map()
        self.assertEqual(self.request('APPLY_MAP'), 'MAP_APPLY_REQUESTED')
        self.assertEqual(self.requests()[REQUEST + '.json']['params'],
                         {'name': 'home_20261110', 'imageSha256': self.catalog_hash})
        self.assertEqual(self.support.request('ROLLBACK_MAP', {}, REQUEST.replace('3f0c', '5f0c')),
                         'MAP_ROLLBACK_REQUESTED')

    def test_save_map_needs_a_received_map_and_a_new_name(self):
        self.write_status(mode='MAPPING', maps=['home_20261110'])
        self.assert_refused('MAP_EXISTS', 'SAVE_MAP')
        self.write_status(mode='MAPPING')
        (self.map_root / 'home_20261110.pgm').write_bytes(b'x')  # beyond the 32 listed: still a catalog name
        self.assert_refused('MAP_EXISTS', 'SAVE_MAP')
        (self.map_root / 'home_20261110.pgm').unlink()
        self.assert_refused('MAP_NOT_READY', 'SAVE_MAP')
        self.assertEqual(list((self.mode_dir / 'pending-maps').iterdir()), [])


class GridTests(unittest.TestCase):
    def test_trinary_thresholds_and_row_flip_match_the_map_loader(self):
        # OccupancyGrid row 0 is the bottom (lowest y): bottom [-1, 0, 25], top [26, 65, 100].
        grid = mapping.grid_from_message(occupancy(3, 2, array('b', [-1, 0, 25, 26, 65, 100])))
        raw = mapping.to_pgm(grid)
        self.assertEqual(raw, b'P5\n3 2\n255\n' + bytes([205, 0, 0, 205, 254, 254]))
        params = yaml.safe_load(mapping.map_yaml('home_20261110', grid))
        self.assertEqual(params, dict(image='home_20261110.pgm', mode='trinary', resolution=0.05,
                                      origin=[-1.0, -2.0, 0.0], negate=0, occupied_thresh=0.65, free_thresh=0.196))
        with tempfile.TemporaryDirectory() as directory:
            image = Path(directory) / 'home_20261110.pgm'
            image.write_bytes(raw)
            self.assertEqual(pgm(image)[:3], (3, 2, 255))
            yaml_path = Path(directory) / 'home_20261110.yaml'
            for row, values in enumerate(([-1, 0, 25], [26, 65, 100])):
                for col, value in enumerate(values):
                    x, y = -1.0 + (col + 0.5) * 0.05, -2.0 + (row + 0.5) * 0.05
                    if value >= 65:
                        with self.assertRaisesRegex(ValueError, 'OCCUPIED'):
                            validate_map_point(yaml_path, params, x, y)
                    elif 0 <= value <= 25:
                        validate_map_point(yaml_path, params, x, y)

    def test_every_occupancy_value_maps_like_map_saver(self):
        values = list(range(-128, 128))
        grid = Grid(len(values), 1, 0.05, 0.0, 0.0, 0.0, array('b', values).tobytes())
        body = mapping.to_pgm(grid).split(b'\n', 3)[3]
        for value, pixel in zip(values, body):
            expected = 205 if value < 0 else 0 if value >= 65 else 254 if value <= 25 else 205
            self.assertEqual(pixel, expected, value)

    def test_invalid_grids_are_ignored(self):
        good = dict(width=2, height=2, data=[0, 0, 0, 0])
        self.assertIsNotNone(mapping.grid_from_message(occupancy(**good)))
        self.assertIsNotNone(mapping.grid_from_message(occupancy(**good, frame='/map')))
        for change in (dict(frame='odom'), dict(data=[0, 0, 0]), dict(width=2049, height=1, data=[0] * 2049),
                       dict(resolution=0.0), dict(resolution=float('nan')), dict(x=float('inf')),
                       dict(width=0, height=0, data=[])):
            with self.subTest(change=change):
                self.assertIsNone(mapping.grid_from_message(occupancy(**dict(good, **change))))
        self.assertIsNotNone(mapping.grid_from_message(occupancy(2048, 1, [0] * 2048)))

    def test_yaml_never_uses_an_exponent_and_keeps_rotation(self):
        grid = Grid(1, 1, 0.05, 1e-17, -3.5, math.pi / 2, b'\x00')
        params = yaml.safe_load(mapping.map_yaml('home_one', grid))
        self.assertEqual(params['origin'][:2], [0.0, -3.5])
        self.assertAlmostEqual(params['origin'][2], math.pi / 2, places=8)
        self.assertIsInstance(params['resolution'], float)
        rotated = mapping.grid_from_message(occupancy(1, 1, [0], qz=math.sin(0.25), qw=math.cos(0.25)))
        self.assertAlmostEqual(rotated.origin_yaw, 0.5)


class SaveMapEndToEndTests(ModeDirCase):
    def setUp(self):
        super().setUp()
        from robot_ops import active_map
        repo = self.base / 'repo'
        maps = repo / active_map.MAPS_REL
        maps.mkdir(parents=True)
        (repo / active_map.CONFIG_REL).parent.mkdir(parents=True)
        for suffix in ('.yaml', '.pgm'):
            shutil.copyfile(ROOT / active_map.MAPS_REL / ('map_apartment_20261104' + suffix),
                            maps / ('map_apartment_20261104' + suffix))
        shutil.copyfile(ROOT / active_map.CONFIG_REL, repo / active_map.CONFIG_REL)
        agent = repo / 'ros2_ws/src/robot_agent/robot_agent'
        agent.mkdir(parents=True)
        shutil.copyfile(ROOT / 'ros2_ws/src/robot_agent/robot_agent/start_pose.py', agent / 'start_pose.py')
        self.repo, self.maps = repo, maps
        self.support.map_root = maps

    def test_gateway_bundle_is_installed_by_the_mode_manager(self):
        from robot_ops.mode_manager import ModeManager
        self.write_status(mode='MAPPING')
        self.support.on_map(occupancy(3, 2, array('b', [-1, 0, 25, 26, 65, 100])))
        self.assertEqual(self.support.request('SAVE_MAP', {'name': 'home_20261110'}, REQUEST), 'MAP_SAVE_REQUESTED')
        pending = sorted(p.name for p in (self.mode_dir / 'pending-maps').iterdir())
        self.assertEqual(pending, ['home_20261110.pgm', 'home_20261110.yaml'])
        for name in pending:
            self.assertEqual(stat.S_IMODE((self.mode_dir / 'pending-maps' / name).stat().st_mode), 0o644)
        expected = (self.mode_dir / 'pending-maps/home_20261110.pgm').read_bytes()
        manager = ModeManager(self.mode_dir, self.repo, runner=Mock(return_value=0), probe=lambda: None,
                              clock=lambda: self.wall, log=lambda message: None)
        manager.state = 'ACTIVE'
        manager.mode = 'MAPPING'
        manager.tick()
        result = json.loads((self.mode_dir / 'status.json').read_text())
        self.assertEqual((result['lastRequestId'], result['lastResult']), (REQUEST, 'MAP_SAVED'))
        self.assertIn('home_20261110', result['maps'])
        self.assertEqual((self.maps / 'home_20261110.pgm').read_bytes(), expected)
        self.assertEqual(mapping.read_status(self.mode_dir / 'status.json', self.wall)[0], 'OK')


class FakeResponse:
    def __init__(self, code):
        self.status = code

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False


class FakeClient:
    def __init__(self, code=204, gate=None):
        self.settings = SimpleNamespace(base_url='https://backend.example/', robot_id=9, key='robot-key')
        self.code, self.gate, self.requests = code, gate, []
        self.started = threading.Event()

    def open(self, request, timeout):
        self.started.set()
        if self.gate is not None:
            self.gate.wait(5)
        self.requests.append((request, timeout))
        if self.code >= 400:
            raise urllib.error.HTTPError(request.full_url, self.code, 'x', {}, None)
        return FakeResponse(self.code)


class UploadTests(ModeDirCase):
    def grid(self):
        return Grid(3, 2, 0.05, -1.0, -2.0, 0.0, array('b', [-1, 0, 25, 26, 65, 100]).tobytes())

    def test_preview_post_matches_the_contract(self):
        client = FakeClient()
        uploader = MapUploader(client, clock=lambda: self.wall)
        self.assertTrue(uploader.post('preview', self.grid(), mapping.to_pgm(self.grid())))
        request, timeout = client.requests[0]
        url = urllib.parse.urlsplit(request.full_url)
        self.assertEqual((url.scheme, url.netloc, url.path),
                         ('https', 'backend.example', '/api/gateway/robots/9/mapping/preview'))
        query = dict(urllib.parse.parse_qsl(url.query))
        self.assertEqual(query, dict(sequence=str(int(WALL * 1000)), resolution='0.05', originX='-1.0',
                                     originY='-2.0', width='3', height='2'))
        self.assertEqual(request.get_method(), 'POST')
        self.assertEqual(request.headers['X-robot-gateway-key'], 'robot-key')
        self.assertEqual(request.headers['Content-type'], 'image/x-portable-graymap')
        self.assertEqual(request.data, mapping.to_pgm(self.grid()))
        self.assertEqual(timeout, mapping.HTTP_TIMEOUT_SECONDS)
        uploader.post('saved-maps/home_20261110', self.grid(), mapping.to_pgm(self.grid()))
        second = urllib.parse.urlsplit(client.requests[1][0].full_url)
        self.assertEqual(second.path, '/api/gateway/robots/9/mapping/saved-maps/home_20261110')
        self.assertGreater(int(dict(urllib.parse.parse_qsl(second.query))['sequence']), int(query['sequence']))

    def test_errors_and_oversized_bodies_are_recorded_not_raised(self):
        uploader = MapUploader(FakeClient(code=401), clock=lambda: self.wall)
        self.assertFalse(uploader.post('preview', self.grid(), mapping.to_pgm(self.grid())))
        self.assertEqual(uploader.last_error, 'HTTP_401')
        client = FakeClient()
        uploader = MapUploader(client, clock=lambda: self.wall)
        self.assertFalse(uploader.post('preview', self.grid(), b'x' * (mapping.MAX_UPLOAD_BYTES + 1)))
        self.assertEqual((uploader.last_error, client.requests), ('MAPPING_UPLOAD_TOO_LARGE', []))

    def test_tick_never_waits_for_http_and_rate_limits_changed_grids(self):
        gate = threading.Event()
        client = FakeClient(gate=gate)
        self.support.uploader = MapUploader(client, clock=lambda: self.wall)
        self.addCleanup(self.support.close)
        self.addCleanup(gate.set)
        self.write_status(mode='MAPPING')
        node = Mock()
        fakes = {'nav_msgs': ModuleType('nav_msgs'), 'nav_msgs.msg': ModuleType('nav_msgs.msg'),
                 'rclpy': ModuleType('rclpy'), 'rclpy.qos': ModuleType('rclpy.qos')}
        fakes['nav_msgs.msg'].OccupancyGrid = 'OccupancyGrid'
        fakes['rclpy.qos'].__dict__.update(QoSProfile=lambda **kw: kw, DurabilityPolicy=SimpleNamespace(
            TRANSIENT_LOCAL='TL'), HistoryPolicy=SimpleNamespace(KEEP_LAST='KL'),
            ReliabilityPolicy=SimpleNamespace(RELIABLE='R'))
        with patch.dict(sys.modules, fakes):
            self.support.tick(node)
        node.create_subscription.assert_called_once()
        topic_type, topic, callback, qos = node.create_subscription.call_args.args
        self.assertEqual((topic_type, topic, qos['durability'], qos['depth']), ('OccupancyGrid', '/map', 'TL', 1))
        callback(occupancy(3, 2, array('b', [-1, 0, 25, 26, 65, 100])))
        started = time.monotonic()
        for _ in range(5):
            self.support.tick(node)  # the worker is blocked inside HTTP
        self.assertLess(time.monotonic() - started, 0.5)
        self.assertTrue(client.started.wait(2), 'the first preview must be in flight before submitting another')
        callback(occupancy(3, 2, array('b', [0] * 6)))
        self.support.tick(node)  # changed, but within 2 s of the previous submission
        self.assertEqual(self.support.sent_version, 1)
        self.mono += mapping.PREVIEW_PERIOD_SECONDS
        self.support.tick(node)
        self.assertEqual(self.support.sent_version, 2)
        self.mono += mapping.PREVIEW_PERIOD_SECONDS
        self.support.tick(node)  # unchanged: nothing new
        self.assertEqual(self.support.sent_version, 2)
        gate.set()
        deadline = time.monotonic() + 3
        while len(client.requests) < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(len(client.requests), 2)
        self.write_status(mode='NAVIGATION')
        self.support.tick(node)
        node.destroy_subscription.assert_called_once()
        self.assertIsNone(self.support.grid)

    def test_no_backend_settings_means_no_upload_and_no_thread(self):
        self.write_status(mode='MAPPING')
        self.support.on_map(occupancy(2, 2, [0] * 4))
        self.support.tick(None)
        self.assertIsNone(self.support.uploader)


class GraphFixture:
    def __init__(self, test, nodes, pubs, subs):
        test.node = Mock()
        test.nodes = [(name, '/') for name in nodes]
        test.node.get_node_names_and_namespaces.side_effect = lambda: test.nodes

        def info(name):
            return SimpleNamespace(node_name=name, node_namespace='/')
        test.info = info
        test.pubs = {topic: [info(name) for name in names] for topic, names in pubs.items()}
        test.subs = {topic: [info(name) for name in names] for topic, names in subs.items()}
        test.node.get_publishers_info_by_topic.side_effect = lambda topic: test.pubs.get(topic, [])
        test.node.get_subscriptions_info_by_topic.side_effect = lambda topic: test.subs.get(topic, [])
        test.node.get_client_names_and_types_by_node.side_effect = lambda name, ns: []


MAPPING_NODES = ('robot_mqtt_gateway_full', 'robot_agent_nav2_adapter', 'slam_toolbox', 'velocity_smoother',
                 'collision_monitor', 'lifecycle_manager_mapping', 'minimal_motor_bridge', 'ros_robot_controller',
                 'hsmibot_sllidar', 'hsmibot_rf2o', 'ekf_filter_node')
MAPPING_PUBS = {'/full/execution_lease': ['robot_mqtt_gateway_full'], '/full/cmd_vel_nav': ['robot_mqtt_gateway_full'],
                '/full/cmd_vel_smoothed': ['velocity_smoother'], '/full/cmd_vel_safe': ['collision_monitor'],
                '/full/set_motor': ['minimal_motor_bridge'], '/full/motor_status': ['minimal_motor_bridge']}
MAPPING_SUBS = {'/full/execution_lease': ['minimal_motor_bridge'], '/full/cmd_vel_nav': ['velocity_smoother'],
                '/full/cmd_vel_smoothed': ['collision_monitor'], '/full/cmd_vel_safe': ['minimal_motor_bridge'],
                '/full/set_motor': ['ros_robot_controller']}


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


class MappingGraphTests(ModeDirCase):
    def setUp(self):
        super().setUp()
        GraphFixture(self, MAPPING_NODES, MAPPING_PUBS, MAPPING_SUBS)
        self.adapter = Mock()
        self.adapter.has_active_goal.return_value = False
        self.localization = Mock()
        self.localization.ready.return_value = True
        self.ros = FullRos(self.node, SimpleNamespace, self.adapter, self.localization,
                           configuration=SimpleNamespace(gate=threading.RLock(), syncing=False, world_model=object(),
                                                         navigation_permitted=lambda _: True),
                           twist_type=Twist, mapping=self.support)
        self.ros.teleop_velocity = Mock()
        self.ros.lease = Mock()
        self.motor_status()
        self.write_status(mode='MAPPING')

    def motor_status(self):
        value = dict(deadline=time.monotonic() + 0.3, execution=None, faulted=False, graph_ready=True)
        self.ros._status(SimpleNamespace(data=json.dumps(value)))

    def sample(self, sequence=1):
        return dict(sessionId='web-one', sequence=sequence, linear={'x': 0.1}, angular={'z': 0.0})

    def test_exact_mapping_graph_is_admitted(self):
        self.assertTrue(self.ros.mapping_graph_ready())
        self.assertFalse(self.ros.graph_ready(), 'the navigation graph check never passes while mapping')

    def test_mapping_graph_denials(self):
        cases = {name: ('node', name) for name in ('amcl', 'map_server', 'bt_navigator', 'controller_server',
                                                    'planner_server', 'behavior_server', 'controller', 'odom_publisher',
                                                    'robot_agent', 'robot_mqtt_gateway')}
        cases.update(missing_slam=('drop', 'slam_toolbox'), missing_collision=('drop', 'collision_monitor'),
                     duplicate_bridge=('node', 'minimal_motor_bridge'),
                     extra_velocity=('pub', '/full/cmd_vel_nav', 'teleop_twist_keyboard'),
                     bypass_safe=('pub', '/full/cmd_vel_safe', 'joystick_control'),
                     second_motor_writer=('pub', '/full/set_motor', 'controller_legacy'),
                     extra_motor_reader=('sub', '/full/set_motor', 'spy'),
                     step_request=('pub', '/robot_agent/step_request', 'robot_agent_old'))
        for label, change in cases.items():
            with self.subTest(label):
                GraphFixture(self, MAPPING_NODES, MAPPING_PUBS, MAPPING_SUBS)
                self.ros.node = self.node
                if change[0] == 'node':
                    self.nodes.append((change[1], '/'))
                elif change[0] == 'drop':
                    self.nodes.remove((change[1], '/'))
                else:
                    table = self.pubs if change[0] == 'pub' else self.subs
                    table.setdefault(change[1], []).append(self.info(change[2]))
                self.assertFalse(self.ros.mapping_graph_ready())
        GraphFixture(self, MAPPING_NODES, MAPPING_PUBS, MAPPING_SUBS)
        self.ros.node = self.node
        for status in ({}, dict(self.ros.status, faulted=True), dict(self.ros.status, graph_ready=False),
                       dict(self.ros.status, _observed=time.monotonic() - 1.1)):
            self.ros.status = status
            self.assertFalse(self.ros.mapping_graph_ready())
        self.motor_status()
        with patch.dict(os.environ, {'HSMIBOT_EXECUTION_MODE': 'simulation'}):
            self.assertFalse(self.ros.mapping_graph_ready())

    def test_teleop_in_mapping_uses_only_the_mapping_graph(self):
        self.assertEqual(self.ros.teleop(self.sample()), 'ACTIVE')
        lease = json.loads(self.ros.lease.publish.call_args.args[0].data)
        self.assertTrue(lease['execution'].startswith('teleop:web-one:'))
        self.assertEqual(self.ros.teleop_velocity.publish.call_args.args[0].linear.x, 0.1)
        self.ros.stop_teleop()
        self.nodes.append(('controller', '/'))  # the legacy motor path appeared
        with self.assertRaisesRegex(Rejected, 'TELEOP_NOT_READY'):
            self.ros.teleop(self.sample(2))
        self.nodes.remove(('controller', '/'))
        self.write_status(mode='NAVIGATION')  # declared NAVIGATION: the mapping graph never qualifies
        with self.assertRaisesRegex(Rejected, 'TELEOP_NOT_READY'):
            self.ros.teleop(self.sample(3))
        # Speed limits are unchanged in MAPPING.
        self.write_status(mode='MAPPING')
        with self.assertRaisesRegex(Rejected, 'TELEOP_NOT_READY'):
            self.ros.teleop(dict(self.sample(4), linear={'x': 0.3}))

    def test_missions_and_localization_operations_are_refused_in_mapping(self):
        with patch.object(FullRos, 'graph_ready', return_value=True):
            self.assertFalse(self.ros.ready())
            with self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
                self.ros.dispatch(dict(workflow_id='m', step_id='s', type='NAVIGATE', action='MOVE_TO_POINT',
                                       params={}))
            self.write_status(state='SWITCHING')  # navigation, but the launch is being replaced
            self.assertFalse(self.ros.ready())
            self.write_status()
            self.assertTrue(self.ros.ready())
            (self.mode_dir / 'status.json').write_text('not json')
            self.assertFalse(self.ros.ready(), 'an invalid Mode Manager status fails closed')
            (self.mode_dir / 'status.json').unlink()
            self.assertTrue(self.ros.ready(), 'no Mode Manager: NAVIGATION exactly as before')
        self.adapter.move_to_point.assert_not_called()
        self.write_status(mode='MAPPING')
        self.ros.pose_type, self.ros.initial_pose = Mock(), Mock()
        with self.assertRaisesRegex(Rejected, 'MODE_MISMATCH'):
            self.ros.set_initial_pose({}, False)
        self.localization.confirm_with_limits = Mock(return_value='LOCALIZATION_CONFIRMED')
        with self.assertRaisesRegex(Rejected, 'MODE_MISMATCH'):
            self.ros.confirm_localization()
        self.ros.initial_pose.publish.assert_not_called()
        self.localization.confirm_with_limits.assert_not_called()

    def test_mapping_operation_requires_idle(self):
        self.ros.teleop(self.sample())
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.ros.mapping_operation('STOP_MAPPING', {}, REQUEST)
        self.ros.stop_teleop()
        self.assertEqual(self.ros.mapping_operation('STOP_MAPPING', {}, REQUEST), 'MODE_CHANGE_REQUESTED')

    def test_auto_drive_mode_locks_human_teleop(self):
        self.write_status(mode='MAPPING', driveMode='AUTO')
        self.assertEqual(self.support.drive_mode(), 'AUTO')
        with self.assertRaisesRegex(Rejected, 'AUTO_MAPPING_ACTIVE'):
            self.ros.teleop(self.sample())
        self.write_status(mode='MAPPING', driveMode='MANUAL')
        self.assertEqual(self.support.drive_mode(), 'MANUAL')
        # Graph readiness is covered by other MappingGraphTests; here only the AUTO fence matters.
        with patch.object(FullRos, 'teleop_graph_ready', return_value=True):
            self.assertEqual(self.ros.teleop(self.sample()), 'ACTIVE')
        self.ros.stop_teleop()

    def test_auto_mapping_enables_collision_zones_manual_disables(self):
        applied = []
        self.ros.set_collision_zones = applied.append
        self.write_status(mode='MAPPING', driveMode='AUTO')
        with patch.object(self.ros, '_explore_pose', return_value=(0.0, 0.0, 0.0)), \
                patch('robot_mqtt_gateway.auto_explore.explore_command', return_value=(0.1, 0.0)), \
                patch.object(FullRos, 'teleop_graph_ready', return_value=True):
            self.ros.auto_mapping_tick()
        self.assertEqual(applied, [True])
        self.assertEqual(self.ros._collision_zones_enabled, True)
        self.assertEqual(self.ros.teleop_session, '__auto_map__')
        self.write_status(mode='MAPPING', driveMode='MANUAL')
        self.ros.auto_mapping_tick()
        self.assertEqual(applied, [True, False])
        self.assertIsNone(self.ros.teleop_session)
        with patch.object(FullRos, 'teleop_graph_ready', return_value=True):
            self.assertEqual(self.ros.teleop(self.sample()), 'ACTIVE')
        self.assertEqual(applied, [True, False])  # already False; no duplicate SetParameters
        self.ros.stop_teleop()

    def test_auto_mapping_does_not_drive_until_zones_are_on(self):
        self.write_status(mode='MAPPING', driveMode='AUTO')
        with patch.object(self.ros, '_sync_mapping_collision_zones', return_value=False), \
                patch.object(FullRos, 'teleop_graph_ready', return_value=True), \
                patch('robot_mqtt_gateway.auto_explore.explore_command', return_value=(0.1, 0.0)) as explore:
            self.ros.auto_mapping_tick()
        explore.assert_not_called()
        self.assertIsNone(self.ros.teleop_session)

    def test_stop_mapping_releases_auto_teleop_and_stays_idle(self):
        """STOP while AUTO must clear the internal lease and not let the tick re-admit before mode switch."""
        self.ros.set_collision_zones = lambda enabled: None
        self.write_status(mode='MAPPING', driveMode='AUTO')
        with patch.object(self.ros, '_explore_pose', return_value=(0.0, 0.0, 0.0)), \
                patch('robot_mqtt_gateway.auto_explore.explore_command', return_value=(0.1, 0.0)), \
                patch.object(FullRos, 'teleop_graph_ready', return_value=True):
            self.ros.auto_mapping_tick()
            self.assertEqual(self.ros.teleop_session, '__auto_map__')
            self.assertEqual(self.ros.mapping_operation('STOP_MAPPING', {}, REQUEST), 'MODE_CHANGE_REQUESTED')
            self.assertIsNone(self.ros.teleop_session)
            self.assertTrue(self.ros._auto_mapping_suspend)
            self.ros.auto_mapping_tick()  # must not restart AUTO motion while STOP is in flight
            self.assertIsNone(self.ros.teleop_session)

    def test_rejected_stop_mapping_resumes_auto(self):
        """ROBOT_BUSY on STOP must not leave suspend stuck — otherwise AUTO never drives again."""
        self.ros.set_collision_zones = lambda enabled: None
        self.write_status(mode='MAPPING', driveMode='AUTO')
        self.ros.active = object()  # busy Mission/local work
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.ros.mapping_operation('STOP_MAPPING', {}, REQUEST)
        self.assertFalse(self.ros._auto_mapping_suspend)
        self.ros.active = None
        with patch.object(self.ros, '_explore_pose', return_value=(0.0, 0.0, 0.0)), \
                patch('robot_mqtt_gateway.auto_explore.explore_command', return_value=(0.1, 0.0)), \
                patch.object(FullRos, 'teleop_graph_ready', return_value=True):
            self.ros.auto_mapping_tick()
        self.assertEqual(self.ros.teleop_session, '__auto_map__')

    def test_auto_escape_reverses_then_turns(self):
        """Near a wall: drop stop zones, reverse, turn, then resume frontier motion."""
        applied = []
        self.ros.set_collision_zones = applied.append
        self.write_status(mode='MAPPING', driveMode='AUTO')
        self.ros._auto_scan_front = 0.25
        with patch.object(self.ros, '_explore_pose', return_value=(0.0, 0.0, 0.0)), \
                patch('robot_mqtt_gateway.auto_explore.explore_command', return_value=(0.0, 0.4)), \
                patch.object(FullRos, 'teleop_graph_ready', return_value=True):
            self.ros.auto_mapping_tick()  # arm escape (zones off), no motion yet
            self.assertEqual(self.ros._auto_escape[0], 'back')
            self.assertEqual(self.ros._auto_escape[2], 1.0)  # sticky +1, ignore frontier flip
            self.assertIn(False, applied)
            self.ros.auto_mapping_tick()  # reverse
            self.assertLess(self.ros.teleop_command[0], 0.0)
            self.assertEqual(self.ros.teleop_command[1], 0.0)
            # Expire reverse phase.
            self.ros._auto_escape = ('back', time.monotonic() - 0.01, 1.0)
            self.ros.auto_mapping_tick()
            self.assertEqual(self.ros._auto_escape[0], 'turn')
            self.assertEqual(self.ros.teleop_command[0], 0.0)
            self.assertGreater(self.ros.teleop_command[1], 0.0)
            # Expire turn → clear escape + start cooldown.
            self.ros._auto_escape = ('turn', time.monotonic() - 0.01, 1.0)
            self.ros.auto_mapping_tick()
            self.assertIsNone(self.ros._auto_escape)
            self.assertGreater(self.ros._auto_escape_cooldown_until, time.monotonic())

    def test_auto_escape_keeps_same_turn_side_while_stuck(self):
        """After reverse+turn, a still-blocked front pivots the same way instead of reverse+flip."""
        self.ros.set_collision_zones = lambda enabled: None
        self.write_status(mode='MAPPING', driveMode='AUTO')
        self.ros._auto_scan_front = 0.25
        self.ros._auto_escape_sign = 1.0
        self.ros._auto_escape_cooldown_until = time.monotonic() + 5.0
        with patch.object(FullRos, 'teleop_graph_ready', return_value=True), \
                patch('robot_mqtt_gateway.auto_explore.explore_command', return_value=(0.0, -0.4)):
            self.ros.auto_mapping_tick()
            self.assertIsNone(self.ros._auto_escape)  # no second reverse
            self.assertEqual(self.ros.teleop_command[0], 0.0)
            self.assertGreater(self.ros.teleop_command[1], 0.0)  # still +sign, not frontier -0.4

    def test_collision_zone_sync_is_nonblocking_and_completes_via_callback(self):
        """Production must not spin the node inside the timer; the async callback arms AUTO later."""
        class _Future:
            def __init__(self):
                self._callbacks = []
            def add_done_callback(self, callback):
                self._callbacks.append(callback)
            def complete(self, result):
                self._result = result
                for callback in list(self._callbacks):
                    callback(self)
            def result(self):
                return self._result

        class _Client:
            def __init__(self):
                self.future = _Future()
            def service_is_ready(self):
                return True
            def wait_for_service(self, timeout_sec=0.0):
                return True
            def call_async(self, request):
                self.request = request
                return self.future

        class _Result:
            def __init__(self, ok, n=4):
                self.results = [type('R', (), {'successful': ok})() for _ in range(n)]

        client = _Client()
        self.ros._collision_zone_client = client
        self.assertFalse(self.ros._sync_mapping_collision_zones(True))
        self.assertIsNone(self.ros._collision_zones_enabled)
        self.assertEqual(self.ros._collision_zones_pending, True)
        # A second tick with the same desire does not spam another SetParameters.
        self.assertFalse(self.ros._sync_mapping_collision_zones(True))
        self.assertIs(client.future, self.ros._collision_zone_client.future)
        # Without rclpy on the host, request is a placeholder object; with ROS it carries 4 params.
        client.future.complete(_Result(True))
        self.assertEqual(self.ros._collision_zones_enabled, True)
        self.assertIsNone(self.ros._collision_zones_pending)
        self.assertTrue(self.ros._sync_mapping_collision_zones(True))

    def test_collision_zone_sync_retries_after_pending_timeout(self):
        """A lost SetParameters callback must not freeze AUTO forever."""
        class _Future:
            def __init__(self):
                self._callbacks = []
            def add_done_callback(self, callback):
                self._callbacks.append(callback)
            def result(self):
                return None

        class _Client:
            def __init__(self):
                self.calls = 0
                self.future = _Future()
            def service_is_ready(self):
                return True
            def wait_for_service(self, timeout_sec=0.0):
                return True
            def call_async(self, request):
                self.calls += 1
                self.future = _Future()
                return self.future

        client = _Client()
        self.ros._collision_zone_client = client
        self.assertFalse(self.ros._sync_mapping_collision_zones(True))
        self.assertEqual(client.calls, 1)
        self.assertFalse(self.ros._sync_mapping_collision_zones(True))
        self.assertEqual(client.calls, 1)  # still within the retry window
        self.ros._collision_zones_pending_since = time.monotonic() - 2.1
        self.assertFalse(self.ros._sync_mapping_collision_zones(True))
        self.assertEqual(client.calls, 2)

    def test_navigation_tick_does_not_disable_collision_zones(self):
        applied = []
        self.ros.set_collision_zones = applied.append
        self.write_status(mode='NAVIGATION')
        self.ros.auto_mapping_tick()
        self.assertEqual(applied, [])
        self.assertIsNone(self.ros._collision_zones_enabled)


class StartSaveTests(ModeDirCase):
    """saveAsStart falls back to a host SAVE_START only when the Gateway has no writable START of its own."""

    def setUp(self):
        super().setUp()
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from test_operations import Empty, PoseMessage, map_identity, official_cells
        self.local, self.free, _ = official_cells()
        self.ros = FullRos(Mock(), SimpleNamespace, Mock(), Mock(),
                           configuration=SimpleNamespace(gate=threading.RLock(), syncing=False, world_model=None,
                                                         navigation_permitted=lambda _: True),
                           pose_type=PoseMessage, empty_type=Empty, local_map=self.local, mapping=self.support)
        self.ros.initial_pose = Mock()
        self.ros.nomotion = Mock()
        self.params = dict(map=map_identity(self.local), x=self.free[0], y=self.free[1], yaw=0.25, saveAsStart=True)

    def test_host_save_is_requested_after_publishing(self):
        self.write_status()
        with patch.dict(os.environ, {'HSMIBOT_START_POSE': ''}):
            self.assertEqual(self.ros.set_initial_pose(self.params, True, request_id=REQUEST),
                             'INITIAL_POSE_PUBLISHED_START_SAVE_REQUESTED')
        self.ros.initial_pose.publish.assert_called_once()
        self.assertEqual(self.requests(), {REQUEST + '.json': dict(
            schema_version=1, request_id=REQUEST, operation='SAVE_START',
            params=dict(x=self.free[0], y=self.free[1], yaw=0.25), created_at=WALL)})

    def test_unavailable_manager_keeps_the_old_refusal(self):
        for changes in (None, dict(mode='MAPPING'), dict(state='SWITCHING'), dict(updatedAt=WALL - 11)):
            if changes is not None:
                self.write_status(**changes)
            with self.subTest(changes=changes), patch.dict(os.environ, {'HSMIBOT_START_POSE': ''}), \
                    self.assertRaisesRegex(Rejected, 'MODE_MISMATCH|START_POSE_SAVE_UNAVAILABLE'):
                self.ros.set_initial_pose(self.params, True, request_id=REQUEST)
        self.ros.initial_pose.publish.assert_not_called()
        self.assertEqual(self.requests(), {})

    def test_own_writable_start_is_still_preferred(self):
        self.write_status()
        target = self.base / 'start' / 'start-pose.json'
        target.parent.mkdir()
        with patch.dict(os.environ, {'HSMIBOT_START_POSE': str(target)}):
            self.assertEqual(self.ros.set_initial_pose(self.params, True, request_id=REQUEST),
                             'INITIAL_POSE_PUBLISHED_START_SAVED')
        self.assertTrue(target.exists())
        self.assertEqual(self.requests(), {})


class TelemetryModeTests(ModeDirCase):
    def snapshot(self, path=None):
        state = TelemetryState(monotonic=lambda: 1.0,
                               mode_status_path=str(self.mode_dir / 'status.json') if path is None else path)
        value = state.snapshot('a' * 32, 1, self.wall)
        self.assertIsNone(next(VALIDATOR.iter_errors(value), None))
        return value

    def test_absent_file_or_disabled_source_omits_the_key(self):
        self.assertNotIn('mode', self.snapshot())
        self.write_status()
        self.assertNotIn('mode', TelemetryState().snapshot('a' * 32, 1, self.wall))

    def test_valid_status_is_reported_with_its_age(self):
        self.write_status(mode='MAPPING', maps=['home_20261110', 'map_apartment_20261104'],
                          lastRequestId=REQUEST, lastResult='MAP_SAVED', updatedAt=WALL - 0.8)
        self.assertEqual(self.snapshot()['mode'], dict(
            mode='MAPPING', state='ACTIVE', activeMap='map_apartment_20261104', activeMapSha256=None, previousMap=None,
            maps=['home_20261110', 'map_apartment_20261104'], lastRequestId=REQUEST, lastResult='MAP_SAVED',
            driveMode=None, ageMs=800))
        self.write_status(updatedAt=WALL - 60)
        self.assertEqual(self.snapshot()['mode']['ageMs'], 60000)

    def test_a_long_catalog_is_shortened_so_the_whole_sample_still_fits(self):
        names = ['m%02d_' % i + 'x' * 59 for i in range(32)]
        active, previous = names[0], names[31]
        self.write_status(maps=names, activeMap=active, previousMap=previous)
        state = TelemetryState(monotonic=lambda: 1.0, environment_source=True, localization_source=True,
                               mode_status_path=str(self.mode_dir / 'status.json'))
        state.on_plan('map', [(-123.45 + i, 456.78 - i) for i in range(64)])
        state.on_pose('map', -123.45, 456.78, 0.1, 0.99)
        state.on_localization_status('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_UNVERIFIED')
        value = state.snapshot('a' * 32, 1, self.wall)
        self.assertLessEqual(len(canonical(value).encode()), 4096)
        maps = value['mode']['maps']
        self.assertIn(active, maps)
        self.assertIn(previous, maps)
        self.assertEqual(len(value['plan']['points']), 32)
        self.assertIsNone(next(VALIDATOR.iter_errors(value), None))

    def test_an_oversize_sample_drops_catalog_names_but_keeps_active_and_previous(self):
        from robot_mqtt_gateway.telemetry import fit_mode_maps
        names = ['m%02d_' % i + 'x' * 59 for i in range(32)]
        value = dict(mode=dict(mode='NAVIGATION', state='ACTIVE', activeMap=names[5], previousMap=names[31],
                               maps=list(names), lastRequestId=None, lastResult=None, ageMs=0), pad='p' * 2400)
        self.assertRaises(Rejected, canonical, value)
        fit_mode_maps(value)
        self.assertLessEqual(len(canonical(value).encode()), 4096)
        maps = value['mode']['maps']
        self.assertLess(len(maps), 32)
        self.assertEqual(maps, [n for n in names if n in maps], 'order is preserved')
        self.assertIn(names[5], maps)
        self.assertIn(names[31], maps)

    def test_invalid_unreadable_or_too_old_is_null(self):
        for raw in ('{', json.dumps(status(mode='SLAM')), json.dumps(status(maps=['../x'])),
                    json.dumps(status(maps=['m%d' % i for i in range(33)])), json.dumps(status(lastResult='lower')),
                    json.dumps(status(lastRequestId='x')), json.dumps(status(extra=1)),
                    json.dumps(status(updatedAt=WALL - 60.001)), json.dumps(status(updatedAt=WALL + 6)),
                    json.dumps(status(activeMap='a' * 65))):
            (self.mode_dir / 'status.json').write_text(raw)
            with self.subTest(raw=raw[:60]):
                self.assertIsNone(self.snapshot()['mode'])

    def test_config_default_null_and_path_rules(self):
        config = TelemetryConfig.load(ROOT / 'ops/mqtt/telemetry.json.example')
        self.assertEqual(config.mode_status_path, '/var/lib/hsmibot-mode/status.json')
        self.assertIsNone(replace(config, mode_status_path=None).mode_status_path)
        for bad in ('relative/status.json', '/var/lib/../status.json', 7):
            with self.assertRaisesRegex(Rejected, 'ABSOLUTE_PATH_REQUIRED'):
                replace(config, mode_status_path=bad)


if __name__ == '__main__':
    unittest.main()
