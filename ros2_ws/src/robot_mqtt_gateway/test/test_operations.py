"""T05 operations channel (docs/contracts/navigation-ops-v1.md sections 2-3): fake ROS/MQTT only."""

from dataclasses import replace
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from helpers import GatewayCase, ROOT

for relative in ('robot_agent',):
    sys.path.insert(0, str(ROOT / 'ros2_ws/src' / relative))

from robot_agent.configuration import LocalMap
from robot_agent.start_pose import pgm
from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.full_engine import OPERATION_ACK_CACHE, FullEngine
from robot_mqtt_gateway.full_ros import FullRos
from robot_mqtt_gateway.localization import LocalizationGuard, LocalizationState, covariance_within
from robot_mqtt_gateway.protocol import SCHEMA, VALIDATOR, Rejected, canonical
from robot_mqtt_gateway.telemetry import TelemetryConfig, TelemetryState

NAV_ROOT = ROOT / 'ros2_ws/src/navigation'
MAP_ROOT = ROOT / 'ros2_ws/src/slam/maps'
REQUEST = '3f0c2a8e-6b1d-4c1e-9a55-0d7f1d7f6a01'


def iso(wall):
    return datetime.fromtimestamp(wall, timezone.utc).isoformat(timespec='milliseconds').replace('+00:00', 'Z')


def official_cells():
    """World coordinates of one FREE and one non-FREE cell centre of the deployed official map."""
    local = LocalMap(NAV_ROOT, MAP_ROOT)
    width, height, maximum, pixels = local.raster
    resolution, origin = local.params['resolution'], local.params['origin']
    found = {}
    for row in range(height):
        for col in range(width):
            occupancy = 1.0 - pixels[row * width + col] / maximum
            kind = 'free' if occupancy < local.params['free_thresh'] else 'blocked'
            if kind not in found:
                found[kind] = (round(origin[0] + (col + 0.5) * resolution, 4),
                               round(origin[1] + (height - 1 - row + 0.5) * resolution, 4))
    return local, found['free'], found['blocked']


def map_identity(local):
    params = local.params
    return dict(name=Path(local.record['map_name']).stem, resolution=params['resolution'],
                originX=params['origin'][0], originY=params['origin'][1],
                width=local.raster[0], height=local.raster[1])


def operation(wall, kind='SET_INITIAL_POSE', params=None, request=REQUEST, window=10):
    if kind == 'SAVE_MAP':
        params = params if params is not None else {'name': 'home_20261110'}
    elif kind == 'APPLY_MAP':
        params = params if params is not None else {'name': 'home_20261110', 'imageSha256': 'a' * 64}
    elif kind != 'SET_INITIAL_POSE':
        params = {}
    elif params is None:
        local, free, _ = official_cells()
        params = dict(map=map_identity(local), x=free[0], y=free[1], yaw=0.5, saveAsStart=False)
    return dict(schemaVersion=2, type='OPERATION', robotId='hsmibot', requestId=request, operation=kind,
                sentAt=iso(wall), expiresAt=iso(wall + window), params=params)


class ValidationTests(unittest.TestCase):
    wall = 1800000000.0

    def test_valid_requests_pass_and_match_the_published_schema(self):
        for kind in full_protocol.OPERATIONS:
            value = operation(self.wall, kind)
            self.assertEqual(full_protocol.validate_operation(value, self.wall + 1), value)
            self.assertIsNone(next(VALIDATOR.iter_errors(value), None), kind)
        ack = full_protocol.operation_ack(REQUEST, 'SET_INITIAL_POSE', True, 'INITIAL_POSE_PUBLISHED', iso(self.wall))
        self.assertIsNone(next(VALIDATOR.iter_errors(ack), None))

    def test_envelope_rejections_are_invalid_operation(self):
        base = operation(self.wall)
        bad = [dict(base, extra=1), {k: v for k, v in base.items() if k != 'params'},
               dict(base, schemaVersion=1), dict(base, schemaVersion=True), dict(base, type='COMMAND'),
               dict(base, robotId='other'), dict(base, requestId=REQUEST.upper()), dict(base, requestId='1'),
               dict(base, operation='DRIVE'), dict(base, sentAt='2027-01-15T08:00:00+00:00'),
               dict(base, sentAt='nope'), dict(base, expiresAt=base['sentAt']),
               dict(base, expiresAt=iso(self.wall + 10.001)), dict(base, expiresAt=iso(self.wall - 1)),
               dict(operation(self.wall, 'CONFIRM_LOCALIZATION'), params={'x': 1})]
        for value in bad:
            with self.subTest(value=value), self.assertRaisesRegex(Rejected, '^INVALID_OPERATION$'):
                full_protocol.validate_operation(value, self.wall + 1)

    def test_params_rejections_are_invalid_operation(self):
        base = operation(self.wall)
        params = base['params']
        for change in (dict(x=1001), dict(y=float('nan')), dict(yaw=3.2), dict(x=True), dict(saveAsStart=1),
                       dict(extra=1), dict(map=dict(params['map'], extra=1)), dict(map=dict(params['map'], name='')),
                       dict(map=dict(params['map'], resolution=0)), dict(map=dict(params['map'], width=1.5)),
                       dict(map=dict(params['map'], height=0)), dict(map=dict(params['map'], originX='1'))):
            with self.subTest(change=change), self.assertRaisesRegex(Rejected, '^INVALID_OPERATION$'):
                full_protocol.validate_operation(dict(base, params=dict(params, **change)), self.wall + 1)
        with self.assertRaisesRegex(Rejected, '^INVALID_OPERATION$'):
            full_protocol.validate_operation(dict(base, params={k: v for k, v in params.items() if k != 'map'}),
                                             self.wall + 1)

    def test_expired_request_is_never_executed_late(self):
        value = operation(self.wall, window=2)
        with self.assertRaisesRegex(Rejected, '^REQUEST_EXPIRED$'):
            full_protocol.validate_operation(value, self.wall + 2)
        self.assertEqual(full_protocol.validate_operation(value, self.wall + 1.999), value)

    def test_identity_needs_both_request_id_and_operation(self):
        self.assertEqual(full_protocol.operation_identity(operation(self.wall)), (REQUEST, 'SET_INITIAL_POSE'))
        for value in (None, {}, dict(requestId=REQUEST), dict(requestId=REQUEST, operation='X'),
                      dict(requestId='x', operation='CONFIRM_LOCALIZATION')):
            self.assertIsNone(full_protocol.operation_identity(value))

    def test_topics_and_schema_copies(self):
        topics = full_protocol.topics('hsmibot/v2')
        self.assertEqual(topics['OPERATION'], 'hsmibot/v2/robots/hsmibot/operations')
        self.assertEqual(topics['OPERATION_ACK'], 'hsmibot/v2/robots/hsmibot/operation-acks')
        source = ROOT / 'docs/contracts/mqtt-v2/mqtt-v2.schema.json'
        packaged = ROOT / 'ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/schema/mqtt-v2.schema.json'
        self.assertEqual(source.read_bytes(), packaged.read_bytes())
        import hashlib
        lines = dict(reversed(line.split('  ')) for line in
                     (ROOT / 'docs/contracts/mqtt-v2/snapshot.sha256').read_text().splitlines())
        for name, digest in lines.items():
            self.assertEqual(hashlib.sha256((source.parent / name).read_bytes()).hexdigest(), digest, name)
        kinds = {branch['properties']['type'].get('const') for branch in SCHEMA['oneOf']}
        self.assertLessEqual({'OPERATION', 'OPERATION_ACK'}, kinds)

    def test_contract_copy_is_present(self):
        text = (ROOT / 'docs/contracts/navigation-ops-v1.md').read_text()
        self.assertIn('## 2. Robot operations channel (T05)', text)
        self.assertIn('## 3. Telemetry `localization` (optional key)', text)


class OperationEngineTests(GatewayCase):
    def setUp(self):
        super().setUp()
        self.config = replace(self.config, profile='full_navigation')
        self.ros.faulted, self.ros.active = False, None
        self.ros.stop = lambda step=None, fault=False: None
        self.ros.renew = lambda *args: None
        self.ros.poll = lambda: None
        self.ros.clear_fault = Mock(return_value=True)
        self.ros.set_initial_pose = Mock(return_value='INITIAL_POSE_PUBLISHED')
        self.ros.confirm_localization = Mock(return_value='LOCALIZATION_CONFIRMED')
        self.engine = FullEngine(self.config, self.journal, self.transport, self.ros, self.authority,
                                 clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        self.topics = full_protocol.topics(self.config.topic_prefix)

    def send(self, value, **changes):
        args = dict(topic=self.topics['OPERATION'], raw=canonical(value) if isinstance(value, dict) else value,
                    qos=1, retained=False, epoch=self.transport.epoch)
        args.update(changes)
        return self.engine.receive(**args)

    def acks(self):
        return [value for topic, value in self.transport.publications if topic == self.topics['OPERATION_ACK']]

    def test_set_initial_pose_is_executed_once_and_acked(self):
        value = operation(self.clock.wall)
        self.send(value)
        self.ros.set_initial_pose.assert_called_once_with(value['params'], False, request_id=REQUEST)
        [ack] = self.acks()
        self.assertEqual(ack, dict(schemaVersion=2, type='OPERATION_ACK', robotId='hsmibot', requestId=REQUEST,
                                   operation='SET_INITIAL_POSE', accepted=True, status='INITIAL_POSE_PUBLISHED',
                                   observedAt=iso(self.clock.wall)))
        self.assertIsNone(next(VALIDATOR.iter_errors(ack), None))
        self.assertFalse(self.ros.requests, 'an operation never dispatches a step')

    def test_confirm_localization_routes_to_the_guard(self):
        self.send(operation(self.clock.wall, 'CONFIRM_LOCALIZATION'))
        self.ros.confirm_localization.assert_called_once_with()
        self.assertEqual(self.acks()[0]['status'], 'LOCALIZATION_CONFIRMED')

    def test_auto_localize_routes_to_the_matcher_and_acks(self):
        self.ros.auto_localize = Mock(return_value='AUTO_LOCALIZE_PUBLISHED')
        self.send(operation(self.clock.wall, 'AUTO_LOCALIZE'))
        self.ros.auto_localize.assert_called_once_with()
        [ack] = self.acks()
        self.assertEqual((ack['operation'], ack['accepted'], ack['status']),
                         ('AUTO_LOCALIZE', True, 'AUTO_LOCALIZE_PUBLISHED'))
        self.assertIsNone(next(VALIDATOR.iter_errors(ack), None))
        self.assertFalse(self.ros.requests, 'an operation never dispatches a step')

    def test_duplicate_request_id_resends_the_original_ack_without_executing(self):
        value = operation(self.clock.wall)
        self.send(value)
        first = self.acks()[0]
        self.clock.advance(5)
        self.ros.set_initial_pose.return_value = 'SOMETHING_ELSE'
        self.send(value)
        self.clock.advance(20)  # even after expiry the redelivery only re-sends the cached ACK
        self.send(value)
        self.assertEqual(self.ros.set_initial_pose.call_count, 1)
        self.assertEqual(self.acks(), [first, first, first])

    def test_a_rejected_request_is_also_answered_once(self):
        self.ros.idle = lambda: False
        value = operation(self.clock.wall)
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.send(value)
        self.ros.idle = lambda: True
        self.send(value)  # duplicate: the original rejection, not a late execution
        self.ros.set_initial_pose.assert_not_called()
        self.assertEqual([ack['status'] for ack in self.acks()], ['ROBOT_BUSY', 'ROBOT_BUSY'])

    def test_lru_is_bounded(self):
        for index in range(OPERATION_ACK_CACHE + 5):
            self.send(operation(self.clock.wall, 'CONFIRM_LOCALIZATION', request='%08x-0000-4000-8000-000000000000' % index))
        self.assertEqual(len(self.engine.operation_acks), OPERATION_ACK_CACHE)
        self.assertNotIn('00000000-0000-4000-8000-000000000000', self.engine.operation_acks)

    def test_busy_journal_step_rejects_without_side_effect(self):
        self.engine.receive(topic=self.topics['COMMAND'], raw=canonical(self.cmd), qos=1, retained=False,
                            epoch=self.transport.epoch)
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.send(operation(self.clock.wall))
        self.ros.set_initial_pose.assert_not_called()
        self.assertEqual(self.acks()[0], dict(self.acks()[0], accepted=False, status='ROBOT_BUSY'))

    def test_active_goal_or_teleop_rejects(self):
        self.ros.active = {'step_id': 's'}
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.send(operation(self.clock.wall, 'CONFIRM_LOCALIZATION'))
        self.ros.active = None
        self.ros.idle = lambda: False  # a Teleop session, effect or Nav2 worker still owns the robot
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.send(operation(self.clock.wall, 'CONFIRM_LOCALIZATION', request=REQUEST.replace('3f0c', '7f0c')))
        self.ros.confirm_localization.assert_not_called()
        self.assertEqual([a['status'] for a in self.acks()], ['ROBOT_BUSY', 'ROBOT_BUSY'])

    def test_latched_unresolved_goal_rejects_until_proven_idle(self):
        self.ros.faulted = True
        self.ros.clear_fault.return_value = False
        with self.assertRaisesRegex(Rejected, 'GOAL_UNRESOLVED'):
            self.send(operation(self.clock.wall))
        self.ros.set_initial_pose.assert_not_called()
        self.ros.clear_fault.return_value = True
        self.send(operation(self.clock.wall, request=REQUEST.replace('3f0c', '4f0c')))
        self.ros.set_initial_pose.assert_called_once()

    def test_invalid_and_expired_requests_are_acked_when_identity_is_known(self):
        with self.assertRaisesRegex(Rejected, 'INVALID_OPERATION'):
            self.send(dict(operation(self.clock.wall), extra=1))
        expired = operation(self.clock.wall - 20, request=REQUEST.replace('3f0c', '5f0c'))
        with self.assertRaisesRegex(Rejected, 'REQUEST_EXPIRED'):
            self.send(expired)
        self.assertEqual([(a['accepted'], a['status']) for a in self.acks()],
                         [(False, 'INVALID_OPERATION'), (False, 'REQUEST_EXPIRED')])
        # No well-formed identity: nothing to answer, nothing executed.
        with self.assertRaises(Rejected):
            self.send(dict(operation(self.clock.wall), requestId='bad'))
        with self.assertRaises(Rejected):
            self.send(b'{')
        self.assertEqual(len(self.acks()), 2)
        self.ros.set_initial_pose.assert_not_called()

    def test_ros_rejection_and_unexpected_errors_still_ack(self):
        self.ros.set_initial_pose.side_effect = Rejected('MAP_MISMATCH')
        with self.assertRaisesRegex(Rejected, 'MAP_MISMATCH'):
            self.send(operation(self.clock.wall))
        self.ros.confirm_localization.side_effect = RuntimeError('boom')
        with self.assertRaisesRegex(Rejected, 'NOT_READY'):
            self.send(operation(self.clock.wall, 'CONFIRM_LOCALIZATION', request=REQUEST.replace('3f0c', '6f0c')))
        self.assertEqual([a['status'] for a in self.acks()], ['MAP_MISMATCH', 'NOT_READY'])

    def test_stale_connection_qos_and_retained_are_refused_before_parsing(self):
        for changes, code in ((dict(epoch=self.transport.epoch + 1), 'STALE_MQTT_CONNECTION'),
                              (dict(qos=0), 'QOS_OR_RETAIN_REJECTED'), (dict(retained=True), 'QOS_OR_RETAIN_REJECTED')):
            with self.subTest(changes=changes), self.assertRaisesRegex(Rejected, code):
                self.send(operation(self.clock.wall), **changes)
        self.assertFalse(self.acks())
        self.ros.set_initial_pose.assert_not_called()

    def test_pump_acknowledges_the_mqtt_delivery_after_a_rejection(self):
        self.ros.idle = lambda: False
        self.transport.events.append((self.topics['OPERATION'], canonical(operation(self.clock.wall)), 1, False, 9,
                                      self.transport.epoch))
        self.engine.pump()
        self.assertEqual(self.transport.acknowledgements, [(9, 1)])
        self.assertEqual(self.engine.diagnostics['ROBOT_BUSY'], 1)


class PoseMessage:
    def __init__(self):
        self.header = SimpleNamespace(frame_id='', stamp=None)
        self.pose = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                                         orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)),
                                    covariance=None)


class Empty:
    Request = staticmethod(lambda: 'nomotion')


class FullRosOperationTests(unittest.TestCase):
    def setUp(self):
        self.local, self.free, self.blocked = official_cells()
        self.node = Mock()
        self.node.get_clock.return_value.now.return_value.to_msg.return_value = 'stamp'
        self.adapter = Mock()
        self.adapter.has_active_goal.return_value = False
        self.localization = Mock()
        self.ros = FullRos(self.node, SimpleNamespace, self.adapter, self.localization,
                           configuration=SimpleNamespace(gate=threading.RLock(), syncing=False, world_model=None,
                                                         navigation_permitted=lambda _: True),
                           pose_type=PoseMessage, empty_type=Empty, local_map=self.local)
        self.ros.initial_pose = Mock()
        self.ros.nomotion = Mock()
        self.ros.nomotion.service_is_ready.return_value = True
        self.ros.lease = Mock()
        self.temp = tempfile.TemporaryDirectory(prefix='start-pose-')
        self.addCleanup(self.temp.cleanup)

    def params(self, **changes):
        value = dict(map=map_identity(self.local), x=self.free[0], y=self.free[1], yaw=math.pi / 2, saveAsStart=False)
        value.update(changes)
        return value

    def test_publishes_one_initial_pose_and_drops_ready_immediately(self):
        self.assertEqual(self.ros.set_initial_pose(self.params(), False), 'INITIAL_POSE_PUBLISHED')
        [call] = self.ros.initial_pose.publish.call_args_list
        message = call.args[0]
        self.assertEqual((message.header.frame_id, message.header.stamp), ('map', 'stamp'))
        position, orientation = message.pose.pose.position, message.pose.pose.orientation
        self.assertEqual((position.x, position.y, position.z), (self.free[0], self.free[1], 0.0))
        self.assertAlmostEqual(orientation.z, math.sin(math.pi / 4))
        self.assertAlmostEqual(orientation.w, math.cos(math.pi / 4))
        covariance = message.pose.covariance
        self.assertEqual(len(covariance), 36)
        self.assertEqual((covariance[0], covariance[7]), (0.25, 0.25))
        self.assertAlmostEqual(covariance[35], (math.pi / 12) ** 2)
        self.assertEqual(sum(1 for value in covariance if value), 3)
        self.localization.reset.assert_called_once_with()
        self.ros.nomotion.call_async.assert_called_once_with('nomotion')
        self.ros.lease.publish.assert_not_called()
        self.adapter.move_to_point.assert_not_called()

    def test_nomotion_is_best_effort(self):
        self.ros.nomotion.call_async.side_effect = RuntimeError('no amcl')
        self.assertEqual(self.ros.set_initial_pose(self.params(), False), 'INITIAL_POSE_PUBLISHED')
        self.ros.nomotion.service_is_ready.return_value = False
        self.assertEqual(self.ros.set_initial_pose(self.params(), False), 'INITIAL_POSE_PUBLISHED')

    def test_map_mismatch_never_publishes(self):
        identity = map_identity(self.local)
        for change in (dict(name='map_classroom'), dict(resolution=identity['resolution'] + 2e-6),
                       dict(originX=identity['originX'] - 2e-6), dict(originY=identity['originY'] + 1e-3),
                       dict(width=identity['width'] + 1), dict(height=identity['height'] - 1)):
            with self.subTest(change=change), self.assertRaisesRegex(Rejected, 'MAP_MISMATCH'):
                self.ros.set_initial_pose(self.params(map=dict(identity, **change)), False)
        # Within tolerance is the same map version.
        self.ros.set_initial_pose(self.params(map=dict(identity, originX=identity['originX'] + 5e-7)), False)
        self.assertEqual(self.ros.initial_pose.publish.call_count, 1)

    def test_rotated_or_changed_active_map_is_a_mismatch(self):
        self.local.params = dict(self.local.params, origin=[self.local.params['origin'][0],
                                                            self.local.params['origin'][1], 0.1])
        self.local.refresh = lambda: None
        with self.assertRaisesRegex(Rejected, 'MAP_MISMATCH'):
            self.ros.set_initial_pose(self.params(), False)
        from robot_agent.configuration import ConfigurationError
        def broken():
            raise ConfigurationError('MAP_MISMATCH')
        self.local.refresh = broken
        with self.assertRaisesRegex(Rejected, 'MAP_MISMATCH'):
            self.ros.set_initial_pose(self.params(), False)
        self.ros.initial_pose.publish.assert_not_called()

    def test_pose_outside_or_not_free_never_publishes(self):
        for x, y in (self.blocked, (self.local.params['origin'][0] - 0.1, self.free[1]), (100.0, 100.0)):
            with self.subTest(x=x, y=y), self.assertRaisesRegex(Rejected, 'POSE_NOT_FREE'):
                self.ros.set_initial_pose(self.params(x=x, y=y), False)
        self.ros.initial_pose.publish.assert_not_called()
        self.localization.reset.assert_not_called()

    def test_busy_or_unconfigured_publisher_never_publishes(self):
        self.ros.active = {'step_id': 's'}
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.ros.set_initial_pose(self.params(), False)
        self.ros.active = None
        self.ros.configuration.syncing = True
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.ros.set_initial_pose(self.params(), False)
        self.ros.configuration.syncing = False
        self.ros.initial_pose = None
        with self.assertRaisesRegex(Rejected, 'NOT_READY'):
            self.ros.set_initial_pose(self.params(), False)

    def test_save_as_start_unavailable_by_default_and_inside_read_only_binds(self):
        target = Path(self.temp.name).resolve() / 'start-pose.json'
        cases = ({}, {'HSMIBOT_START_POSE': 'relative/start.json'},
                 {'HSMIBOT_START_POSE': str(NAV_ROOT / 'config/start-pose.json')},
                 {'HSMIBOT_START_POSE': str(MAP_ROOT / 'start-pose.json')},
                 {'HSMIBOT_START_POSE': str(target.parent / 'missing-dir/start.json')})
        for env in cases:
            with self.subTest(env=env), patch.dict(os.environ, env, clear=False):
                if not env:
                    os.environ.pop('HSMIBOT_START_POSE', None)
                with self.assertRaisesRegex(Rejected, 'START_POSE_SAVE_UNAVAILABLE'):
                    self.ros.set_initial_pose(self.params(saveAsStart=True), True)
        Path(self.temp.name).chmod(0o500)
        try:
            with patch.dict(os.environ, {'HSMIBOT_START_POSE': str(target)}), \
                    self.assertRaisesRegex(Rejected, 'START_POSE_SAVE_UNAVAILABLE'):
                self.ros.set_initial_pose(self.params(saveAsStart=True), True)
        finally:
            Path(self.temp.name).chmod(0o700)
        self.ros.initial_pose.publish.assert_not_called()
        self.assertFalse(target.exists())

    def test_save_as_start_writes_a_valid_start_and_keeps_the_previous_file(self):
        from robot_agent.start_pose import configured_start, start_pose
        target = Path(self.temp.name).resolve() / 'start-pose.json'
        old = (NAV_ROOT / 'config/start-pose.json.example').read_bytes()
        target.write_bytes(old)
        with patch.dict(os.environ, {'HSMIBOT_START_POSE': str(target)}):
            status = self.ros.set_initial_pose(self.params(saveAsStart=True), True)
            self.assertEqual(status, 'INITIAL_POSE_PUBLISHED_START_SAVED')
            record = json.loads(target.read_text())
            self.assertEqual(record, dict(schema_version='1.0', map_name=self.local.map_path.name,
                                          endpoint_key='FE_INITIAL_POSE', x=self.free[0], y=self.free[1],
                                          yaw=math.pi / 2))
            self.assertEqual(start_pose(target, self.local.map_path, self.local.params)['x'], self.free[0])
            self.assertEqual((target.parent / 'start-pose.json.previous').read_bytes(), old)
            # LocalizationGuard reads the same START (CONFIGURED for the official map).
            self.assertEqual(configured_start(NAV_ROOT, MAP_ROOT)[0], 'START_POSE_CONFIGURED')
        self.assertEqual(sorted(p.name for p in target.parent.iterdir()),
                         ['start-pose.json', 'start-pose.json.previous'], 'no temporary file is left behind')
        self.assertEqual(self.ros.initial_pose.publish.call_count, 1)

    def test_a_failed_save_after_publishing_reports_it_and_keeps_start_unchanged(self):
        target = Path(self.temp.name).resolve() / 'start-pose.json'
        target.write_text('{"old": true}\n')
        with patch.dict(os.environ, {'HSMIBOT_START_POSE': str(target)}), \
                patch('robot_agent.start_pose.start_pose', side_effect=ValueError('invalid')):
            status = self.ros.set_initial_pose(self.params(saveAsStart=True), True)
        self.assertEqual(status, 'INITIAL_POSE_PUBLISHED_START_SAVE_FAILED')
        self.assertEqual(target.read_text(), '{"old": true}\n')
        self.assertEqual(self.ros.initial_pose.publish.call_count, 1)
        self.assertFalse([p for p in target.parent.iterdir() if p.name.endswith('.tmp')])

    def test_confirm_maps_guard_outcomes(self):
        self.localization.confirm_with_limits.return_value = 'LOCALIZATION_CONFIRMED'
        self.assertEqual(self.ros.confirm_localization(), 'LOCALIZATION_CONFIRMED')
        self.localization.confirm_with_limits.assert_called_with(0.30, 0.35)
        self.ros.nomotion.call_async.assert_not_called()
        self.localization.confirm_with_limits.return_value = 'LOCALIZATION_UNCERTAIN'
        with self.assertRaisesRegex(Rejected, 'LOCALIZATION_UNCERTAIN'):
            self.ros.confirm_localization()
        self.ros.nomotion.call_async.assert_called_once_with('nomotion')
        for code, expected in (('LOCALIZATION_EVIDENCE_MISSING', 'LOCALIZATION_EVIDENCE_MISSING'),
                               (Mock(), 'NOT_READY')):
            self.localization.confirm_with_limits.return_value = code
            with self.assertRaisesRegex(Rejected, expected):
                self.ros.confirm_localization()
        self.ros.localization = LocalizationState()  # no guard: nothing to confirm with
        with self.assertRaisesRegex(Rejected, 'NOT_READY'):
            self.ros.confirm_localization()

    def test_nomotion_burst_repeats_then_stops(self):
        self.ros.set_initial_pose(self.params(), False)
        for _ in range(20):
            self.ros._nomotion_tick()
        self.assertEqual(self.ros.nomotion.call_async.call_count, 10)

    def test_auto_localize_seeds_amcl_where_the_scan_fits(self):
        self.localization.scan_in_base.return_value = 'points'
        with patch('robot_mqtt_gateway.scan_match.localize',
                   return_value=(self.free[0], self.free[1], 0.5, 0.9, 0.3)) as localize, \
                patch('robot_mqtt_gateway.scan_match.MapField', return_value='field') as field:
            self.assertEqual(self.ros.auto_localize(), 'AUTO_LOCALIZE_PUBLISHED')
            self.assertEqual(self.ros.auto_localize(), 'AUTO_LOCALIZE_PUBLISHED')
        field.assert_called_once()  # built once per registered map
        localize.assert_called_with('field', 'points')
        message = self.ros.initial_pose.publish.call_args.args[0]
        self.assertEqual((message.pose.pose.position.x, message.pose.pose.position.y), self.free)
        self.assertAlmostEqual(message.pose.pose.orientation.z, math.sin(0.25))
        self.assertEqual(message.pose.covariance[0], 0.25)
        self.localization.reset.assert_called_with()
        self.ros.nomotion.call_async.assert_called_with('nomotion')
        self.ros.lease.publish.assert_not_called()
        self.adapter.move_to_point.assert_not_called()

    def test_auto_localize_refusals_never_publish(self):
        from robot_mqtt_gateway import scan_match
        self.localization.scan_in_base.return_value = None
        with self.assertRaisesRegex(Rejected, 'SCAN_UNAVAILABLE'):
            self.ros.auto_localize()
        self.localization.scan_in_base.return_value = 'points'
        cases = ((scan_match.NoMatch('x'), 'AUTO_LOCALIZE_NO_MATCH'), (scan_match.Ambiguous('x'), 'AUTO_LOCALIZE_AMBIGUOUS'),
                 (TimeoutError('x'), 'AUTO_LOCALIZE_TIMEOUT'), (ValueError('x'), 'NOT_READY'))
        with patch('robot_mqtt_gateway.scan_match.MapField', return_value='field'):
            for error, code in cases:
                with self.subTest(code=code), patch('robot_mqtt_gateway.scan_match.localize', side_effect=error), \
                        self.assertRaisesRegex(Rejected, code):
                    self.ros.auto_localize()
            with patch('robot_mqtt_gateway.scan_match.localize', return_value=(*self.blocked, 0.0, 0.9, 0.1)), \
                    self.assertRaisesRegex(Rejected, 'AUTO_LOCALIZE_NO_MATCH'):
                self.ros.auto_localize()
        self.ros.active = {'step_id': 's'}
        with self.assertRaisesRegex(Rejected, 'ROBOT_BUSY'):
            self.ros.auto_localize()
        self.ros.initial_pose.publish.assert_not_called()
        self.localization.reset.assert_not_called()


class GuardConfirmTests(unittest.TestCase):
    def guard(self, covariance, config='START_POSE_CONFIGURED', active=True, evidence=True):
        guard = LocalizationGuard.__new__(LocalizationGuard)
        guard.state = LocalizationState()
        guard.preparing_mission = None
        guard.last_pose = None if covariance is None else SimpleNamespace(pose=SimpleNamespace(covariance=covariance))
        def ready():
            guard.state.update(config, 'identity', active, evidence)
            return guard.state.ready()
        guard.ready = ready
        guard._reset = lambda message=None, drop_pose=False: (guard.state.verify(False),
                                                               setattr(guard, 'last_pose', None) if drop_pose else None)
        return guard

    @staticmethod
    def covariance(sxy, syaw):
        value = [0.0] * 36
        value[0] = value[7] = sxy ** 2
        value[35] = syaw ** 2
        return value

    def test_limits(self):
        self.assertTrue(covariance_within(self.covariance(0.30, 0.35), 0.30, 0.35))
        self.assertFalse(covariance_within(self.covariance(0.31, 0.1), 0.30, 0.35))
        self.assertFalse(covariance_within(self.covariance(0.1, 0.36), 0.30, 0.35))
        bad = self.covariance(0.1, 0.1)
        bad[7] = float('nan')
        for value in (bad, [0.0] * 35, None, [-1.0] * 36):
            self.assertFalse(covariance_within(value, 0.30, 0.35))

    def test_confirmed_only_with_live_evidence_and_tight_covariance(self):
        guard = self.guard(self.covariance(0.1, 0.1))
        self.assertEqual(guard.confirm_with_limits(0.30, 0.35), 'LOCALIZATION_CONFIRMED')
        self.assertTrue(guard.state.ready())

    def test_wide_covariance_is_uncertain_and_revokes_ready(self):
        guard = self.guard(self.covariance(0.1, 0.1))
        guard.confirm_with_limits(0.30, 0.35)
        guard.last_pose.pose.covariance = self.covariance(0.5, 0.1)
        self.assertEqual(guard.confirm_with_limits(0.30, 0.35), 'LOCALIZATION_UNCERTAIN')
        self.assertFalse(guard.state.ready())

    def test_missing_evidence(self):
        for guard in (self.guard(None), self.guard(self.covariance(0.1, 0.1), config='START_POSE_UNCONFIGURED'),
                      self.guard(self.covariance(0.1, 0.1), active=False),
                      self.guard(self.covariance(0.1, 0.1), evidence=False)):
            self.assertEqual(guard.confirm_with_limits(0.30, 0.35), 'LOCALIZATION_EVIDENCE_MISSING')
            self.assertFalse(guard.state.ready())

    def test_reset_drops_ready_and_the_old_pose(self):
        guard = self.guard(self.covariance(0.1, 0.1))
        guard.confirm_with_limits(0.30, 0.35)
        guard.reset()
        self.assertFalse(guard.state.ready())
        self.assertIsNone(guard.last_pose)
        state = LocalizationState()
        state.update('START_POSE_CONFIGURED', 'id', True, True)
        state.verify(True)
        state.reset()
        self.assertFalse(state.ready())


class GuardLifecyclePollTests(unittest.TestCase):
    """ROS-free coverage of the /amcl/get_state poll; hung futures must not brick AMCL_ACTIVE."""

    def setUp(self):
        self.now = 10.0
        self.published = []
        self.guard = LocalizationGuard.__new__(LocalizationGuard)
        self.guard.state = LocalizationState()
        self.guard.preparing_mission = None
        self.guard.config = 'START_POSE_CONFIGURED'
        self.guard.fingerprint = 'fp'
        self.guard.clock = lambda: self.now
        self.guard.lifecycle_checked = self.now
        self.guard.lifecycle_requested = self.now
        self.guard.active = True
        self.guard.pose_seen = False
        self.guard.pose_owner = None
        self.guard.last_pose = None
        self.guard.scan_stamp = None
        self.guard.last_scan = None
        self.guard.scan_received = float('-inf')
        self.guard.future = None
        self.guard.GetState = SimpleNamespace(Request=lambda: 'get_state')
        self.guard.client = Mock()
        self.guard.client.service_is_ready.return_value = True
        self.guard.string_type = lambda data: SimpleNamespace(data=data)
        self.guard.publisher = SimpleNamespace(publish=lambda msg: self.published.append(msg.data))
        self.guard.ready = Mock(return_value=False)
        self.guard._reset = Mock()

    def test_stuck_get_state_is_abandoned_and_repolled(self):
        stuck = Mock()
        stuck.done.return_value = False
        replacement = Mock()
        replacement.done.return_value = False
        self.guard.future = stuck
        self.guard.lifecycle_requested = self.now - 3.1  # past MAX_AGE
        self.guard.client.call_async.return_value = replacement

        self.guard._poll()

        self.assertFalse(self.guard.active)
        self.guard._reset.assert_called()
        self.guard.client.call_async.assert_called_once()
        self.assertIs(self.guard.future, replacement)
        self.assertEqual(self.guard.lifecycle_requested, self.now)
        replacement.add_done_callback.assert_called_once_with(self.guard._lifecycle)
        # Late answer from the abandoned request must not revive ACTIVE.
        checked = self.guard.lifecycle_checked
        self.guard.active = False
        self.guard._lifecycle(stuck)
        self.assertFalse(self.guard.active)
        self.assertEqual(self.guard.lifecycle_checked, checked)

    def test_timely_in_flight_get_state_is_not_replaced(self):
        pending = Mock()
        pending.done.return_value = False
        self.guard.future = pending
        self.guard.lifecycle_requested = self.now - 1.0

        self.guard._poll()

        self.guard.client.call_async.assert_not_called()
        self.assertTrue(self.guard.active)
        self.guard._reset.assert_not_called()
        self.assertIs(self.guard.future, pending)

    def test_current_future_callback_updates_active(self):
        future = Mock()
        future.result.return_value = SimpleNamespace(current_state=SimpleNamespace(id=3))
        self.guard.future = future
        self.guard.active = False
        self.guard.lifecycle_checked = 0.0

        self.guard._lifecycle(future)

        self.assertTrue(self.guard.active)
        self.assertEqual(self.guard.lifecycle_checked, self.now)
        self.guard._reset.assert_not_called()


class TelemetryLocalizationTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.state = TelemetryState(monotonic=lambda: self.now, localization_source=True)
        self.branch = next(b for b in SCHEMA['oneOf'] if b['properties']['type'].get('const') == 'TELEMETRY')

    def snapshot(self):
        value = self.state.snapshot('a' * 32, 1, 1800000000.0)
        self.assertIsNone(next(VALIDATOR.iter_errors(value), None))
        return value

    def test_no_source_omits_the_key_and_configured_source_without_status_is_null(self):
        self.assertNotIn('localization', TelemetryState(monotonic=lambda: self.now).snapshot('a' * 32, 1, 0.0))
        self.assertIsNone(self.snapshot()['localization'])

    def test_status_variants(self):
        for raw, expected in (
                ('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY', ('READY', 'CONFIGURED', 'ACTIVE')),
                ('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_UNVERIFIED', ('UNVERIFIED', 'CONFIGURED', 'ACTIVE')),
                ('START_POSE_UNCONFIGURED AMCL_INACTIVE LOCALIZATION_UNVERIFIED',
                 ('UNVERIFIED', 'UNCONFIGURED', 'INACTIVE')),
                ('START_POSE_INVALID AMCL_ACTIVE LOCALIZATION_UNVERIFIED', ('UNVERIFIED', 'INVALID', 'ACTIVE'))):
            self.state.on_localization_status(raw)
            self.now += 0.4
            value = self.snapshot()['localization']
            self.assertEqual((value['status'], value['startPose'], value['amcl']), expected)
            self.assertEqual(value['ageMs'], 400)
            self.assertIsNone(value['covariance'])
            self.now -= 0.4

    def test_invalid_status_clears_and_stale_status_is_null(self):
        self.state.on_localization_status('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY')
        self.now += 3.01
        self.assertIsNone(self.snapshot()['localization'])
        self.state.on_localization_status('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY')
        for raw in ('READY', 'START_POSE_CONFIGURED AMCL_ACTIVE', None, 'START_POSE_CONFIGURED AMCL_ON LOCALIZATION_READY'):
            self.state.on_localization_status(raw)
            self.assertIsNone(self.snapshot()['localization'])

    def test_covariance_from_amcl_pose(self):
        covariance = [0.0] * 36
        covariance[0], covariance[7], covariance[35] = 0.0441, 0.0324, 0.0144
        self.state.on_covariance(covariance)
        self.state.on_localization_status('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_UNVERIFIED')
        value = self.snapshot()['localization']
        self.assertEqual(value['covariance'], dict(x=0.21, y=0.18, yaw=0.12))
        for bad in ([float('inf')] * 36, [-1.0] * 36, [0.0] * 35, None, [True] * 36):
            self.state.on_covariance(bad)
            self.assertIsNone(self.snapshot()['localization']['covariance'])

    def test_config_default_and_null_disable(self):
        config = TelemetryConfig.load(ROOT / 'ops/mqtt/telemetry.json.example')
        self.assertEqual(config.localization_topic, '/full/localization_status')
        self.assertIsNone(replace(config, localization_topic=None).localization_topic)
        for bad in ('no-slash', 7):
            with self.assertRaisesRegex(Rejected, 'INVALID_ROS_TOPIC'):
                replace(config, localization_topic=bad)

    def test_existing_keys_are_unchanged(self):
        value = self.snapshot()
        self.assertLessEqual({'schemaVersion', 'type', 'robotId', 'bootId', 'sequence', 'sentAt', 'pose',
                              'batteryMillivolts', 'navigation'}, set(value))
        self.assertEqual(set(self.branch['required']), {'schemaVersion', 'type', 'robotId', 'bootId', 'sequence',
                                                        'sentAt', 'pose', 'batteryMillivolts', 'navigation'})


if __name__ == '__main__':
    unittest.main()
