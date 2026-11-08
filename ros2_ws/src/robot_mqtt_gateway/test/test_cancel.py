"""Backend CANCEL offline tests: no ROS runtime, sockets or devices."""

from dataclasses import replace
from datetime import datetime, timezone
from decimal import Decimal
import json
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from helpers import GatewayCase, ROOT, command, result_ack

for relative in ('robot_agent',):
    sys.path.insert(0, str(ROOT / 'ros2_ws/src' / relative))

from robot_agent.full_navigation import NavigationExecution
from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.full_ros import FullRos
from robot_mqtt_gateway.full_transport import FullMqttTransport
from robot_mqtt_gateway.mqtt_transport import MqttTransport
from robot_mqtt_gateway.protocol import Rejected, canonical

CANCELED = full_protocol.CANCELED_BY_BACKEND


def cancel_of(value, **changes):
    result = {key: value[key] for key in ('schemaVersion', 'robotId', 'commandId', 'missionId', 'missionStepId')}
    result.update(type='CANCEL', **changes)
    return result


class CancelProtocolTests(unittest.TestCase):
    def setUp(self):
        from helpers import Clock
        self.cancel = cancel_of(command(Clock()))

    def test_exact_identity_accepted(self):
        self.assertEqual(full_protocol.validate_cancel(dict(self.cancel)), self.cancel)

    def test_extra_missing_and_wrong_fields_rejected(self):
        for value in (dict(self.cancel, reason='x'), {k: v for k, v in self.cancel.items() if k != 'missionStepId'},
                      dict(self.cancel, type='COMMAND'), dict(self.cancel, robotId='other'),
                      dict(self.cancel, schemaVersion=1), dict(self.cancel, schemaVersion=True), None, []):
            with self.subTest(value=value), self.assertRaises(Rejected):
                full_protocol.validate_cancel(value)

    def test_ids_must_be_positive_json_integers(self):
        for key in ('commandId', 'missionId', 'missionStepId'):
            for bad in (True, '1', 1.0, 0, -1, 2 ** 63):
                with self.subTest(key=key, bad=bad), self.assertRaises(Rejected):
                    full_protocol.validate_cancel(dict(self.cancel, **{key: bad}))

    def test_extension_topics_share_the_robot_namespace(self):
        value = full_protocol.topics('hsmibot/v2')
        self.assertEqual(value['CANCEL'], 'hsmibot/v2/robots/hsmibot/cancels')
        self.assertEqual(value['TELEMETRY'], 'hsmibot/v2/robots/hsmibot/telemetry')
        self.assertEqual(value['CONFIG_SYNC'], 'hsmibot/v2/robots/hsmibot/config-sync/requests')
        self.assertEqual(value['COMMAND'], 'hsmibot/v2/robots/hsmibot/commands')


class CancelEngineTests(GatewayCase):
    def setUp(self):
        super().setUp()
        self.config = replace(self.config, profile='full_navigation')
        self.ros.faulted, self.ros.idle_now = False, True
        self.ros.stops, self.ros.cancels, self.ros.leases, self.ros.result = [], [], [], None
        def stop(step=None, fault=False):
            self.ros.stops.append((step, fault))
            self.ros.faulted |= fault
        self.ros.stop = stop
        self.ros.cancel = lambda step: self.ros.cancels.append((step, self.journal.get(1)['state']))
        self.ros.idle = lambda: self.ros.idle_now
        self.ros.renew = lambda *args: self.ros.leases.append(args)
        self.ros.poll = lambda: self.ros.result
        self.engine = FullEngine(self.config, self.journal, self.transport, self.ros, self.authority,
            clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        self.cmd = command(self.clock, stepType='NAVIGATE', action='MOVE_TO_POINT',
                           input=dict(x=1.0, y=2.0, yaw=0.0, timeout_seconds=10))
        self.topics = full_protocol.topics(self.config.topic_prefix)

    def receive_cancel(self, value=None, **changes):
        args = dict(topic=self.topics['CANCEL'], raw=canonical(value or cancel_of(self.cmd)),
                    qos=1, retained=False, epoch=self.transport.epoch)
        args.update(changes)
        return self.engine.receive(**args)

    def result(self):
        return json.loads(self.journal.get(1)['result'])

    def test_inflight_cancel_revokes_motion_before_durable_failed_result(self):
        self.dispatch()
        self.receive_cancel()
        # The lease was revoked while the row was still IN_FLIGHT, i.e. before the result commit.
        self.assertEqual(self.ros.cancels, [(self.ros.requests[0]['step_id'], 'IN_FLIGHT')])
        self.assertEqual(self.result()['status'], 'FAILED')
        self.assertEqual(self.result()['error'], CANCELED)
        self.assertIsNone(self.result()['output'])
        self.assertFalse(self.ros.stops, 'a Backend cancel must not latch the hard fault path')
        leases = len(self.ros.leases)
        self.receive()
        self.engine.tick()
        self.assertEqual(len(self.ros.leases), leases, 'a duplicate COMMAND cannot renew a canceled goal')
        self.assertEqual(len(self.ros.requests), 1)
        self.assertEqual(self.published('STEP_RESULT')[-1]['error'], CANCELED)

    def test_cancel_before_command_prevents_any_later_dispatch(self):
        self.receive_cancel()
        self.assertIsNone(self.journal.get(1))
        self.receive()
        self.engine.tick()
        self.assertFalse(self.ros.requests)
        self.assertEqual(self.published('COMMAND_ACK')[-1]['status'], 'RECEIVED')
        self.assertEqual(self.result()['error'], CANCELED)

    def test_cancel_after_success_keeps_the_immutable_result(self):
        self.dispatch()
        self.engine.ros_result(canonical(dict(workflow_id=self.ros.requests[0]['workflow_id'],
            step_id=self.ros.requests[0]['step_id'], status='SUCCEEDED',
            output={'action': 'MOVE_TO_POINT'}, error=None)))
        before = self.journal.get(1)['result']
        self.receive_cancel()
        self.assertEqual(self.journal.get(1)['result'], before)
        self.assertFalse(self.ros.cancels)
        self.receive(result_ack(self.cmd), kind='RESULT_ACK')
        self.assertEqual(self.journal.get(1)['state'], 'ACKED')

    def test_duplicate_cancel_is_idempotent_and_conflicting_owner_rejected(self):
        self.dispatch()
        self.receive_cancel()
        result = self.journal.get(1)['result']
        self.receive_cancel()
        self.assertEqual(self.journal.get(1)['result'], result)
        self.assertEqual(len(self.ros.cancels), 1)
        with self.assertRaises(Rejected):
            self.receive_cancel(cancel_of(self.cmd, missionStepId=99))

    def test_tombstone_owner_conflict_rejected_before_command(self):
        self.receive_cancel()
        with self.assertRaises(Rejected):
            self.receive_cancel(cancel_of(self.cmd, missionId=77))

    def test_retained_or_qos0_cancel_rejected_without_tombstone(self):
        for changes in (dict(retained=True), dict(qos=0)):
            with self.subTest(changes=changes), self.assertRaises(Rejected):
                self.receive_cancel(**changes)
        self.assertFalse(self.journal.canceled(1))

    def test_cancel_is_accepted_without_execution_authority_or_current_epoch(self):
        self.dispatch()
        self.authority.permits = lambda: False
        self.receive_cancel(epoch=self.transport.epoch + 5)
        self.assertTrue(self.journal.canceled(1))

    def test_cancel_survives_restart_as_durable_tombstone(self):
        self.receive_cancel()
        self.reopen()
        self.assertTrue(self.journal.canceled(1))

    def test_next_command_waits_until_canceled_worker_exits(self):
        self.dispatch()
        self.receive_cancel()
        self.ros.idle_now = False
        second = dict(self.cmd, commandId=2, missionStepId=4)
        self.receive(second)
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)
        self.assertEqual(self.journal.get(2)['state'], 'RECEIVED')
        self.ros.idle_now = True
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 2)


class CleanStopTests(unittest.TestCase):
    def execution(self, confirmed):
        entered, release = threading.Event(), threading.Event()
        def move(**_kwargs):
            entered.set()
            release.wait(2)
            return SimpleNamespace(success=False)
        def cancel(timeout):
            release.set()
            return SimpleNamespace(success=confirmed)
        execution = NavigationExecution(SimpleNamespace(move_to_point=move, cancel_current_goal=cancel, close=Mock()))
        execution.start({})
        self.assertTrue(entered.wait(1))
        return execution

    def settle(self, execution):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            done, _result = execution.poll()
            if done:
                return
            time.sleep(0.01)
        self.fail('execution did not settle')

    def test_confirmed_cancel_leaves_owner_usable(self):
        execution = self.execution(confirmed=True)
        self.assertFalse(execution.idle())
        execution.stop_cleanly()
        self.settle(execution)
        self.assertFalse(execution.faulted)
        self.assertTrue(execution.idle())
        execution.adapter.move_to_point = lambda **_kwargs: SimpleNamespace(success=True)
        execution.start({})
        execution.thread.join(1)
        self.assertEqual(execution.poll()[0], True)

    def test_unconfirmed_cancel_latches_fault(self):
        execution = self.execution(confirmed=False)
        execution.stop_cleanly()
        self.settle(execution)
        self.assertTrue(execution.faulted)
        with self.assertRaises(RuntimeError):
            execution.start({})

    def test_hard_cancel_after_clean_stop_still_latches(self):
        execution = self.execution(confirmed=True)
        execution.stop_cleanly()
        execution.cancel()
        self.settle(execution)
        self.assertTrue(execution.faulted)


class FullRosCancelTests(unittest.TestCase):
    def test_lease_zeroed_before_nav2_cancel_and_other_steps_ignored(self):
        order = []
        node = Mock()
        node.create_publisher.return_value.publish.side_effect = lambda msg: order.append(('lease', msg.data))
        ros = FullRos(node, SimpleNamespace, Mock(), localization=Mock(), configuration=SimpleNamespace(gate=threading.RLock(), syncing=False, world_model=object(), navigation_permitted=lambda _: True))
        ros.execution = Mock()
        ros.execution.stop_cleanly.side_effect = lambda: order.append(('nav2', None))
        ros.active = dict(step_id='owned')
        ros.cancel('other')
        self.assertEqual(order, [])
        ros.cancel('owned')
        self.assertEqual(order, [('lease', '{}'), ('nav2', None)])
        self.assertIsNone(ros.active)


class SubscriptionTests(unittest.TestCase):
    def test_only_full_profile_subscribes_to_cancels(self):
        self.assertEqual(MqttTransport.SUBSCRIPTIONS, ('COMMAND', 'RESULT_ACK'))
        self.assertEqual(FullMqttTransport.SUBSCRIPTIONS,
                         ('COMMAND', 'RESULT_ACK', 'CANCEL', 'TELEOP', 'CONFIG_SYNC'))

    def test_cancel_delivery_needs_no_message_expiry_property(self):
        transport = FullMqttTransport.__new__(FullMqttTransport)
        transport.topics = full_protocol.topics('hsmibot/v2')
        msg = SimpleNamespace(topic=transport.topics['CANCEL'], properties=None)
        self.assertTrue(transport.delivery_permitted(msg))

    def test_suback_requires_every_full_subscription(self):
        transport = FullMqttTransport.__new__(FullMqttTransport)
        transport.gate, transport.sub_mid, transport.ready = threading.RLock(), 7, False
        client = Mock()
        granted = [SimpleNamespace(value=1)] * 2
        transport.on_subscribe(client, None, 7, granted, None)
        self.assertFalse(transport.ready)
        client.disconnect.assert_called_once()
        transport.on_subscribe(client, None, 7, granted + [SimpleNamespace(value=1)] * 3, None)
        self.assertTrue(transport.ready)


class TeleopTimeTests(unittest.TestCase):
    def message(self, sent, expires):
        def stamp(seconds):
            return datetime.fromtimestamp(seconds, timezone.utc).isoformat().replace('+00:00', 'Z')
        return dict(schemaVersion=2, type='TELEOP', robotId='hsmibot', sessionId='web-one', sequence=1,
                    sentAt=stamp(sent), expiresAt=stamp(expires),
                    linear={'x': 0.1, 'y': 0.0, 'z': 0.0}, angular={'x': 0.0, 'y': 0.0, 'z': 0.0})

    def test_350ms_window_is_accepted_and_half_second_remains_valid(self):
        now = 1_700_000_000
        self.assertEqual(full_protocol.validate_teleop(self.message(now, now + 0.35), now)['linear']['x'], 0.1)
        code, window_ok, sent_ok, fresh = full_protocol.teleop_time_code(
            Decimal('10'), Decimal('10.5'), Decimal('10.1'))
        self.assertIsNone(code)
        self.assertTrue(window_ok and sent_ok and fresh)

    def test_timestamp_rejections_keep_separate_codes(self):
        now = 1_700_000_000
        cases = (
            (now, now + 1, 'INVALID_TELEOP_VALIDITY_WINDOW'),
            (now + 0.05, now + 0.40, 'TELEOP_CLOCK_SKEW'),
            (now - 0.35, now, 'EXPIRED_TELEOP'),
        )
        for sent, expires, code in cases:
            with self.subTest(code=code):
                with self.assertRaisesRegex(Rejected, '^%s$' % code):
                    full_protocol.validate_teleop(self.message(sent, expires), now)


if __name__ == '__main__':
    unittest.main()
