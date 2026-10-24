"""C7 offline tests: injected clocks/transport, real durable state, no sockets/ROS."""

from datetime import datetime, timezone
import importlib.util
import io
import json
from pathlib import Path
import ssl
import subprocess
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

MODULE = Path(__file__).resolve().parents[1] / 'mock_robot.py'
spec = importlib.util.spec_from_file_location('c7_mock', MODULE)
c7 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(c7)


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.wall, self.mono = 1800000000.0, 100.0
        self.transport = Mock(connected=True, ready=True, epoch=1, gate=threading.RLock())
        self.transport.active.side_effect = lambda epoch: self.transport.ready and epoch == self.transport.epoch
        self.transport.publish.return_value = True
        self.transport.pop.return_value = None
        self.evidence = Mock()
        # Deliberately exceed JavaScript's exact integer range.
        self.ids = (9223372036854775807, 9007199254740993, 9007199254740995)
        self.session = c7.Session(self.ids, self.transport, self.evidence,
                                 clock=lambda: self.wall, monotonic=lambda: self.mono)
        self.command = dict(schemaVersion=1, type='COMMAND', robotId='hsmibot',
            commandId=self.ids[0], workflowRunId=self.ids[1], stepRunId=self.ids[2],
            stepType='CONDITION', action='WAIT', input={'duration_seconds': 1},
            expiresAt=datetime.fromtimestamp(self.wall + 30, timezone.utc).isoformat())
        self.ack = c7.message(self.command, 'RESULT_ACK', status='ACCEPTED')

    def advance(self, seconds):
        self.wall += seconds
        self.mono += seconds

    def receive(self, value=None, kind='COMMAND', **changes):
        args = dict(topic=self.session.topics[kind],
                    raw=c7.canonical(self.command if value is None else value).encode(),
                    qos=1, retained=False, epoch=self.transport.epoch)
        args.update(changes)
        self.session.receive(**args)

    def published(self, kind):
        return [json.loads(call.args[1]) for call in self.transport.publish.call_args_list
                if call.args[0] == self.session.topics[kind]]

    def complete_wait(self):
        self.receive()
        self.session.tick()
        self.advance(1)
        self.session.tick()

    def test_full_exchange_preserves_ids_and_waits_full_monotonic_second(self):
        self.receive()
        self.session.tick()
        self.assertEqual(self.published('COMMAND_ACK'), [c7.message(self.command, 'COMMAND_ACK', status='RECEIVED')])
        self.advance(0.999)
        self.session.tick()
        self.assertFalse(self.published('STEP_RESULT'))
        self.advance(0.0011)
        self.session.tick()
        expected = c7.message(self.command, 'STEP_RESULT', status='SUCCEEDED',
                              output={'duration_seconds': 1}, error=None)
        self.assertEqual(self.published('STEP_RESULT'), [expected])
        self.assertFalse(self.session.done)  # Broker publication is not acceptance.
        self.receive(self.ack, 'RESULT_ACK')
        self.assertEqual(self.session.outcome, 'GO_RESULT_ACK_ACCEPTED')
        self.assertEqual(self.session.executions, 1)

    def test_duplicate_commands_before_during_after_wait_never_execute_twice(self):
        for _ in range(3):
            self.receive()
        self.session.tick()
        started = self.session.wait_start
        self.advance(0.5)
        self.receive()
        self.session.tick()
        self.assertEqual(self.session.wait_start, started)
        self.advance(0.5)
        self.session.tick()
        original = self.published('STEP_RESULT')[0]
        for _ in range(3):
            self.receive(raw=json.dumps(self.command, indent=2).encode())
            self.session.tick()
        self.assertEqual(self.session.executions, 1)
        self.assertTrue(all(item == original for item in self.published('STEP_RESULT')))

    def test_invalid_commands_never_ack_execute_or_succeed(self):
        cases = [dict(schemaVersion=2), dict(schemaVersion=True), dict(robotId='other'),
            dict(commandId=0), dict(commandId='1'), dict(commandId=1.0), dict(commandId=True),
            dict(commandId=9223372036854775808), dict(workflowRunId=0), dict(stepRunId=-1),
            dict(stepType='ACTION'), dict(extra='unexpected'), dict(type='STEP_RESULT'),
            dict(input={'duration_seconds': 1, 'extra': 1})]
        cases += [dict(action=value) for value in ('NAVIGATE', 'MOVE', 'MOTOR', 'CAMERA', 'SENSE', 'WONDERECHO', 'wait')]
        cases += [dict(input={'duration_seconds': value}) for value in (True, 1.0, '1', 0, -1, 2)]
        cases += [dict(expiresAt=value) for value in (
            'bad', '2027-02-30T01:00:00Z', '2030-01-01T01:00:00+07:00',
            '2030-01-01T01:00:00', '2000-01-01T00:00:00Z')]
        for changes in cases:
            with self.subTest(changes=changes):
                self.receive({**self.command, **changes})
                self.session.tick()
                self.assertIsNone(self.session.command)
                self.assertEqual(self.session.executions, 0)
                self.transport.publish.assert_not_called()

    def test_rejects_malformed_lexical_and_oversize_payloads(self):
        for raw in (b'[]', b'{} {}', b'{"x":1,"x":1}', b'{"x":NaN}',
                    b'\xff', b'x'*4097, b'{', b'null'):
            self.receive(raw=raw)
            self.session.tick()
        self.transport.publish.assert_not_called()

    def test_qos_retain_topic_and_stale_epoch(self):
        for changes in (dict(qos=0), dict(qos=2), dict(retained=True),
                        dict(topic='hsmibot/v1/robots/hsmibot/step-results'), dict(epoch=0)):
            self.receive(**changes)
            self.session.tick()
        self.transport.publish.assert_not_called()

    def test_each_unexpected_id_is_rejected(self):
        for key in ('commandId', 'workflowRunId', 'stepRunId'):
            self.receive({**self.command, key: 123})
        self.assertIsNone(self.session.command)

    def test_insufficient_expiry_or_session_time(self):
        self.receive({**self.command, 'expiresAt': datetime.fromtimestamp(self.wall + 2, timezone.utc).isoformat()})
        self.assertIsNone(self.session.command)
        self.advance(58)
        self.receive({**self.command, 'expiresAt': datetime.fromtimestamp(self.wall + 20, timezone.utc).isoformat()})
        self.assertIsNone(self.session.command)

    def test_conflicting_duplicate_fingerprint_rejected(self):
        self.receive()
        self.session.tick()
        self.receive({**self.command, 'expiresAt': '2030-01-01T00:00:00Z'})
        self.assertEqual(self.session.command, self.command)
        self.assertEqual(self.session.executions, 1)
        self.evidence.emit.assert_any_call('REJECTED', reason='COMMAND_ID_CONFLICT')

    def test_result_retries_and_reconnect_use_identical_cached_result(self):
        self.complete_wait()
        original = self.published('STEP_RESULT')[0]
        self.transport.ready = False
        self.transport.publish.return_value = False
        self.advance(2)
        self.session.tick()
        self.transport.ready = True
        self.transport.epoch += 1
        self.transport.publish.return_value = True
        self.advance(2)
        self.session.tick()
        self.assertTrue(all(value == original for value in self.published('STEP_RESULT')))
        self.assertEqual(self.session.executions, 1)
        self.receive(self.ack, 'RESULT_ACK')
        self.assertEqual(self.session.outcome, 'GO_RESULT_ACK_ACCEPTED')

    def test_expired_duplicate_replays_without_new_wait(self):
        self.complete_wait()
        self.advance(31)
        self.receive()
        self.session.tick()
        self.assertEqual(self.session.executions, 1)
        self.assertGreaterEqual(len(self.published('STEP_RESULT')), 2)

    def test_premature_mismatched_malformed_retained_ack_cannot_complete(self):
        self.receive(self.ack, 'RESULT_ACK')
        self.complete_wait()
        for key, value in (('commandId', 2), ('workflowRunId', 3), ('stepRunId', 4),
                           ('robotId', 'other'), ('status', 'RECEIVED')):
            self.receive({**self.ack, key: value}, 'RESULT_ACK')
        self.receive(self.ack, 'RESULT_ACK', retained=True)
        self.assertFalse(self.session.done)

    def test_failed_receipt_publication_never_starts_wait(self):
        self.transport.publish.return_value = False
        self.receive()
        self.session.tick()
        self.advance(3)
        self.session.tick()
        self.assertEqual(self.session.executions, 0)
        self.assertIsNone(self.session.result)
        self.transport.publish.return_value = True
        self.session.tick()
        self.assertEqual(self.session.executions, 1)
        self.assertEqual(self.session.wait_start, self.mono)

    def test_expiry_during_interrupted_wait_cannot_manufacture_success(self):
        self.receive()
        self.session.tick()
        self.advance(31)
        self.session.tick()
        self.assertEqual(self.session.outcome, 'NO_GO_COMMAND_EXPIRED')
        self.assertFalse(self.published('STEP_RESULT'))

    def test_clock_drift_stops_execution(self):
        for delta in (-1, 1):
            with self.subTest(delta=delta):
                self.setUp()
                self.receive()
                self.wall += delta
                self.session.tick()
                self.assertEqual(self.session.outcome, 'NO_GO_CLOCK_DRIFT')
                self.assertEqual(self.session.executions, 0)

    def test_no_command_and_missing_result_ack_time_out(self):
        for accepted in (False, True):
            self.setUp()
            if accepted:
                self.complete_wait()
            self.advance(60)
            self.session.tick()
            self.assertEqual(self.session.outcome, 'NO_GO_TIMEOUT')
            count = self.transport.publish.call_count
            self.receive()
            self.session.tick()
            self.assertEqual(self.transport.publish.call_count, count)

    def test_flood_is_bounded(self):
        for _ in range(300):
            self.receive(raw=b'{}')
        self.assertEqual(self.session.outcome, 'NO_GO_MESSAGE_LIMIT')
        self.assertEqual(self.session.inbound, 257)

    def test_invalid_session_limits_and_ids(self):
        for ids, timeout in (((0, 2, 3), 60), ((True, 2, 3), 60), ((1, 2, 3), 121),
                             ((1, 2, 3), 4), ((1, 2, 3), 60.0)):
            with self.assertRaises(c7.Rejected):
                c7.Session(ids, self.transport, self.evidence, timeout)

    def test_runner_signal_and_exception_always_close_transport(self):
        self.assertEqual(c7.run(self.session, self.transport, lambda: True, sleep=lambda _: None), 1)
        self.assertEqual(self.session.outcome, 'NO_GO_INTERRUPTED')
        self.transport.close.assert_called_once()
        self.transport.reset_mock()
        self.transport.start.side_effect = OSError('offline failure')
        with self.assertRaises(OSError):
            c7.run(self.session, self.transport, lambda: False)
        self.transport.close.assert_called_once()

    def test_runner_processes_delivery_and_transport_ack_then_closes(self):
        self.transport.pop.side_effect = [
            (self.session.topics['COMMAND'], c7.canonical(self.command).encode(), 1, False, 7, 1),
            None,
            (self.session.topics['RESULT_ACK'], c7.canonical(self.ack).encode(), 1, False, 8, 1)]
        self.assertEqual(c7.run(self.session, self.transport, lambda: False, sleep=lambda _: self.advance(1)), 0)
        self.transport.ack.assert_any_call(7, 1, 1)
        self.transport.ack.assert_any_call(8, 1, 1)
        self.transport.close.assert_called_once()

    def test_durable_admission_and_result_precede_publication(self):
        calls = Mock()
        calls.attach_mock(self.evidence.emit, 'evidence')
        calls.attach_mock(self.transport.publish, 'publish')
        self.complete_wait()
        ordered = [('evidence', call.args[0]) if call[0] == 'evidence' else ('publish', json.loads(call.args[1])['type'])
                   for call in calls.mock_calls]
        self.assertLess(ordered.index(('evidence', 'COMMAND_ADMITTED')), ordered.index(('publish', 'COMMAND_ACK')))
        self.assertLess(ordered.index(('evidence', 'RESULT_CACHED')), ordered.index(('publish', 'STEP_RESULT')))


class ReadinessTests(unittest.TestCase):
    """Real C5 callbacks and durable C7 evidence; the Paho client is mocked."""

    def setUp(self):
        import paho.mqtt.client as mqtt
        self.temp = tempfile.TemporaryDirectory(prefix='c7-readiness-offline-')
        self.addCleanup(self.temp.cleanup)
        directory = Path(self.temp.name)
        password = directory / 'password'
        password.write_text('offline-only-client-secret\n')
        password.chmod(0o600)
        config = SimpleNamespace(broker_host=c7.HOST, broker_port=8883,
            ca_file=str(directory / 'ca.pem'), password_file=str(password),
            username='hsmibot-robot', client_id='hsmibot-c7-mock', topic_prefix=c7.PREFIX)
        self.client = Mock()
        self.client.subscribe.return_value = (mqtt.MQTT_ERR_SUCCESS, 42)
        api = SimpleNamespace(Client=Mock(return_value=self.client),
            CallbackAPIVersion=mqtt.CallbackAPIVersion, MQTTv5=mqtt.MQTTv5,
            MQTT_ERR_SUCCESS=mqtt.MQTT_ERR_SUCCESS)
        tls = ssl.create_default_context()
        with patch('ssl.create_default_context', return_value=tls):
            self.transport = c7.MqttTransport(config, mqtt=api)
        self.lines = []
        self.ids = (9223372036854775807, 9007199254740993, 9007199254740995)
        self.evidence = c7.Evidence(directory / 'state', self.ids, output=self.lines.append)
        self.addCleanup(self.evidence.close)
        self.now = 100.0
        self.session = c7.Session(self.ids, self.transport, self.evidence,
            clock=lambda: 1800000000 + self.now, monotonic=lambda: self.now)
        self.observed = []

    def connack(self, failure=False):
        self.transport.on_connect(self.client, None, None, SimpleNamespace(is_failure=failure), None)

    def suback(self, reasons=(1, 1), mid=42):
        self.transport.on_subscribe(self.client, None, mid,
                                    [SimpleNamespace(value=value) for value in reasons], None)

    def ready(self):
        return [json.loads(line) for line in self.lines if json.loads(line)['event'] == 'SUBSCRIPTIONS_READY']

    def drive(self, *steps):
        remaining = iter(steps)

        def stop():
            step = next(remaining, None)
            if step is None:
                return True
            step()
            return False

        def sleep(_seconds):
            self.observed.append(len(self.ready()))
            self.now += 0.02

        return c7.run(self.session, self.transport, stop, sleep=sleep)

    def test_no_readiness_before_authentication_or_with_incomplete_failed_wrong_suback(self):
        steps = [lambda: None, lambda: self.connack(failure=True), self.connack]
        for reasons, mid in (((1,), 42), ((1, 128), 42), ((128, 1), 42),
                             ((1, 0), 42), ((1, 1), 99)):
            steps.extend([self.connack, lambda reasons=reasons, mid=mid: self.suback(reasons, mid)])
        self.drive(*steps)
        self.assertFalse(self.ready())
        self.assertEqual(self.session.executions, 0)
        self.client.publish.assert_not_called()

    def test_ready_event_is_durable_nonsecret_exact_id_bound_and_once_per_epoch(self):
        self.drive(lambda: None, self.connack, self.suback, lambda: None, lambda: None)
        self.assertEqual(self.observed, [0, 0, 1, 1, 1])
        record, = self.ready()
        self.assertEqual({key: value for key, value in record.items() if key != 'at'},
            dict(event='SUBSCRIPTIONS_READY', broker=c7.HOST, port=8883, robotId='hsmibot',
                 commandId=self.ids[0], workflowRunId=self.ids[1], stepRunId=self.ids[2],
                 connection_epoch=1, qos=1, subscriptions=[
                     'hsmibot/v1/robots/hsmibot/commands', 'hsmibot/v1/robots/hsmibot/result-acks']))
        path = Path(self.temp.name) / 'state' / f'command-{self.ids[0]}.jsonl'
        durable = [json.loads(line) for line in path.read_text().splitlines()]
        self.assertIn(record, durable)
        datetime.fromisoformat(record['at'])
        self.assertNotIn('offline-only-client-secret', '\n'.join(self.lines))
        self.assertNotIn(str(Path(self.temp.name)), '\n'.join(self.lines))
        self.assertEqual(self.session.executions, 0)
        self.client.publish.assert_not_called()

    def test_reconnect_requires_new_auth_and_both_grants_before_new_ready_event(self):
        self.drive(self.connack, self.suback,
            lambda: self.transport.on_disconnect(self.client, None, None, None, None),
            self.connack, self.suback)
        self.assertEqual(self.observed, [0, 1, 1, 1, 2])
        self.assertEqual([item['connection_epoch'] for item in self.ready()], [1, 3])

    def test_ready_evidence_failure_closes_before_consuming_commands(self):
        self.connack()
        self.suback()
        with patch.object(self.evidence, 'emit', side_effect=OSError('offline disk failure')), \
                patch.object(self.transport, 'pop') as pop:
            with self.assertRaises(OSError):
                self.drive(lambda: None)
            pop.assert_not_called()
        self.client.disconnect.assert_called_once()
        self.client.loop_stop.assert_called_once()

    def test_ready_event_precedes_processing_buffered_command(self):
        self.connack()
        value = dict(schemaVersion=1, type='COMMAND', robotId='hsmibot',
            commandId=self.ids[0], workflowRunId=self.ids[1], stepRunId=self.ids[2],
            stepType='CONDITION', action='WAIT', input={'duration_seconds': 1},
            expiresAt=datetime.fromtimestamp(1800000000 + self.now + 30, timezone.utc).isoformat())
        self.transport.on_message(self.client, None, SimpleNamespace(
            topic=self.session.topics['COMMAND'], payload=c7.canonical(value).encode(),
            qos=1, retain=False, mid=7))
        self.client.publish.return_value = SimpleNamespace(rc=0)
        self.drive(lambda: None, self.suback)
        events = [json.loads(line)['event'] for line in self.lines]
        self.assertLess(events.index('SUBSCRIPTIONS_READY'), events.index('COMMAND_ADMITTED'))
        self.assertEqual(self.session.executions, 1)
        self.assertFalse(any('STEP_RESULT' in line for line in self.lines))


class StateAndEntrypointTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='c7-offline-')
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name) / 'state'

    def args(self, command_id='1'):
        return ['--command-id', command_id, '--workflow-run-id', '2', '--step-run-id', '3',
                '--ca-file', str(Path(self.temp.name) / 'ca.pem'),
                '--password-file', str(Path(self.temp.name) / 'password'),
                '--state-dir', str(self.directory), '--backend-ready']

    def test_main_wiring_claim_precedes_network_and_fixed_configuration(self):
        def factory(config):
            self.assertTrue((self.directory / 'command-1.jsonl').is_file())
            self.assertEqual((config.broker_host, config.broker_port, config.username, config.topic_prefix),
                             (c7.HOST, 8883, 'hsmibot-robot', 'hsmibot/v1'))
            return Mock()

        with patch.object(c7, 'MqttTransport', side_effect=factory), patch.object(c7, 'run', return_value=0) as run, patch('sys.stdout', new_callable=io.StringIO):
            self.assertEqual(c7.main(self.args()), 0)
            self.assertEqual(run.call_args.args[0].ids, (1, 2, 3))

    def test_main_start_failure_closes_and_cannot_retry_consumed_command(self):
        transport = Mock()
        transport.start.side_effect = OSError('secret exception must never be printed')
        with patch.object(c7, 'MqttTransport', return_value=transport) as factory, patch('sys.stdout', new_callable=io.StringIO) as output:
            self.assertEqual(c7.main(self.args()), 70)
            transport.close.assert_called_once()
            self.assertEqual(c7.main(self.args()), 2)
            factory.assert_called_once()
            self.assertNotIn('secret exception', output.getvalue())
            self.assertIn('COMMAND_ALREADY_CLAIMED', output.getvalue())

    def test_invalid_cli_id_cannot_touch_state_or_network(self):
        with patch.object(c7, 'Evidence') as evidence, patch.object(c7, 'MqttTransport') as factory, patch('sys.stdout', new_callable=io.StringIO):
            self.assertEqual(c7.main(self.args('0')), 2)
            evidence.assert_not_called()
            factory.assert_not_called()

    def test_durable_exclusive_marker_blocks_restart_same_command_id(self):
        evidence = c7.Evidence(self.directory, (1, 2, 3), output=lambda _: None)
        evidence.emit('COMMAND_ADMITTED', commandId=1)
        evidence.close()
        path = self.directory / 'command-1.jsonl'
        self.assertEqual(path.stat().st_mode & 0o777, 0o600)
        self.assertEqual(json.loads(path.read_text().splitlines()[0])['event'], 'SESSION_CLAIMED')
        with self.assertRaisesRegex(c7.Rejected, 'COMMAND_ALREADY_CLAIMED'):
            c7.Evidence(self.directory, (1, 22, 33), output=lambda _: None)
        evidence = c7.Evidence(self.directory, (2, 3, 4), output=lambda _: None)
        evidence.close()

    def test_directory_lock_blocks_concurrent_sessions_even_different_ids(self):
        evidence = c7.Evidence(self.directory, (1, 2, 3), output=lambda _: None)
        self.addCleanup(evidence.close)
        with self.assertRaisesRegex(c7.Rejected, 'C7_SESSION_ALREADY_RUNNING'):
            c7.Evidence(self.directory, (2, 3, 4), output=lambda _: None)

    def test_production_journal_populated_directory_not_touched(self):
        self.directory.mkdir(mode=0o700)
        journal = self.directory / 'journal.sqlite3'
        journal.write_bytes(b'unchanged fixture')
        with self.assertRaises(c7.Rejected):
            c7.Evidence(self.directory, (1, 2, 3))
        self.assertEqual(journal.read_bytes(), b'unchanged fixture')
        self.assertEqual(len(list(self.directory.iterdir())), 1)

    def test_git_directory_symlink_and_permissions_rejected(self):
        for directory in (c7.ROOT / 'c7-state', Path('relative')):
            with self.assertRaises(c7.Rejected):
                c7.Evidence(directory, (1, 2, 3))
        self.directory.mkdir(mode=0o755)
        with self.assertRaises(c7.Rejected):
            c7.Evidence(self.directory, (1, 2, 3))
        link = Path(self.temp.name) / 'link'
        link.symlink_to(self.directory)
        with self.assertRaises(c7.Rejected):
            c7.Evidence(link, (1, 2, 3))

    def test_state_fsync_failure_prevents_any_network_start(self):
        with patch.object(c7.os, 'fsync', side_effect=OSError('disk full')), patch.object(c7, 'MqttTransport') as factory:
            with self.assertRaises(OSError):
                c7.Evidence(self.directory, (1, 2, 3))
            factory.assert_not_called()

    def test_help_imports_no_ros_agent_hardware_or_socket(self):
        script = '''
import importlib.util, pathlib, socket, sys
from unittest.mock import patch
spec = importlib.util.spec_from_file_location('mock_robot', sys.argv[1])
module = importlib.util.module_from_spec(spec)
with patch.object(socket, 'socket', side_effect=AssertionError('socket forbidden')):
    spec.loader.exec_module(module)
    try:
        module.main(['--help'])
    except SystemExit as exc:
        assert exc.code == 0
assert not any(name.split('.')[0] in ('rclpy','robot_agent','serial','cv2','robot_gateway') for name in sys.modules)
assert not any(name in sys.modules for name in ('robot_mqtt_gateway.engine','robot_mqtt_gateway.journal','robot_mqtt_gateway.ros_bridge'))
'''
        result = subprocess.run([sys.executable, '-B', '-c', script, str(MODULE)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_backend_ready_is_required_before_state_or_network(self):
        with patch.object(c7, 'Evidence') as evidence, patch.object(c7, 'MqttTransport') as factory:
            with self.assertRaises(SystemExit), patch('sys.stderr'):
                c7.main(['--command-id', '1', '--workflow-run-id', '2', '--step-run-id', '3',
                         '--ca-file', '/tmp/ca', '--password-file', '/tmp/password'])
            evidence.assert_not_called()
            factory.assert_not_called()


if __name__ == '__main__':
    unittest.main()
