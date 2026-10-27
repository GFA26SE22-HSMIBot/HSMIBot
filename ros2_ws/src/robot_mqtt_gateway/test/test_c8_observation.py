"""Simulated ownership, pidfds and journal states; no runtime or subprocesses."""

import io
import json
import fcntl
import select
import sys
from types import SimpleNamespace
from unittest import mock

from helpers import GatewayCase, result_ack
from test_c8 import load_source
from robot_mqtt_gateway.observation import Snapshot, gateway_exited, inspect_ack, ready_snapshot
from robot_mqtt_gateway.protocol import Rejected


class ObservationTests(GatewayCase):
    def test_gateway_early_import_failure_retains_python_exception(self):
        from robot_mqtt_gateway.__main__ import main
        with mock.patch('robot_mqtt_gateway.__main__.Config.load', return_value=self.config), \
                mock.patch('robot_mqtt_gateway.__main__.Authority'), \
                mock.patch('robot_mqtt_gateway.__main__.run', side_effect=ModuleNotFoundError('missing ROS dependency')), \
                mock.patch('sys.stderr', new=io.StringIO()) as error:
            self.assertEqual(main(['--config', '/unused', '--run-wait-only-staging']), 70)
        self.assertIn('ModuleNotFoundError: missing ROS dependency', error.getvalue())
        self.assertIn('Traceback', error.getvalue())

    def acked(self):
        self.complete()
        self.receive(result_ack(self.cmd), kind='RESULT_ACK')
        self.journal.close()

    def test_durable_acked_inspection_is_read_only_and_does_not_recover_or_connect(self):
        self.acked()
        before = {p.name: p.read_bytes() for p in self.directory.iterdir()}
        with mock.patch('socket.socket', side_effect=AssertionError('network forbidden')), \
                mock.patch('robot_mqtt_gateway.journal.Journal', side_effect=AssertionError('writer forbidden')):
            row = inspect_ack(self.directory, self.config.namespace, [1, 2, 3])
        self.assertTrue(row['acked'])
        self.assertEqual(row['result_status'], 'SUCCEEDED')
        self.assertEqual(row['ros_step'], self.ros.requests[0]['step_id'])
        self.assertFalse(row['live_execution_verified'])
        self.assertEqual(before, {p.name: p.read_bytes() for p in self.directory.iterdir()})

    def test_running_writer_and_pending_wal_are_never_bypassed(self):
        self.complete()
        with self.assertRaises(BlockingIOError):
            inspect_ack(self.directory, self.config.namespace, [1, 2, 3])
        self.journal.close()
        wal = self.directory / 'journal.sqlite3-wal'
        wal.write_bytes(b'pending')
        wal.chmod(0o600)
        with self.assertRaisesRegex(ValueError, 'WAL_PRESENT'):
            inspect_ack(self.directory, self.config.namespace, [1, 2, 3])
        self.assertEqual(wal.read_bytes(), b'pending')

    def test_missing_namespace_scope_and_result_conflicts_fail_closed(self):
        self.acked()
        for namespace, ids in (('wrong', [1, 2, 3]), (self.config.namespace, [1, 9, 3]),
                               (self.config.namespace, [8, 9, 10])):
            with self.subTest(namespace=namespace, ids=ids), self.assertRaises(ValueError):
                inspect_ack(self.directory, namespace, ids)
        import sqlite3
        db = sqlite3.connect(self.directory / 'journal.sqlite3')
        result = json.loads(db.execute('SELECT result FROM commands').fetchone()[0])
        result['commandId'] = 9
        with db:
            db.execute('UPDATE commands SET result=?', (json.dumps(result),))
        db.close()
        with self.assertRaisesRegex(ValueError, 'RESULT_CONFLICT'):
            inspect_ack(self.directory, self.config.namespace, [1, 2, 3])

    def test_all_non_acked_states_remain_unconfirmed(self):
        self.complete()
        for state in ('RECEIVED', 'IN_FLIGHT', 'RESULT', 'REVIEW', 'UNCONFIRMED'):
            self.journal.mark(1, state)
            # Use the writer's own connection for fixtures, then release ownership.
            self.journal.close()
            with self.subTest(state=state):
                row = inspect_ack(self.directory, self.config.namespace, [1, 2, 3])
                self.assertFalse(row['acked'])
                self.assertEqual(row['state'], state)
            from robot_mqtt_gateway.journal import Journal
            self.journal = Journal(self.config)
        self.journal.close()

    def snapshot(self):
        directory = self.directory / 'observation'
        with mock.patch('robot_mqtt_gateway.observation.process_start', return_value='456'), \
                mock.patch('robot_mqtt_gateway.observation.os.getpid', return_value=123):
            snapshot = Snapshot(directory)
        snapshot.write(lifecycle='running', expected_command_ids=[1, 2, 3],
                       mqtt_connected=True, ros_wait_graph_ready=True,
                       authority_valid=True, clock_consistent=True)
        proc = self.directory / 'proc'
        process = proc / '123'
        process.mkdir(parents=True)
        (process / 'stat').write_text('123 (python) S ' + ' '.join(['0'] * 18 + ['456']))
        (process / 'cmdline').write_bytes(b'python3\0-B\0-m\0robot_mqtt_gateway\0')
        return snapshot, proc

    def test_ready_snapshot_binds_freshness_process_scope_and_instance(self):
        snapshot, proc = self.snapshot()
        with mock.patch('robot_mqtt_gateway.observation.os.pidfd_open', return_value=99), \
                mock.patch('robot_mqtt_gateway.observation.os.close'), \
                mock.patch('robot_mqtt_gateway.observation.select.poll') as poll:
            poll.return_value.poll.return_value = []
            row = ready_snapshot(snapshot.directory, [1, 2, 3], proc=proc)
            self.assertEqual(row['start'], '456')
            path = snapshot.directory / 'status.json'
            for changes in (dict(observed_monotonic=-10), dict(observed_monotonic=float('nan')),
                            dict(pid=124), dict(start='789'), dict(lifecycle='stopping'),
                            dict(mqtt_connected=False), dict(ros_wait_graph_ready=False),
                            dict(authority_valid=False), dict(clock_consistent=False),
                            dict(expected_command_ids=[True, 2, 3])):
                path.write_text(json.dumps(dict(row, **changes)))
                with self.subTest(changes=changes), self.assertRaises((ValueError, OSError, Rejected)):
                    ready_snapshot(snapshot.directory, [1, 2, 3], proc=proc)
            path.write_text(json.dumps(row))
            with self.assertRaisesRegex(ValueError, 'OWNER_OR_SCOPE'):
                ready_snapshot(snapshot.directory, [1, 2, 3], instance='different', proc=proc)
            poll.return_value.poll.return_value = [(99, select.POLLIN)]
            with self.assertRaisesRegex(ValueError, 'PROCESS_EXITED'):
                ready_snapshot(snapshot.directory, [1, 2, 3], proc=proc)

    def test_snapshot_directory_conflict_and_symlinks_block_startup(self):
        snapshot, _ = self.snapshot()
        with self.assertRaises(FileExistsError):
            Snapshot(snapshot.directory)
        link = self.directory / 'link'
        link.symlink_to(snapshot.directory, target_is_directory=True)
        with self.assertRaises(ValueError):
            Snapshot(link)

    def test_missing_or_unsafe_journal_does_not_create_state(self):
        self.journal.close()
        directory = self.directory / 'missing'
        with self.assertRaises(OSError):
            inspect_ack(directory, self.config.namespace, [1, 2, 3])
        self.assertFalse(directory.exists())
        (self.directory / 'journal.sqlite3').chmod(0o644)
        with self.assertRaises(ValueError):
            inspect_ack(self.directory, self.config.namespace, [1, 2, 3])

    def test_owned_exit_observation_waits_for_same_pidfd_without_signaling(self):
        owner = load_source('c8_exit_fixture', 'ops/mqtt/c8_agent_owner.py')
        with mock.patch.object(owner, 'identity', return_value=(123, '456')), \
                mock.patch.object(owner.os, 'pidfd_open', return_value=99), \
                mock.patch.object(owner.os, 'close') as close, \
                mock.patch.object(owner.signal, 'pidfd_send_signal') as send, \
                mock.patch.object(owner.select, 'poll') as poll, \
                mock.patch('sys.stdout', new=io.StringIO()) as output:
            poll.return_value.poll.return_value = [(99, select.POLLIN)]
            self.assertEqual(owner.main(['observe', '--timeout', '1']), 0)
            events = [json.loads(line) for line in output.getvalue().splitlines()]
            self.assertEqual(events[-1]['event'], 'OWNED_WAIT_AGENT_EXIT_CONFIRMED')
            self.assertIsNone(events[-1]['exit_code'])
            send.assert_not_called()
            close.assert_called_once_with(99)

    def test_owner_change_missing_pidfd_poll_error_and_timeout_never_prove_exit(self):
        owner = load_source('c8_uncertain_fixture', 'ops/mqtt/c8_agent_owner.py')
        with mock.patch.object(owner, 'identity', return_value=(123, '456')) as identity, \
                mock.patch.object(owner.os, 'pidfd_open', return_value=99), \
                mock.patch.object(owner.os, 'close'), \
                mock.patch.object(owner.signal, 'pidfd_send_signal') as send, \
                mock.patch.object(owner.select, 'poll') as poll, \
                mock.patch('sys.stdout', new=io.StringIO()) as output, \
                mock.patch('sys.stderr', new=io.StringIO()):
            self.assertEqual(owner.main(['down', '--pid', '123', '--start', 'old']), 2)
            send.assert_not_called()
            identity.side_effect = [(123, '456'), (123, '789')]
            self.assertEqual(owner.main(['observe']), 2)
            identity.side_effect = None
            poll.return_value.poll.return_value = [(99, select.POLLERR)]
            self.assertEqual(owner.main(['observe']), 2)
            poll.return_value.poll.return_value = []
            with mock.patch.object(owner.time, 'monotonic', side_effect=[0, 1, 1]):
                self.assertEqual(owner.main(['observe', '--timeout', '0.5']), 2)
            self.assertNotIn('EXIT_CONFIRMED', output.getvalue())

    def test_agent_owner_record_requires_a_held_lock(self):
        owner = load_source('c8_held_lock_fixture', 'ops/mqtt/c8_agent_owner.py')
        lock = self.directory / 'owner.lock'
        lock.write_text(json.dumps(dict(pid=123, start='456')))
        lock.chmod(0o600)
        with mock.patch.object(owner, 'LOCK', lock):
            with self.assertRaisesRegex(ValueError, 'LOCK_NOT_HELD'):
                owner.identity()
        for raw in ('{"pid":123,"pid":456,"start":"789"}',
                    '{"pid":true,"start":"456"}', '{"pid":123,"start":456}',
                    '{"pid":123,"start":"456","other":1}'):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                owner.owner_record(raw)

    def test_held_agent_lock_with_matching_live_process_and_zombie_rejection(self):
        owner = load_source('c8_live_lock_fixture', 'ops/mqtt/c8_agent_owner.py')
        _, proc = self.snapshot()
        (proc / '123' / 'cmdline').write_bytes(b'python3\0-c\0from robot_agent.wait_only_test_node import main; main()')
        lock = self.directory / 'owner.lock'
        lock.write_text(json.dumps(dict(pid=123, start='456')))
        lock.chmod(0o600)
        with lock.open() as holder:
            fcntl.flock(holder, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.assertEqual(owner.identity(lock, proc), (123, '456'))
            process_stat = proc / '123' / 'stat'
            process_stat.write_text(process_stat.read_text().replace(') S ', ') Z '))
            with self.assertRaises(ValueError):
                owner.identity(lock, proc)

    def test_gateway_stop_request_does_not_replace_exact_container_exit_metadata(self):
        container_id = 'a' * 64
        started = '2026-10-26T01:00:00.123456789Z'
        row = dict(id=container_id, name='/hsmibot-c8-mqtt-gateway', started_at=started,
                   finished_at='2026-10-26T01:01:00Z', running=False, status='exited', pid=0,
                   exit_code=0, restart_count=0, oom_killed=False, error='')
        self.assertEqual(gateway_exited(row, container_id, started)['event'], 'OWNED_GATEWAY_EXIT_CONFIRMED')
        for changes in (dict(id='b' * 64), dict(started_at='2026-10-26T02:00:00Z'),
                        dict(status='running'), dict(running=True), dict(pid=123), dict(exit_code=137),
                        dict(restart_count=1), dict(oom_killed=True), dict(error='failure'),
                        dict(finished_at='0001-01-01T00:00:00Z'), dict(exit_code=False)):
            with self.subTest(changes=changes), self.assertRaises((ValueError, Rejected)):
                gateway_exited(dict(row, **changes), container_id, started)

    def test_cli_acked_failure_and_unknown_state_are_nonzero(self):
        cli = load_source('c8_observe_cli_fixture', 'ops/mqtt/c8_observe.py')
        self.complete()
        self.journal.close()
        args = ['acked', '--directory', str(self.directory), '--namespace', self.config.namespace,
                '--ids', '1', '2', '3']
        with mock.patch('sys.stdout', new=io.StringIO()):
            self.assertEqual(cli.main(args), 2)
            with mock.patch.object(cli, 'inspect_ack', return_value=dict(acked=True, result_status='FAILED')):
                self.assertEqual(cli.main(args), 2)

    def test_gateway_snapshot_lifecycle_and_cleanup_preserve_original_failure(self):
        fixture = load_source('c8_observation_ros_fixture',
                              'ros2_ws/src/robot_agent/test/test_isolated_wait_agent.py')
        with fixture.fake_ros_agent() as (_, ros):
            from robot_mqtt_gateway.__main__ import run
            journal, transport, engine, node, bridge = (mock.Mock() for _ in range(5))
            transport.ready, transport.epoch = True, 1
            engine.diagnostics = {}
            engine.clock_consistent.return_value = True
            bridge.ready.return_value = True
            directory = self.directory / 'runtime-observation'
            def fail_after_report(_, timeout_sec):
                self.assertEqual(timeout_sec, 0.1)
                node.create_timer.call_args_list[1].args[1]()
                row = json.loads((directory / 'status.json').read_text())
                self.assertEqual(row['lifecycle'], 'running')
                self.assertTrue(row['authority_valid'])
                self.assertTrue(row['ros_wait_graph_ready'])
                raise ValueError('original execution failure')
            ros.spin_once.side_effect = fail_after_report
            def fail_cleanup():
                self.assertIn('ValueError: original execution failure', error.getvalue())
                raise RuntimeError('cleanup also failed')
            engine.close.side_effect = fail_cleanup
            fake_transport = SimpleNamespace(MqttTransport=mock.Mock(return_value=transport))
            with mock.patch.dict(sys.modules, {'robot_mqtt_gateway.mqtt_transport': fake_transport}), \
                    mock.patch('rclpy.node.Node', return_value=node), \
                    mock.patch('robot_mqtt_gateway.journal.Journal', return_value=journal), \
                    mock.patch('robot_mqtt_gateway.engine.Engine', return_value=engine), \
                    mock.patch('robot_mqtt_gateway.ros_bridge.RosBridge', return_value=bridge), \
                    mock.patch('sys.stdout', new=io.StringIO()), \
                    mock.patch('sys.stderr', new=io.StringIO()) as error:
                with self.assertRaisesRegex(ValueError, 'original execution failure'):
                    run(self.config, self.authority, directory)
            transport.close.assert_called_once()
            node.destroy_node.assert_called_once()
            ros.shutdown.assert_called_once()
            journal.close.assert_called_once()
            self.assertIn('CLEANUP_FAILED', error.getvalue())
            self.assertEqual(json.loads((directory / 'status.json').read_text())['lifecycle'], 'stopping')
