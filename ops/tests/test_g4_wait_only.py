"""Offline G4 contract: actual journal, bridge callback and WAIT Agent, fake ROS."""

import asyncio
from concurrent.futures import Future, ThreadPoolExecutor
import contextlib
from dataclasses import replace
import importlib
import json
import io
from pathlib import Path
import sys
import signal
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest import mock

import test_g1_connect_only as g1
from test_gateway_deployment import ROOT, config_module, load_launcher
from test_isolated_wait_agent import fake_ros_agent, payload as isolated_payload
from test_staging_backend import staging, wire

with mock.patch.object(sys, 'path', [str(ROOT / 'ops/container'), *sys.path]):
    import gateway_g4_policy as policy
    import gateway_g4_runtime as runtime


def payload(**kwargs):
    return isolated_payload(**dict({'workflow_id': 'workflow-run:501', 'step_id': 'step-run:701'}, **kwargs))


class G4PolicyTests(unittest.TestCase):
    write_files = g1.G1PolicyTests.write_files
    check = g1.G1PolicyTests.check

    def setUp(self):
        g1.G1PolicyTests.setUp(self)
        self.mapping = load_launcher()._gateway_mapping(
            (ROOT / 'ops/config/g4-wait-1s-gateway.yaml.example').read_text())
        self.mapping.update(realtime_token_file=str(self.token), realtime_ca_file=str(self.ca))
        self.auth = json.loads((ROOT / 'ops/config/g4-wait-1s-authorization.json.example').read_text())
        self.auth.update(run_id='offline-g4', workflow_id='workflow-run:501', step_id='step-run:701',
                         expires_at=wire.utc_timestamp(1500))
        self.environment['ROS_DOMAIN_ID'] = '200'
        self.args[6], self.args[8] = '/var/lib/robot-gateway-g4', '/var/lib/robot-gateway-g4-media'

    @contextlib.contextmanager
    def validation(self):
        with g1.G1PolicyTests.validation(self) as prior, \
                mock.patch.object(staging, 'check_g4_runtime') as artifact, \
                mock.patch.object(staging, 'bounded_run', return_value=0) as run:
            yield prior, artifact, run

    def test_valid_g4_verify_checks_artifact_and_never_starts(self):
        self.check()
        config_module().Config(**self.mapping)
        with self.validation() as ((sb, g1_run), artifact, run):
            self.assertEqual(staging.main(self.args), 0)
            artifact.assert_called_once_with()
            sb.assert_not_called()
            g1_run.assert_not_called()
            run.assert_not_called()

    def test_run_seals_authorization_and_exact_config_for_g4_only(self):
        with self.validation() as ((sb, g1_run), _, run):
            self.args[0] = '--run'
            self.assertEqual(staging.main(self.args), 0)
            run.assert_called_once_with(self.guard, self.mapping, 1500,
                g4_bundle=dict(config=self.mapping, authorization=self.auth, config_text=self.raw.decode()))
            sb.assert_not_called()
            g1_run.assert_not_called()

    def test_missing_or_unsafe_agent_scope_and_execution_authorization_rejected(self):
        self.check()
        for key, value in (('authorize_agent', False), ('authorize_commands', False),
                ('max_executions', 0), ('max_executions', 2), ('max_executions', True),
                ('workflow_id', ''), ('step_id', 'two words'), ('dds_isolation_reviewed', False)):
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                staging.validate_policy(self.mapping, dict(self.auth, **{key: value}), self.raw,
                                        self.environment, 1000, wire.epoch)
        for key in staging.G4_AUTH_FIELDS:
            changed = self.auth.copy()
            del changed[key]
            with self.subTest(missing=key), self.assertRaises(ValueError):
                staging.validate_policy(self.mapping, changed, self.raw, self.environment, 1000, wire.epoch)

    def test_only_positive_backend_runtime_id_prefixes_are_accepted(self):
        self.check()
        for key, value in (('workflow_id', '1'), ('step_id', '1'),
                ('workflow_id', 'workflow-1'), ('step_id', 'wait-1'),
                ('workflow_id', 'workflow-run:0'), ('step_id', 'step-run:01'),
                ('workflow_id', 'workflow-run:-1'), ('step_id', 'step-run:9223372036854775808'),
                ('workflow_id', 'workflow-run:501;echo'), ('step_id', 'step-run:701\n')):
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                staging.validate_policy(self.mapping, dict(self.auth, **{key: value}), self.raw,
                                        self.environment, 1000, wire.epoch)

    def test_g1_state_wrong_mount_features_endpoint_and_command_flags_rejected(self):
        original = self.mapping.copy()
        for key, value in (('commands_enabled', False), ('upload_enabled', True),
                ('map_telemetry_enabled', True), ('catalog_sync_enabled', True),
                ('state_dir', staging.G1_STATE), ('realtime_url', 'ws://invalid'),
                ('realtime_work_queue', 5)):
            self.mapping = dict(original, **{key: value})
            with self.subTest(key=key), self.validation(), self.assertRaises(ValueError):
                staging.main(self.args)
        self.mapping = original
        with self.validation():
            self.args[6] = '/var/lib/robot-gateway-g1'
            with self.assertRaises(ValueError):
                staging.main(self.args)

    def test_real_invalid_tls_token_and_auth_expiry_rejected(self):
        self.ca.write_text('invalid CA')
        with self.validation(), self.assertRaises(staging.ssl.SSLError):
            staging.main(self.args)
        self.check()
        for expiry in (999, 1060, 1901):
            with self.subTest(expiry=expiry), self.assertRaises(ValueError):
                staging.validate_policy(self.mapping, dict(self.auth, expires_at=wire.utc_timestamp(expiry)),
                                        self.raw, self.environment, 1000, wire.epoch)
        self.token.chmod(0o644)
        with self.validation(), self.assertRaises(g1.UploadError):
            staging.main(self.args)

    def test_shared_supervisor_passes_sealed_bundle_to_only_g4_child(self):
        bundle = dict(config=self.mapping, authorization=self.auth, config_text='offline')
        child = mock.Mock(pid=12345)
        child.wait.return_value = 0
        child.poll.return_value = 0
        def spawn(args, **kwargs):
            fd, = kwargs['pass_fds']
            self.assertEqual(args[1:3], ['/opt/robot-gateway/staging/gateway_g4_runtime.py', '--bundle'])
            self.assertEqual(json.loads(staging.os.read(fd, 262144)), bundle)
            with self.assertRaises(PermissionError):
                staging.os.write(fd, b'overwrite')
            return child
        with mock.patch.object(staging.subprocess, 'Popen', side_effect=spawn), \
                mock.patch.object(staging.time, 'time', return_value=1000), \
                mock.patch.object(staging.signal, 'signal'), mock.patch.object(staging.os, 'killpg') as kill:
            self.assertEqual(staging.bounded_run(self.guard, self.mapping, 1500, g4_bundle=bundle), 0)
            kill.assert_not_called()

    def test_missing_g4_artifact_fails_before_any_spawn(self):
        with self.validation() as (_, artifact, run):
            artifact.side_effect = ValueError('G4 artifact missing')
            self.args[0] = '--run'
            with self.assertRaises(ValueError):
                staging.main(self.args)
            run.assert_not_called()

    def test_g4_expiry_and_forced_group_shutdown_use_shared_hard_bounds(self):
        child = mock.Mock(pid=12345)
        expired = staging.subprocess.TimeoutExpired('offline', 1)
        child.wait.side_effect = [expired, expired, -9]
        child.poll.return_value = None
        with mock.patch.object(staging.subprocess, 'Popen', return_value=child), \
                mock.patch.object(staging.time, 'time', return_value=1000), \
                mock.patch.object(staging.time, 'monotonic', side_effect=[50, 50, 550]), \
                mock.patch.object(staging.signal, 'signal'), \
                mock.patch.object(staging.os, 'killpg') as kill, \
                contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(staging.bounded_run(self.guard, self.mapping, 1500, g4_bundle={}), 124)
            self.assertIn('G4_AUTHORIZATION_EXPIRED', out.getvalue())
        self.assertEqual(child.wait.call_args_list,
                         [mock.call(timeout=1), mock.call(timeout=10), mock.call(timeout=5)])
        self.assertEqual(kill.call_args_list,
                         [mock.call(12345, signal.SIGINT), mock.call(12345, signal.SIGKILL)])


class G4ContractTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.now, self.mono = 1000, 10
        self.auth = dict(profile='G4_WAIT_1S_ONLY', run_id='g4-fixture',
                         workflow_id='workflow-run:501', step_id='step-run:701', expires_at=wire.utc_timestamp(1500))
        self.config = config_module().Config(realtime_enabled=True, commands_enabled=True,
            realtime_url=staging.G1_URL, realtime_token_file='/offline/token', min_free_bytes=0,
            state_dir=str(Path(self.temp.name) / 'state'))
        self.ready = policy.AgentReadiness(self.auth, clock=lambda: self.now, monotonic=lambda: self.mono)
        self.store = policy.G4Store(self.config, self.auth, self.ready, clock=lambda: self.now)
        self.addCleanup(self.store.close)

    def message(self, ident='dispatch-1', session='session-1', kind='step.dispatch', body=None):
        return wire.validate(wire.envelope(self.config, kind,
            body if body is not None else payload(), message_id=ident, session_id=session,
            timestamp=wire.utc_timestamp(1000), expires_at=wire.utc_timestamp(1005),
            correlation_id='dispatch-1' if kind == 'step.cancel' else None))

    def test_every_non_wait_operation_bad_duration_extra_field_or_wrong_scope_rejected(self):
        self.ready.confirm(True)
        bodies = [payload(type=kind, action=action) for kind, actions in wire.ALLOWLIST.items()
                  for action in actions if (kind, action) != ('CONDITION', 'WAIT')]
        bodies += [payload(params=dict(duration_seconds=value)) for value in
                   (None, True, False, 0, -1, 2, 1.0, '1', [], {})]
        bodies += [payload(action='wait'), payload(type='condition'), payload(workflow_id='other'),
                   payload(step_id='other'), payload(params={'duration_seconds': 1, 'motor': True}),
                   payload(params={'duration_seconds': 1, 'reason': 'FORWARD'})]
        for index, body in enumerate(bodies):
            with self.subTest(body=body):
                row, fresh = self.store.receive(self.message(ident='invalid-' + str(index), body=body))
                self.assertTrue(fresh)
                self.assertEqual(row['state'], 'REJECTED')
                self.assertIsNone(self.store.begin_publish(row['id'], 'session-1'))
        self.assertEqual(self.store.db.execute('SELECT count(*) FROM executions').fetchone()[0], 0)
        cancel = self.message(kind='step.cancel', body={'workflow_id': 'workflow-run:501', 'step_id': 'step-run:701'})
        row, _ = self.store.receive(cancel)
        self.assertEqual(row['error'], 'G4_CANCEL_FORBIDDEN')

    def test_no_explicit_readiness_or_stale_readiness_blocks_admission_and_publication(self):
        row, _ = self.store.receive(self.message('before-ready'))
        self.assertEqual(row['error'], 'G4_AGENT_NOT_READY')
        self.ready.confirm(True)
        row, _ = self.store.receive(self.message('authorized'))
        self.assertEqual(row['state'], 'RECEIVED')
        self.mono += 1.1
        self.assertIsNone(self.store.begin_publish('authorized', 'session-1'))
        self.assertEqual(self.store.get_command('authorized')['state'], 'NOT_PUBLISHED')

    def test_readiness_expiry_uses_both_wall_and_monotonic_time(self):
        self.ready.confirm(True)
        self.assertTrue(self.ready.ready())
        self.now = 1501
        self.assertFalse(self.ready.ready())
        self.now = 900  # Backwards wall clock cannot extend the initial deadline.
        self.mono = self.ready.deadline
        self.ready.confirm(True)
        self.assertFalse(self.ready.ready())

    def test_readiness_loss_after_durable_intent_blocks_final_ros_publication(self):
        self.ready.confirm(True)
        self.store.receive(self.message())
        future = Future()
        future.set_result(self.store.begin_publish('dispatch-1', 'session-1'))
        self.ready.confirm(False)
        with fake_ros_agent():
            bridge_module = importlib.import_module('robot_gateway.ros_bridge')
            bridge = bridge_module.RealtimeBridge.__new__(bridge_module.RealtimeBridge)
            bridge.session = policy.G4Session(self.config, self.store, None, None,
                threading.Event(), clock=lambda: self.now)
            bridge.session.ready = bridge.session.allow_steps = True
            bridge.session.session_id = 'session-1'
            bridge.next_zone_write = float('inf')
            bridge.pending = ('dispatch-1', future)
            bridge.journal = SimpleNamespace(submit=g1.immediate)
            bridge.store, bridge.node, bridge.fault = self.store, mock.Mock(), threading.Event()
            bridge.step_publisher, bridge.cancel_publisher = mock.Mock(), mock.Mock()
            bridge.tick()
            bridge.step_publisher.publish.assert_not_called()
            bridge.cancel_publisher.publish.assert_not_called()
            self.assertEqual(self.store.get_command('dispatch-1')['state'], 'DELIVERY_UNCERTAIN')

    def test_real_bridge_to_existing_agent_executes_one_wait_and_preserves_result_contract(self):
        self.ready.confirm(True)
        message = self.message()
        row, _ = self.store.receive(message)
        self.assertEqual(row['state'], 'RECEIVED')
        with fake_ros_agent() as (_, ros):
            agent = runtime.agent_type()(self.store)
            handler = agent._dispatcher._registry.get('CONDITION')
            handler._sleep = mock.Mock()
            bridge_module = importlib.import_module('robot_gateway.ros_bridge')
            bridge = bridge_module.RealtimeBridge.__new__(bridge_module.RealtimeBridge)
            bridge.session = policy.G4Session(self.config, self.store, None, None,
                threading.Event(), clock=lambda: self.now)
            bridge.session.ready = bridge.session.allow_steps = True
            bridge.session.session_id = 'session-1'
            bridge.next_zone_write = float('inf')
            future = Future()
            future.set_result(self.store.begin_publish('dispatch-1', 'session-1'))
            bridge.pending = ('dispatch-1', future)
            bridge.journal = SimpleNamespace(submit=g1.immediate)
            bridge.store, bridge.node, bridge.fault = self.store, mock.Mock(), threading.Event()
            bridge.step_publisher = SimpleNamespace(publish=mock.Mock(side_effect=agent._request_callback))
            bridge.cancel_publisher = mock.Mock()
            bridge.tick()
            bridge.step_publisher.publish.assert_called_once()
            bridge.cancel_publisher.publish.assert_not_called()
            self.assertEqual(len(agent._worker.pending), 1)
            agent._worker.run_next()
            handler._sleep.assert_called_once_with(1)
            result = agent.publications['/robot_agent/step_result'][-1]
            self.assertEqual(result, dict(workflow_id='workflow-run:501', step_id='step-run:701', status='SUCCEEDED',
                error=None, output=dict(action='WAIT', duration_seconds=1, reason='USER_INSPECTION')))
            event_id = self.store.ingest_ros('step.result', json.dumps(result))
            outbox = self.store.db.execute('SELECT * FROM outbox WHERE id=?', (event_id,)).fetchone()
            self.assertEqual(outbox['correlation'], 'dispatch-1')
            self.assertEqual(self.store.get_command('dispatch-1')['state'], 'RESULT_OBSERVED')
            # Duplicate backend ID is only an ACK decision; new ID cannot re-arm.
            self.assertFalse(self.store.receive(message)[1])
            self.assertEqual(self.store.receive(self.message('second-id'))[0]['state'], 'REJECTED')
            agent._request_callback(SimpleNamespace(data=json.dumps(payload())))
            self.assertEqual(agent._worker.pending, [])
            handler._sleep.assert_called_once()
            self.assertFalse(bridge.session.permits('step.dispatch'))
            self.assertFalse(bridge.session.permits('step.cancel'))
            ros.init.assert_not_called()
            agent.close()

    def test_reconnect_restart_and_not_published_never_reset_single_admission(self):
        self.ready.confirm(True)
        self.store.receive(self.message())
        self.store.disconnect('session-1')
        self.assertEqual(self.store.get_command('dispatch-1')['state'], 'NOT_PUBLISHED')
        row, _ = self.store.receive(self.message('second-id', session='session-2'))
        self.assertEqual(row['error'], 'G4_SINGLE_EXECUTION_CONSUMED')
        self.store.close()
        reopened = policy.G4Store(self.config, self.auth, self.ready, clock=lambda: self.now)
        try:
            self.assertTrue(self.ready.used.is_set())
            self.assertEqual(reopened.receive(self.message('third-id'))[0]['state'], 'REJECTED')
            self.assertIsNone(reopened.begin_publish('dispatch-1', 'session-2'))
        finally:
            reopened.close()

    def test_concurrent_connections_can_admit_only_one_command(self):
        self.ready.confirm(True)
        other = policy.G4Store(self.config, self.auth, self.ready, clock=lambda: self.now)
        barrier = threading.Barrier(2)
        def receive(store, ident):
            barrier.wait(timeout=2)
            return store.receive(self.message(ident))[0]['state']
        try:
            with ThreadPoolExecutor(max_workers=2) as pool:
                futures = [pool.submit(receive, store, ident) for store, ident in
                           ((self.store, 'first'), (other, 'second'))]
                self.assertEqual(sorted(f.result(timeout=3) for f in futures), ['RECEIVED', 'REJECTED'])
        finally:
            other.close()

    def test_real_session_reconnect_rejects_second_wait_without_reenqueue_or_rearming(self):
        token = Path(self.temp.name) / 'token'
        token.write_text('offline-g4-token')
        token.chmod(0o600)
        cfg = replace(self.config, realtime_token_file=str(token),
                      realtime_backoff_base=0.001, realtime_backoff_cap=0.001)
        self.ready.confirm(True)
        enqueued, heartbeats = [], []
        session = policy.G4Session(cfg, self.store, SimpleNamespace(submit=g1.immediate),
            lambda ident: enqueued.append(ident) or True, threading.Event(),
            clock=lambda: self.now, rng=lambda low, high: high)
        owner = self
        class Peer:
            def __init__(self, number):
                self.number, self.acks = number, 0
                self.session_id = 'session-' + str(number)
                self.pending = asyncio.Queue()
            async def send(self, raw):
                msg = wire.loads(raw)
                kind = msg['type']
                if kind == 'gateway.hello':
                    kind = 'connection.established'
                    body = dict(protocol_version=1, resume_required=True,
                        authenticated_robot_id=cfg.robot_id, heartbeat_interval_seconds=10,
                        presence_timeout_seconds=40, token_expires_at=wire.utc_timestamp(2000))
                elif kind == 'session.resume':
                    kind = 'resume.accepted'
                    body = dict(stream_id=owner.store.stream_id, backend_committed_through_seq=0,
                                replay_from_seq=1, allow_new_steps=True)
                elif kind == 'robot.heartbeat':
                    heartbeats.append(msg['payload']['commands_ready'])
                    for command_kind, body in (('step.dispatch', payload()),
                            ('step.cancel', dict(workflow_id='workflow-run:501', step_id='step-run:701'))):
                        self.pending.put_nowait(wire.canonical(owner.message(
                            ident=command_kind + '-' + str(self.number), session=self.session_id,
                            kind=command_kind, body=body)))
                    return
                else:
                    if kind == 'ack':
                        self.acks += 1
                    return
                self.pending.put_nowait(wire.canonical(wire.envelope(cfg, kind, body,
                    session_id=self.session_id, correlation_id=msg['message_id'])))
            async def recv(self):
                if self.acks == 2:
                    if self.number == 2:
                        session.stop_requested.set()
                    raise g1.TransportError('OFFLINE_DISCONNECT')
                return await self.pending.get()
        class Transport:
            attempts = 0
            @contextlib.asynccontextmanager
            async def connect(self, *args):
                self.attempts += 1
                yield Peer(self.attempts)
        session.transport = Transport()
        async def trial():
            await asyncio.wait_for(session.run(), timeout=3)
        asyncio.run(trial())
        self.assertEqual(session.connections, 2)
        self.assertEqual(enqueued, ['step.dispatch-1'])
        self.assertEqual(heartbeats, [True, False])
        self.assertEqual(self.store.get_command('step.dispatch-1')['state'], 'NOT_PUBLISHED')
        self.assertEqual(self.store.get_command('step.dispatch-2')['error'], 'G4_SINGLE_EXECUTION_CONSUMED')
        self.assertTrue(self.ready.used.is_set())

    def test_agent_claim_before_execution_is_durable_and_cannot_be_retried_after_crash(self):
        self.ready.confirm(True)
        self.assertEqual(self.store.claim_agent_execution(payload()), 'G4_NO_GATEWAY_PUBLICATION_INTENT')
        self.store.receive(self.message())
        self.store.begin_publish('dispatch-1', 'session-1')
        self.assertEqual(self.store.claim_agent_execution(payload(params={'duration_seconds': 1})),
                         'G4_AGENT_PAYLOAD_MISMATCH')
        self.assertIsNone(self.store.claim_agent_execution(payload()))
        self.store.close()  # Crash after claim, before actual Agent submit.
        reopened = policy.G4Store(self.config, self.auth, self.ready, clock=lambda: self.now)
        try:
            self.assertEqual(reopened.claim_agent_execution(payload()), 'G4_AGENT_EXECUTION_CONSUMED')
        finally:
            reopened.close()

    def test_new_authorization_cannot_adopt_old_g4_or_non_g4_state(self):
        self.store.close()
        with self.assertRaisesRegex(policy.RealtimeError, 'G4_STATE_AUTHORIZATION_MISMATCH'):
            policy.G4Store(self.config, dict(self.auth, run_id='different'), self.ready)
        other_config = replace(self.config, state_dir=str(Path(self.temp.name) / 'non-g4'))
        from robot_gateway.realtime_store import RealtimeStore
        original = RealtimeStore(other_config, clock=lambda: self.now)
        original.receive(self.message())
        original.close()
        with self.assertRaisesRegex(policy.RealtimeError, 'G4_EXISTING_NON_G4_STATE'):
            policy.G4Store(other_config, self.auth, self.ready)

    def test_exact_local_agent_graph_and_handler_required(self):
        with fake_ros_agent():
            agent = runtime.agent_type()(self.store)
            publisher = lambda: SimpleNamespace(get_subscription_count=lambda: 1)
            subscription = lambda: SimpleNamespace(get_publisher_count=lambda: 1)
            agent._request_subscription = subscription()
            agent._cancel_subscription = subscription()
            agent._result_publisher = publisher()
            agent._cancel_result_publisher = publisher()
            gateway = SimpleNamespace(realtime_failure=False,
                realtime=SimpleNamespace(step_publisher=publisher(), cancel_publisher=publisher()),
                subscription=subscription(),
                get_node_names=lambda: ['robot_agent_wait_only_test', 'robot_gateway'])
            self.assertTrue(runtime.graph_ready(agent, gateway))
            for count in (0, 2):
                gateway.realtime.step_publisher.get_subscription_count = lambda: count
                self.assertFalse(runtime.graph_ready(agent, gateway))
            gateway.realtime.step_publisher = publisher()
            gateway.get_node_names = lambda: ['robot_agent_wait_only_test', 'robot_gateway', 'unexpected']
            self.assertFalse(runtime.graph_ready(agent, gateway))
            agent.close()

    def test_g1_config_still_disables_commands_even_with_g4_store_and_session(self):
        disabled = replace(self.config, commands_enabled=False, state_dir=str(Path(self.temp.name) / 'disabled'))
        self.ready.confirm(True)
        store = policy.G4Store(disabled, self.auth, self.ready, clock=lambda: self.now)
        try:
            self.assertEqual(store.receive(self.message())[0]['error'], 'COMMANDS_DISABLED')
            session = policy.G4Session(disabled, store, None, None, threading.Event())
            session.ready = session.allow_steps = True
            self.assertFalse(session.permits('step.dispatch'))
        finally:
            store.close()

    def test_ordinary_gateway_store_retains_command_allowlist_without_g4_policy(self):
        from robot_gateway.realtime_store import RealtimeStore
        cfg = replace(self.config, state_dir=str(Path(self.temp.name) / 'ordinary'))
        store = RealtimeStore(cfg, clock=lambda: self.now)
        try:
            row, _ = store.receive(self.message(body=payload(type='NAVIGATE', action='MOVE_TO_POINT')))
            self.assertEqual(row['state'], 'RECEIVED')
            self.assertIsNone(store.db.execute("SELECT 1 FROM meta WHERE key='g4_binding'").fetchone())
        finally:
            store.close()


class G4ArtifactTests(unittest.TestCase):
    def test_separate_recipe_reuses_real_gateway_and_minimal_existing_agent(self):
        text = (ROOT / 'docker/robot-gateway-g4-staging.Dockerfile').read_text()
        self.assertIn('FROM ${GATEWAY_PRODUCTION_IMAGE}', text)
        self.assertIn('--packages-select robot_gateway', text)
        self.assertIn('wait_only_test_node.py', text)
        self.assertNotIn('\nENTRYPOINT ', text)
        self.assertNotIn('pip install', text)
        self.assertNotIn('apt-get', text)
        copies = '\n'.join(line for line in text.splitlines() if line.startswith('COPY '))
        for name in ('agent_node.py', '/adapters/', 'nav2', 'motor', 'sensor'):
            self.assertNotIn(name, copies)

    def test_runtime_rejects_arbitrary_arguments_and_wrong_profile_before_ros(self):
        for args in ([], ['--config', '/tmp/config'], ['--bundle', '/tmp/bundle'],
                     ['--bundle', '/proc/self/fd/../../../tmp/bundle'],
                     ['--bundle', '/proc/self/fd/3', '--ros-args']):
            with self.assertRaises(ValueError):
                runtime.main(args)
        with mock.patch.dict(sys.modules, {'gateway_staging': staging}), self.assertRaises(ValueError):
            runtime.run_bundle(dict(config={}, authorization={'profile': 'G1_CONNECT_ONLY'}, config_text=''))


if __name__ == '__main__':
    unittest.main()
