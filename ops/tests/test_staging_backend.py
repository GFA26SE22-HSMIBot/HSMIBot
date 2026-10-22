"""Offline SB-02C: real schema/session methods, fake peers, no sockets or DBs."""

import ast
import asyncio
from concurrent.futures import Future
import contextlib
import copy
import hashlib
import importlib
import importlib.util
import io
import json
import os
from pathlib import Path
import stat
import sys
import tempfile
from types import SimpleNamespace, ModuleType
import unittest
from unittest import mock

from test_gateway_deployment import ROOT, LAUNCHER, config_module, load_launcher

with mock.patch.object(sys, 'path', [str(ROOT / 'ros2_ws/src/robot_gateway'), *sys.path]):
    from robot_ops import mock_backend as backend
    from robot_gateway import realtime_protocol as wire
    from robot_gateway import realtime_session as session_module

spec = importlib.util.spec_from_file_location('staging_policy_under_test',
                                             ROOT / 'ops/container/gateway_staging.py')
staging = importlib.util.module_from_spec(spec)
spec.loader.exec_module(staging)


def config_data():
    return dict(profile='SB02C_WAIT_ONLY', staging_authorized=True, robot_id='fixture-robot',
        run_id='offline-fixture', listen_host='127.0.0.1', wss_url='wss://fixture.invalid:9443/staging',
        token_file='/private/token', cert_file='/private/cert.pem', key_file='/private/key.pem',
        evidence_file='/private/evidence/new.jsonl', expires_at=wire.utc_timestamp(2000),
        timeout_seconds=30)


class Journal:
    def __init__(self):
        self.records = []

    def append(self, kind, value):
        self.records.append((kind, copy.deepcopy(value)))


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.config = backend.configuration(config_data(), 1000)
        self.journal = Journal()
        self.trial = backend.WaitTrial(self.config, self.journal, clock=lambda: 1000)

    def packet(self, kind, payload, **kwargs):
        kwargs.setdefault('session_id', self.trial.session)
        return wire.envelope(self.config, kind, payload, **kwargs)

    def receive(self, message):
        return self.trial.receive(wire.canonical(message))

    def hello(self):
        return self.packet('gateway.hello', dict(auth_method='bearer_header',
            supported_protocol_versions=[1], boot_id='fixture-boot', outbox_stream_id='fixture-stream',
            capabilities=['step', 'cancel', 'current_zone']), session_id=None)

    def resume(self, **changes):
        return self.packet('session.resume', dict(stream_id='fixture-stream', last_backend_acked_seq=0,
            highest_created_seq=0, unresolved_commands=[], **changes))

    def heartbeat(self, **changes):
        payload = dict(gateway_state='ONLINE', commands_ready=True, agent_readiness='UNKNOWN',
                       outbox_pending=0, media_upload_enabled=False, storage_fault=False)
        payload.update(changes)
        return self.packet('robot.heartbeat', payload)

    def ready(self):
        self.receive(self.hello())
        self.receive(self.resume())
        return self.receive(self.heartbeat())[-1]

    def command_ack(self):
        ident = self.trial.command['message_id']
        return self.packet('ack', dict(acked_message_id=ident, stage='PERSISTED',
                           command_state='RECEIVED'), correlation_id=ident)

    def result(self, seq=1):
        return self.packet('step.result', dict(workflow_id=self.config.workflow_id,
            step_id=self.config.step_id, status='SUCCEEDED', error=None,
            output=dict(action='WAIT', duration_seconds=1, reason='USER_INSPECTION')),
            stream_id=self.trial.stream, seq=seq, correlation_id=self.trial.command['message_id'])

    def test_valid_wait_result_and_later_drained_heartbeat_required(self):
        command = self.ready()
        backend.validate_wait_command(command, self.config, 1000)
        self.assertEqual(command['expires_at'], wire.utc_timestamp(1005))
        self.receive(self.command_ack())
        self.assertFalse(self.trial.passed)
        result = self.result()
        ack = self.receive(result)[0]
        self.assertEqual(ack['correlation_id'], result['message_id'])
        self.assertEqual(ack['payload'], dict(acked_message_id=result['message_id'],
            stream_id='fixture-stream', seq=1, stage='PERSISTED'))
        self.assertEqual(self.journal.records[-1], ('persisted_receipt', result))
        self.assertFalse(self.trial.passed)
        self.receive(self.heartbeat(outbox_pending=1))
        self.assertFalse(self.trial.passed)
        self.receive(self.heartbeat())
        self.assertTrue(self.trial.passed)
        report = self.trial.evidence('WAIT_RESULT_AND_OUTBOX_DRAINED')
        self.assertEqual(report['status'], 'PASS')
        self.assertFalse(report['production_backend_e2e'])

    def test_hello_and_resume_correlations_use_actual_contract(self):
        hello = self.hello()
        reply = self.receive(hello)[0]
        self.assertEqual(reply['correlation_id'], hello['message_id'])
        self.assertEqual(reply['payload']['authenticated_robot_id'], self.config.robot_id)
        resume = self.resume()
        reply = self.receive(resume)[0]
        self.assertEqual(reply['correlation_id'], resume['message_id'])
        self.assertEqual(reply['payload']['replay_from_seq'], 1)

    def test_nonempty_or_unresolved_stream_refused_before_dispatch(self):
        for key, value in (('highest_created_seq', 1), ('last_backend_acked_seq', 1),
                           ('stream_id', 'other')):
            self.setUp()
            self.receive(self.hello())
            resume = self.resume()
            resume['payload'][key] = value
            with self.assertRaisesRegex(backend.Failure, 'FRESH_DEDICATED_STREAM_REQUIRED'):
                self.receive(resume)
            self.assertIsNone(self.trial.command)

    def test_not_ready_does_not_dispatch_and_only_one_dispatch_exists(self):
        self.receive(self.hello())
        self.receive(self.resume())
        self.assertEqual(len(self.receive(self.heartbeat(commands_ready=False))), 1)
        self.assertIsNone(self.trial.command)
        self.receive(self.heartbeat())
        self.assertEqual(len(self.receive(self.heartbeat())), 1)
        with self.assertRaisesRegex(backend.Failure, 'SECOND_COMMAND_FORBIDDEN'):
            self.trial.dispatch()

    def test_rejected_or_unrelated_command_ack_cannot_pass(self):
        self.ready()
        for field, value in (('command_state', 'REJECTED'), ('acked_message_id', 'other')):
            message = self.command_ack()
            message['payload'][field] = value
            with self.assertRaisesRegex(backend.Failure, 'INVALID_COMMAND_ACK'):
                self.receive(message)
        self.assertFalse(self.trial.command_ack)

    def test_wrong_workflow_step_output_or_status_cannot_pass(self):
        self.ready()
        for field, value in (('workflow_id', 'other'), ('step_id', 'other'), ('status', 'FAILED'),
                             ('error', 'failure')):
            message = self.result()
            message['payload'][field] = value
            with self.assertRaisesRegex(backend.Failure, 'WAIT_RESULT_MISMATCH'):
                self.receive(message)
        for duration in (True, 1.0, 2):
            message = self.result()
            message['payload']['output']['duration_seconds'] = duration
            with self.assertRaisesRegex(backend.Failure, 'WAIT_RESULT_MISMATCH'):
                self.receive(message)

    def test_duplicate_result_reacked_without_cursor_or_result_advance(self):
        self.ready()
        message = self.result()
        first = self.receive(message)[0]['payload']
        second = self.receive(message)[0]['payload']
        self.assertEqual(first, second)
        self.assertEqual((self.trial.cursor, self.trial.duplicates), (1, 1))
        message['timestamp'] = wire.utc_timestamp(999)
        with self.assertRaisesRegex(backend.Failure, 'DUPLICATE_CONFLICT'):
            self.receive(message)

    def test_sequence_gap_and_second_distinct_result_refused(self):
        self.ready()
        with self.assertRaisesRegex(backend.Failure, 'EVENT_SEQUENCE_GAP'):
            self.receive(self.result(seq=2))
        self.receive(self.result())
        with self.assertRaisesRegex(backend.Failure, 'SECOND_RESULT_FORBIDDEN'):
            self.receive(self.result(seq=2))

    def test_stale_session_wrong_robot_direction_and_correlation_refused(self):
        self.ready()
        for field, value, code in (('session_id', 'old', 'STALE_SESSION'),
            ('robot_id', 'other', 'WRONG_ROBOT'), ('correlation_id', None, 'EVENT_CORRELATION')):
            message = self.result()
            message[field] = value
            with self.assertRaisesRegex(backend.Failure, code):
                self.receive(message)
        with self.assertRaisesRegex(backend.Failure, 'WRONG_DIRECTION'):
            self.receive(self.trial.command)

    def test_invalid_expired_and_non_wait_requests_never_send(self):
        command = self.ready()
        for now in (1005, 1006):
            with self.assertRaisesRegex(backend.Failure, 'INVALID_OR_EXPIRED_COMMAND'):
                backend.validate_wait_command(command, self.config, now)
        for duration in (True, 1.0, '1', 0, 2):
            changed = copy.deepcopy(command)
            changed['payload']['params']['duration_seconds'] = duration
            with self.assertRaisesRegex(backend.Failure, 'ONLY_ONE_SECOND_WAIT'):
                backend.validate_wait_command(changed, self.config, 1000)
        command['payload'].update(type='NAVIGATE', action='DOCK')
        with self.assertRaisesRegex(backend.Failure, 'ONLY_ONE_SECOND_WAIT'):
            backend.validate_wait_command(command, self.config, 1000)

    def test_storage_fault_upload_and_gateway_errors_fail_closed(self):
        self.ready()
        for kwargs in (dict(storage_fault=True), dict(media_upload_enabled=True),
                       dict(gateway_state='DEGRADED')):
            with self.assertRaisesRegex(backend.Failure, 'GATEWAY_UNSAFE_STATE'):
                self.receive(self.heartbeat(**kwargs))
        with self.assertRaisesRegex(backend.Failure, 'GATEWAY_ERROR'):
            self.receive(self.packet('error', dict(code='COMMAND_EXPIRED', retryable=False, ros_published=False)))

    def test_persistence_failure_prevents_ack(self):
        self.ready()
        with mock.patch.object(self.journal, 'append', side_effect=OSError('synthetic full disk')):
            with self.assertRaises(OSError):
                self.receive(self.result())
        self.assertEqual(self.trial.cursor, 0)

    def test_real_gateway_connected_method_negotiates_with_mock(self):
        # Actual Gateway session logic, fake in-memory journal/store/websocket.
        cfg = self.config
        cfg.realtime_heartbeat_interval = 2
        cfg.realtime_max_message_bytes = 65536
        cfg.realtime_connect_timeout = cfg.realtime_ack_timeout = 3
        queue = asyncio.Queue()
        trial = self.trial
        class Peer:
            async def send(self, raw):
                for packet in trial.receive(raw):
                    await queue.put(wire.canonical(packet))
            async def recv(self):
                return await queue.get()
        store = SimpleNamespace(stream_id='fixture-stream',
            resume_payload=lambda: dict(stream_id='fixture-stream', last_backend_acked_seq=0,
                                       highest_created_seq=0, unresolved_commands=[]),
            resume=lambda stream, cursor: cursor)
        def submit(method, *args):
            result = Future()
            result.set_result(method(*args))
            return result
        gateway = session_module.RealtimeSession(cfg, store, SimpleNamespace(submit=submit),
                                                None, __import__('threading').Event(), clock=lambda: 1000)
        async def served(ws, digest, interval, expiry, cursor):
            self.assertTrue(gateway.ready)
            self.assertTrue(gateway.allow_steps)
            self.assertEqual((interval, cursor), (10, 0))
        gateway.serve = served
        asyncio.run(gateway.connected(Peer(), 'synthetic-token-digest'))
        self.assertEqual(gateway.state, 'ONLINE')


class ConfigurationTests(unittest.TestCase):
    def test_auth_requires_exact_path_one_header_and_matching_bearer(self):
        config = backend.configuration(config_data(), 1000)
        for path, headers, expected in (('/staging', ['Bearer fixture-token'], True),
            ('/other', ['Bearer fixture-token'], False), ('/staging', [], False),
            ('/staging', ['Bearer wrong'], False), ('/staging', ['Bearer fixture-token'] * 2, False)):
            request = SimpleNamespace(path=path, headers=SimpleNamespace(get_all=lambda _: headers))
            self.assertEqual(backend.authenticated(request, config, 'fixture-token'), expected)

    def test_unsafe_mock_configuration_refused(self):
        for key, value in (('profile', 'production'), ('staging_authorized', False),
            ('wss_url', 'ws://fixture.invalid:9443/staging'),
            ('wss_url', 'wss://user:secret@fixture.invalid:9443/staging'),
            ('wss_url', 'wss://fixture.invalid/staging'),
            ('listen_host', '0.0.0.0'), ('timeout_seconds', True), ('timeout_seconds', 121),
            ('expires_at', wire.utc_timestamp(1010)), ('token_file', '../token'),
            ('evidence_file', '/private/token'), ('extra', True)):
            data = config_data()
            data[key] = value
            with self.subTest(key=key, value=value), self.assertRaises((ValueError, TypeError)):
                backend.configuration(data, 1000)

    def test_bounded_strict_json_uses_real_protocol_decoder(self):
        for raw in ('{"a":1,"a":2}', '{"a":NaN}', 'x' * 65537):
            with self.assertRaises(wire.ProtocolError):
                wire.loads(raw)

    def test_evidence_exclusive_private_and_fsync_before_ack(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'trial.jsonl'
            with mock.patch.object(backend.os, 'fsync', wraps=os.fsync) as synced:
                journal = backend.EvidenceJournal(path)
                journal.append('fixture', {'seq': 1})
                journal.close()
            self.assertGreaterEqual(synced.call_count, 3)
            self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o600)
            self.assertEqual(json.loads(path.read_text())['value'], {'seq': 1})
            with self.assertRaises(FileExistsError):
                backend.EvidenceJournal(path)

    def test_evidence_symlink_or_public_directory_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'trial.jsonl'
            path.symlink_to(Path(directory) / 'other')
            with self.assertRaises(FileExistsError):
                backend.EvidenceJournal(path)
            path.unlink()
            os.chmod(directory, 0o755)
            with self.assertRaisesRegex(backend.Failure, 'EVIDENCE_DIRECTORY_PRIVATE'):
                backend.EvidenceJournal(path)


class StagingPolicyTests(unittest.TestCase):
    def setUp(self):
        self.mapping = dict(robot_id='fixture-robot', realtime_enabled=True, commands_enabled=True,
            upload_enabled=False, map_telemetry_enabled=False, catalog_sync_enabled=False,
            realtime_url='wss://fixture.invalid:9443/staging', realtime_token_file='/private/token',
            realtime_ca_file='/private/ca.pem', state_dir='/state', media_root='/media',
            producer_media_root='/media', realtime_command_ttl=5, realtime_clock_skew=2,
            realtime_heartbeat_interval=2, realtime_ack_timeout=3,
            realtime_connect_timeout=5, realtime_close_timeout=2)
        self.raw = b'synthetic config bytes'
        self.auth = dict(profile='SB02C_WAIT_ONLY', authorize_realtime=True, authorize_commands=True,
            dds_isolation_reviewed=True, robot_id='fixture-robot', run_id='fixture',
            realtime_url=self.mapping['realtime_url'], config_sha256=hashlib.sha256(self.raw).hexdigest(),
            expires_at=wire.utc_timestamp(2000), ros_domain_id=41, rmw_implementation='rmw_fastrtps_cpp')
        self.environment = dict(ROS_DOMAIN_ID='41', RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_LOCALHOST_ONLY='0')

    def check(self):
        return staging.validate_policy(self.mapping, self.auth, self.raw,
                                       self.environment, 1000, wire.epoch)

    def test_valid_staging_still_uses_real_config_business_validation(self):
        self.check()
        config_module().Config(**self.mapping)
        self.mapping['realtime_url'] = self.auth['realtime_url'] = 'https://fixture.invalid/'
        self.check()
        with self.assertRaises(ValueError):
            config_module().Config(**self.mapping)

    def test_five_flags_and_inactive_fields_fail_closed(self):
        for key, value in (('upload_enabled', True), ('map_telemetry_enabled', True),
            ('catalog_sync_enabled', True), ('realtime_enabled', False), ('commands_enabled', False),
            ('upload_url', 'https://fixture.invalid'), ('token_file', '/private/token'),
            ('map_id', 'map'), ('realtime_ca_file', ''), ('realtime_command_ttl', 31)):
            self.setUp()
            self.mapping[key] = value
            with self.assertRaises(ValueError):
                self.check()

    def test_missing_contradictory_expired_authorization_and_dds_refused(self):
        for key, value in (('authorize_commands', False), ('dds_isolation_reviewed', False),
            ('config_sha256', 'wrong'), ('robot_id', 'other'), ('profile', 'FULL'),
            ('ros_domain_id', 0), ('expires_at', wire.utc_timestamp(999)),
            ('realtime_url', 'wss://other.invalid:9443/staging'), ('unknown', True)):
            self.setUp()
            self.auth[key] = value
            with self.assertRaises(ValueError):
                self.check()
        self.setUp()
        self.environment['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
        with self.assertRaises(ValueError):
            self.check()

    def test_production_launcher_hash_and_default_dockerfile_unchanged(self):
        self.assertEqual(hashlib.sha256(LAUNCHER.read_bytes()).hexdigest(), staging.PRODUCTION_GUARD_SHA256)
        original = ROOT / 'docker/robot-gateway.Dockerfile'
        self.assertEqual(hashlib.sha256(original.read_bytes()).hexdigest(),
                         'f0a0038b709ccd1977e842c425e32717a880fff85cc9105b29548155c9991821')
        guard = load_launcher()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'gateway.yaml'
            path.write_text('\n'.join(k + ': ' + json.dumps(v) for k, v in self.mapping.items()))
            with mock.patch.dict(sys.modules, {'robot_gateway.config': config_module()}):
                with self.assertRaises(guard.Rejected):
                    guard.validate_config(str(path))

    def test_helper_loader_pins_exact_reviewed_production_bytes(self):
        with mock.patch.object(staging, 'PREFIX', LAUNCHER.parent):
            guard = staging.production_helpers()
        self.assertIn('validate_storage', guard)
        self.assertIn('check_runtime', guard)
        self.assertEqual(guard['__name__'], 'reviewed_production_guard')
        with mock.patch.object(staging, 'PREFIX', LAUNCHER.parent), \
                mock.patch.object(staging, 'PRODUCTION_GUARD_SHA256', '0' * 64):
            with self.assertRaises(ValueError):
                staging.production_helpers()

    def test_staging_main_fixed_grammar_and_no_verification_exec(self):
        with mock.patch.object(staging, 'production_helpers') as helper:
            for args in ([], ['--verify-image'], ['--run'], ['--run', '--ros-args']):
                with self.assertRaises(ValueError):
                    staging.main(args)
            helper.assert_not_called()

    def test_configuration_templates_match_closed_grammars_and_are_inert(self):
        config_dir = ROOT / 'ops/config'
        mock_template = json.loads((config_dir / 'mock-backend.json.example').read_text())
        self.assertEqual(set(mock_template), backend.FIELDS)
        with self.assertRaises(ValueError):
            backend.configuration(mock_template, 1000)
        auth_template = json.loads((config_dir / 'staging-authorization.json.example').read_text())
        self.assertEqual(set(auth_template), staging.AUTH_FIELDS)
        raw = (config_dir / 'staging-gateway.yaml.example').read_bytes()
        mapping = load_launcher()._gateway_mapping(raw.decode())
        with self.assertRaises(ValueError):
            staging.validate_policy(mapping, auth_template, raw, {}, 1000, wire.epoch)
        with self.assertRaises(ValueError):
            config_module().Config(**mapping)

    def test_full_staging_validation_uses_shared_checks_and_verify_never_launches(self):
        with tempfile.TemporaryDirectory() as directory:
            config_path, auth_path, ca = (Path(directory) / name for name in ('gateway.yaml', 'auth.json', 'ca.pem'))
            ca.write_text('synthetic certificate, SSL parser mocked')
            self.mapping['realtime_ca_file'] = str(ca)
            token_path = Path(directory) / 'token'
            token_path.write_text('synthetic fixture only')
            self.mapping['realtime_token_file'] = str(token_path)
            raw = ('\n'.join(k + ': ' + json.dumps(v) for k, v in self.mapping.items()) + '\n').encode()
            self.auth['config_sha256'] = hashlib.sha256(raw).hexdigest()
            config_path.write_bytes(raw)
            auth_path.write_text(json.dumps(self.auth))
            config_path.chmod(0o600)
            auth_path.chmod(0o600)
            guard = load_launcher().__dict__
            guard.update(check_runtime=mock.Mock(), validate_storage=mock.Mock(),
                         read_mountinfo=mock.Mock(return_value='synthetic mount snapshot'))
            args = ['--verify', '--authorization', str(auth_path), '--config', str(config_path),
                    '--state-mount', '/state', '--media-mount', '/media']
            with mock.patch.object(staging, 'production_helpers', return_value=guard), \
                    mock.patch.object(staging, 'sealed_exec') as launch, \
                    mock.patch.object(staging.time, 'time', return_value=1000), \
                    mock.patch.dict(os.environ, self.environment, clear=True), \
                    mock.patch.dict(sys.modules, {'robot_gateway.config': config_module()}), \
                    mock.patch('robot_gateway.upload_client.read_token', return_value='fixture-token'), \
                    mock.patch.object(guard['os'], 'geteuid', return_value=config_path.stat().st_uid), \
                    mock.patch.object(staging.ssl, 'create_default_context'), \
                    contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(staging.main(args), 0)
                self.assertIn('NOT_STARTED', out.getvalue())
                launch.assert_not_called()
                guard['check_runtime'].assert_called_once()
                guard['validate_storage'].assert_called_once_with(self.mapping, '/state', '/media',
                                                                  'synthetic mount snapshot')
                args[0] = '--run'
                staging.main(args)
                launch.assert_called_once_with(guard, self.mapping)

    def test_sealed_config_passes_actual_gateway_entrypoint_without_shell(self):
        guard = dict(PYTHON=Path('/private/python'), EXECUTABLE=Path('/private/robot_gateway_node'))
        captured = []
        def execv(executable, args):
            fd = int(args[-1].rsplit('/', 1)[1])
            captured.append((executable, args, os.read(fd, 65536)))
            with self.assertRaises(PermissionError):
                os.write(fd, b'overwrite')
            raise RuntimeError('synthetic exec boundary')
        with mock.patch.object(staging.os, 'execv', side_effect=execv):
            with self.assertRaisesRegex(RuntimeError, 'synthetic exec boundary'):
                staging.sealed_exec(guard, self.mapping)
        self.assertEqual(json.loads(captured[0][2]), self.mapping)
        self.assertEqual(captured[0][1][1:3], ['/private/robot_gateway_node', '--config'])

    def test_no_direct_ros_or_lifecycle_dependency_in_mock_or_wrappers(self):
        for path in (ROOT / 'ops/robot_ops/mock_backend.py', ROOT / 'scripts/mock-robot-backend'):
            tree = ast.parse(path.read_text(), feature_version=(3, 10))
            imported = {name.name for node in ast.walk(tree) if isinstance(node, ast.Import) for name in node.names}
            imported |= {node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)}
            self.assertFalse(any(name and name.split('.')[0] in
                {'rclpy', 'robot_agent', 'std_msgs', 'subprocess', 'docker', 'sqlite3'} for name in imported))
            self.assertNotIn('publish(', path.read_text())
        text = (ROOT / 'docker/robot-gateway-staging.Dockerfile').read_text()
        self.assertIn('FROM ${GATEWAY_PRODUCTION_IMAGE}', text)
        self.assertNotIn('\nENTRYPOINT ', text)
        self.assertNotIn('pip install', text)


class FakeServerTests(unittest.TestCase):
    def exercise(self, mode):
        config = backend.configuration(config_data(), 1000)
        # A real 10 ms deadline races schema validation on native ARM64. This is
        # still a bounded fake-peer trial; production configuration is untouched.
        config.timeout_seconds = 1
        journal = Journal()
        tasks = []
        response = SimpleNamespace()
        class Socket:
            subprotocol = wire.SUBPROTOCOL
            def __init__(self):
                self.pending = asyncio.Queue()
                self.session = None
                self.stream = 'fake-stream'
                hello = wire.envelope(config, 'gateway.hello', dict(auth_method='bearer_header',
                    supported_protocol_versions=[1], boot_id='fixture-boot',
                    outbox_stream_id=self.stream, capabilities=['step', 'cancel', 'current_zone']))
                self.pending.put_nowait(wire.canonical(hello))
            async def recv(self):
                if mode == 'timeout':
                    raise asyncio.TimeoutError()
                if mode == 'disconnect':
                    raise ConnectionError('synthetic disconnect')
                return await self.pending.get()
            async def send(self, raw):
                message = wire.validate(wire.loads(raw))
                kind = message['type']
                self.session = message['session_id']
                def push(kind, payload, **kwargs):
                    self.pending.put_nowait(wire.canonical(wire.envelope(config, kind, payload,
                        session_id=self.session, **kwargs)))
                def heartbeat():
                    push('robot.heartbeat', dict(gateway_state='ONLINE', commands_ready=True,
                        agent_readiness='UNKNOWN', outbox_pending=0, media_upload_enabled=False,
                        storage_fault=False))
                if kind == 'connection.established':
                    push('session.resume', dict(stream_id=self.stream, last_backend_acked_seq=0,
                                               highest_created_seq=0, unresolved_commands=[]))
                elif kind == 'resume.accepted':
                    heartbeat()
                elif kind == 'step.dispatch':
                    push('ack', dict(acked_message_id=message['message_id'], stage='PERSISTED',
                                     command_state='RECEIVED'), correlation_id=message['message_id'])
                    payload = dict(workflow_id=config.workflow_id, step_id=config.step_id,
                        status='SUCCEEDED', error=None, output=dict(action='WAIT', duration_seconds=1,
                                                                  reason='USER_INSPECTION'))
                    result = wire.envelope(config, 'step.result', payload, session_id=self.session,
                        correlation_id=message['message_id'], stream_id=self.stream, seq=1)
                    self.pending.put_nowait(wire.canonical(result))
                    self.pending.put_nowait(wire.canonical(result))
                    heartbeat()
        class Server:
            async def __aenter__(self):
                if mode in ('auth', 'second'):
                    request = SimpleNamespace(path=config.path,
                        headers=SimpleNamespace(get_all=lambda _: ['Bearer wrong' if mode == 'auth' else 'Bearer fixture-token']))
                    await self.kwargs['process_request'](
                        SimpleNamespace(respond=lambda *args: response), request)
                    if mode == 'second':
                        await self.kwargs['process_request'](
                            SimpleNamespace(respond=lambda *args: response), request)
                elif mode != 'absent':
                    tasks.append(asyncio.create_task(self.handler(Socket())))
                return self
            async def __aexit__(self, *args):
                for task in tasks:
                    await task
        def serve(handler, host, port, **kwargs):
            server = Server()
            server.handler, server.kwargs = handler, kwargs
            self.assertEqual(kwargs['subprotocols'], [wire.SUBPROTOCOL])
            self.assertIsNotNone(kwargs['ssl'])
            return server
        modules = {key: ModuleType(key) for key in ('websockets', 'websockets.asyncio', 'websockets.asyncio.server')}
        modules['websockets.asyncio.server'].serve = serve
        with mock.patch.dict(sys.modules, modules), mock.patch.object(backend.ssl, 'SSLContext'), \
                mock.patch.object(backend.time, 'time', return_value=1000):
            return asyncio.run(backend.serve_trial(config, journal, 'fixture-token'))

    def test_timeout_returns_machine_readable_fail_without_socket(self):
        self.assertEqual(self.exercise('timeout')['code'], 'PEER_TIMEOUT')

    def test_disconnect_returns_fail_without_resend(self):
        self.assertEqual(self.exercise('disconnect')['code'], 'PEER_DISCONNECTED_OR_PROTOCOL_FAILURE')

    def test_auth_failure_returns_fail_without_dispatch(self):
        report = self.exercise('auth')
        self.assertEqual(report['code'], 'AUTH_OR_PATH_REJECTED')
        self.assertIsNone(report['command_id'])

    def test_absent_peer_hits_total_deadline(self):
        self.assertEqual(self.exercise('absent')['code'], 'TRIAL_TIMEOUT')

    def test_server_adapter_fake_peer_full_exchange_and_duplicate_ack(self):
        report = self.exercise('success')
        self.assertEqual(report['status'], 'PASS')
        self.assertEqual(report['duplicate_events'], 1)

    def test_second_connection_fails_closed_without_command(self):
        report = self.exercise('second')
        self.assertEqual(report['code'], 'SECOND_CONNECTION_FORBIDDEN')
        self.assertIsNone(report['command_id'])


if __name__ == '__main__':
    unittest.main()
