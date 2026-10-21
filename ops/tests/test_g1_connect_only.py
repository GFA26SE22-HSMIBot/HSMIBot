"""Offline G1: real policy/session/journal, fake transport/ROS/process boundary."""

import asyncio
from concurrent.futures import Future
import contextlib
from dataclasses import replace
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import signal
import ssl
import subprocess
import sys
import tempfile
import threading
from types import ModuleType, SimpleNamespace
import unittest
from unittest import mock

from test_gateway_deployment import ROOT, config_module, load_launcher
from test_staging_backend import staging, wire
from robot_gateway.realtime_session import RealtimeSession
from robot_gateway.realtime_store import RealtimeStore
from robot_gateway.realtime_transport import TransportError
from robot_gateway.upload_client import UploadError


def immediate(method, *args):
    result = Future()
    try:
        result.set_result(method(*args))
    except Exception as exc:
        result.set_exception(exc)
    return result


class G1PolicyTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.config_path = self.root / 'gateway.yaml'
        self.auth_path = self.root / 'authorization.json'
        self.token = self.root / 'token'
        self.token.write_text('offline-fixture-token')
        self.token.chmod(0o600)
        self.ca = self.root / 'ca.pem'
        # Parse real locally installed trust anchors; never make a TLS connection.
        self.ca.write_bytes(Path(ssl.get_default_verify_paths().cafile).read_bytes())
        self.mapping = load_launcher()._gateway_mapping(
            (ROOT / 'ops/config/g1-connect-only-gateway.yaml.example').read_text())
        self.mapping.update(realtime_token_file=str(self.token), realtime_ca_file=str(self.ca))
        self.auth = json.loads((ROOT / 'ops/config/g1-connect-only-authorization.json.example').read_text())
        self.auth.update(run_id='offline-g1', expires_at=wire.utc_timestamp(1500))
        self.environment = dict(ROS_DOMAIN_ID='199', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                                ROS_LOCALHOST_ONLY='1')
        self.guard = load_launcher().__dict__
        self.guard.update(check_runtime=mock.Mock(), validate_storage=mock.Mock(),
                          read_mountinfo=mock.Mock(return_value='offline mount snapshot'))
        self.args = ['--verify', '--authorization', str(self.auth_path), '--config',
                     str(self.config_path), '--state-mount', '/var/lib/robot-gateway-g1',
                     '--media-mount', '/var/lib/robot-gateway-g1-media']

    def write_files(self):
        self.raw = ('\n'.join(k + ': ' + json.dumps(v) for k, v in self.mapping.items()) + '\n').encode()
        self.auth['config_sha256'] = hashlib.sha256(self.raw).hexdigest()
        self.config_path.write_bytes(self.raw)
        self.auth_path.write_text(json.dumps(self.auth))
        self.config_path.chmod(0o600)
        self.auth_path.chmod(0o600)

    def check(self):
        self.write_files()
        return staging.validate_policy(self.mapping, self.auth, self.raw,
                                       self.environment, 1000, wire.epoch)

    @contextlib.contextmanager
    def validation(self):
        self.write_files()
        with mock.patch.object(staging, 'production_helpers', return_value=self.guard), \
                mock.patch.object(staging.time, 'time', return_value=1000), \
                mock.patch.dict(os.environ, self.environment, clear=True), \
                mock.patch.dict(sys.modules, {'robot_gateway.config': config_module()}), \
                mock.patch.object(staging, 'sealed_exec') as sb_exec, \
                mock.patch.object(staging, 'bounded_g1_run', return_value=0) as g1_run, \
                mock.patch.object(staging.subprocess, 'Popen', side_effect=AssertionError('runtime forbidden')), \
                contextlib.redirect_stdout(io.StringIO()):
            yield sb_exec, g1_run

    def test_valid_g1_real_config_token_and_tls_accepted_verify_never_starts(self):
        self.check()
        config_module().Config(**self.mapping)
        with self.validation() as (sb_exec, g1_run):
            self.assertEqual(staging.main(self.args), 0)
            sb_exec.assert_not_called()
            g1_run.assert_not_called()
        self.guard['validate_storage'].assert_called_once_with(
            self.mapping, self.args[6], self.args[8], 'offline mount snapshot')
        context = ssl.create_default_context(cafile=str(self.ca))
        self.assertTrue(context.check_hostname)
        self.assertEqual(context.verify_mode, ssl.CERT_REQUIRED)

    def test_run_uses_only_g1_supervisor_and_rechecks_authorization(self):
        with self.validation() as (sb_exec, g1_run):
            self.args[0] = '--run'
            self.assertEqual(staging.main(self.args), 0)
            g1_run.assert_called_once_with(self.guard, self.mapping, 1500)
            sb_exec.assert_not_called()
        with self.validation() as (_, g1_run), \
                mock.patch.object(staging.time, 'time', side_effect=[1000, 1501]):
            with self.assertRaises(ValueError):
                staging.main(self.args)
            g1_run.assert_not_called()

    def test_enabled_commands_upload_map_catalog_and_bad_config_refused(self):
        for key, value in (('commands_enabled', True), ('commands_enabled', 0),
                ('upload_enabled', True), ('map_telemetry_enabled', True),
                ('catalog_sync_enabled', True), ('realtime_enabled', False),
                ('robot_id', 'other'), ('state_dir', '/production/state'),
                ('upload_url', 'https://backend.invalid'), ('map_id', 'map'),
                ('realtime_work_queue', 5), ('realtime_max_records', 129),
                ('realtime_max_state_bytes', 4194305), ('max_state_bytes', 4194305),
                ('max_jobs', True), ('realtime_connect_timeout', float('inf')),
                ('unknown_key', True)):
            original = self.mapping.copy()
            with self.subTest(key=key, value=value):
                self.mapping[key] = value
                with self.validation(), self.assertRaises((ValueError, TypeError)):
                    staging.main(self.args)
            self.mapping = original

    def test_wrong_endpoint_scheme_credentials_query_or_path_refused_even_if_authorized(self):
        for url in ('ws://backend.invalid/api/v1/robot/realtime',
                    'wss://user:secret@backend.invalid/api/v1/robot/realtime',
                    staging.G1_URL + '?token=secret', staging.G1_URL + '/wrong',
                    'wss://other.invalid/api/v1/robot/realtime'):
            with self.subTest(url=url):
                self.mapping['realtime_url'] = self.auth['realtime_url'] = url
                with self.validation(), self.assertRaises(ValueError):
                    staging.main(self.args)

    def test_explicit_short_lived_authorization_and_dds_required(self):
        self.check()
        for key, value in (('profile', 'UNKNOWN'), ('authorize_realtime', False),
                ('authorize_commands', True), ('dds_isolation_reviewed', False),
                ('robot_id', 'other'), ('config_sha256', 'bad'), ('run_id', ''),
                ('ros_domain_id', 0), ('unexpected', True),
                ('expires_at', wire.utc_timestamp(999)),
                ('expires_at', wire.utc_timestamp(1060)),
                ('expires_at', wire.utc_timestamp(1901))):
            bad = dict(self.auth, **{key: value})
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                staging.validate_policy(self.mapping, bad, self.raw,
                                        self.environment, 1000, wire.epoch)
        for key in staging.AUTH_FIELDS:
            bad = self.auth.copy()
            del bad[key]
            with self.subTest(missing=key), self.assertRaises(ValueError):
                staging.validate_policy(self.mapping, bad, self.raw,
                                        self.environment, 1000, wire.epoch)
        for key, value in (('ROS_LOCALHOST_ONLY', '0'), ('ROS_DOMAIN_ID', '0'),
                           ('RMW_IMPLEMENTATION', 'rmw_other')):
            with self.subTest(environment=key), self.assertRaises(ValueError):
                staging.validate_policy(self.mapping, self.auth, self.raw,
                                        dict(self.environment, **{key: value}), 1000, wire.epoch)

    def test_invalid_missing_public_or_symlink_token_refused(self):
        for mode, content in ((0o644, 'fixture'), (0o600, ''), (0o600, 'two tokens'),
                              (0o600, 'x' * 4097)):
            self.token.write_text(content)
            self.token.chmod(mode)
            with self.subTest(mode=mode, length=len(content)), self.validation(), \
                    self.assertRaises(UploadError):
                staging.main(self.args)
        self.token.unlink()
        with self.validation(), self.assertRaises(FileNotFoundError):
            staging.main(self.args)
        self.token.symlink_to(self.ca)
        with self.validation(), self.assertRaises(self.guard['Rejected']):
            staging.main(self.args)

    def test_invalid_missing_or_symlink_tls_trust_refused(self):
        self.ca.write_text('invalid trust material')
        with self.validation(), self.assertRaises(ssl.SSLError):
            staging.main(self.args)
        self.ca.unlink()
        with self.validation(), self.assertRaises(FileNotFoundError):
            staging.main(self.args)
        self.ca.symlink_to(self.token)
        with self.validation(), self.assertRaises(self.guard['Rejected']):
            staging.main(self.args)

    def test_invalid_yaml_unknown_keys_auth_permissions_hash_and_mount_refused(self):
        with self.validation():
            for raw in ('commands_enabled: false\ncommands_enabled: true\n',
                        'robot_id: [broken', '!!python/object:evil {}', 'unknown_key: true\n'):
                self.config_path.write_text(raw)
                with self.subTest(raw=raw), self.assertRaises(ValueError):
                    staging.main(self.args)
        with self.validation():
            self.config_path.write_bytes(self.raw + b'# changed after authorization\n')
            with self.assertRaises(ValueError):
                staging.main(self.args)
        for path in (self.auth_path, self.config_path):
            with self.validation():
                path.chmod(0o666)
                with self.assertRaises(ValueError):
                    staging.main(self.args)
        with self.validation():
            self.args[6] = '/production'
            with self.assertRaises(ValueError):
                staging.main(self.args)

    def test_production_guard_rejects_g1_and_sb02c_still_requires_commands(self):
        self.write_files()
        with mock.patch.dict(sys.modules, {'robot_gateway.config': config_module()}):
            with self.assertRaises(self.guard['Rejected']):
                self.guard['validate_config'](str(self.config_path))
        self.auth.update(profile='SB02C_WAIT_ONLY', authorize_commands=True)
        self.environment['ROS_LOCALHOST_ONLY'] = '0'
        with self.assertRaises(ValueError):
            self.check()
        self.mapping['commands_enabled'] = True
        self.check()


class G1CleanupTests(unittest.TestCase):
    def run_child(self, waits, poll=None, stop_during_spawn=False):
        child = mock.Mock(pid=12345)
        child.wait.side_effect = waits
        child.poll.return_value = poll
        guard = dict(PYTHON=Path('/reviewed/python'), EXECUTABLE=Path('/reviewed/gateway'))
        captured = []
        def popen(args, **kwargs):
            fd, = kwargs['pass_fds']
            captured.append((args, kwargs, json.loads(os.read(fd, 65536))))
            with self.assertRaises(PermissionError):
                os.write(fd, b'changed')
            if stop_during_spawn:
                handler = handlers.call_args_list[1].args[1]
                handler(signal.SIGTERM, None)
            return child
        with mock.patch.object(staging.subprocess, 'Popen', side_effect=popen), \
                mock.patch.object(staging.time, 'time', return_value=1000), \
                mock.patch.object(staging.time, 'monotonic', side_effect=[50, 50, 550]), \
                mock.patch.object(staging.signal, 'signal') as handlers, \
                mock.patch.object(staging.os, 'killpg') as kill, \
                contextlib.redirect_stdout(io.StringIO()):
            code = staging.bounded_g1_run(guard, {'commands_enabled': False}, 1500)
        self.assertEqual(captured[0][2], {'commands_enabled': False})
        self.assertTrue(captured[0][1]['start_new_session'])
        self.assertEqual(captured[0][0][:3], ['/reviewed/python', '/reviewed/gateway', '--config'])
        self.assertEqual(handlers.call_count, 6)  # Install, ignore during cleanup, restore.
        return code, child, kill

    def test_expiry_graceful_stop_and_reap(self):
        code, child, kill = self.run_child([subprocess.TimeoutExpired('fixture', 500), 0])
        self.assertEqual(code, 124)
        self.assertEqual(child.wait.call_args_list, [mock.call(timeout=1), mock.call(timeout=10)])
        kill.assert_called_once_with(12345, signal.SIGINT)

    def test_stuck_child_hard_kill_is_bounded(self):
        expired = subprocess.TimeoutExpired('fixture', 1)
        code, child, kill = self.run_child([expired, expired, -9])
        self.assertEqual(code, 124)
        self.assertEqual(child.wait.call_args_list[-1], mock.call(timeout=5))
        self.assertEqual(kill.call_args_list,
                         [mock.call(12345, signal.SIGINT), mock.call(12345, signal.SIGKILL)])

    def test_unconfirmed_hard_stop_reports_runtime_failure(self):
        expired = subprocess.TimeoutExpired('fixture', 1)
        with self.assertRaisesRegex(staging.G1RuntimeError, 'G1_CLEANUP_UNCONFIRMED'):
            self.run_child([expired, expired, expired])

    def test_spawn_failure_closes_sealed_fd_and_restores_signal_handlers(self):
        descriptors = []
        def failed_spawn(args, **kwargs):
            descriptors.extend(kwargs['pass_fds'])
            raise OSError('offline spawn failure')
        with mock.patch.object(staging.subprocess, 'Popen', side_effect=failed_spawn), \
                mock.patch.object(staging.time, 'time', return_value=1000), \
                mock.patch.object(staging.signal, 'signal') as handlers, \
                mock.patch.object(staging.os, 'killpg') as kill:
            with self.assertRaisesRegex(staging.G1RuntimeError, 'G1_RUNTIME_FAILED'):
                staging.bounded_g1_run(dict(PYTHON=Path('/fake/python'), EXECUTABLE=Path('/fake/node')),
                                       {'commands_enabled': False}, 1500)
            kill.assert_not_called()
        self.assertEqual(handlers.call_count, 6)
        with self.assertRaises(OSError):
            os.fstat(descriptors[0])

    def test_external_stop_interrupt_also_cleans_up(self):
        code, _, kill = self.run_child([KeyboardInterrupt(), 0])
        self.assertEqual(code, 130)
        kill.assert_called_once_with(12345, signal.SIGINT)

    def test_sigterm_during_spawn_still_owns_stops_and_reaps_child(self):
        code, child, kill = self.run_child([0], stop_during_spawn=True)
        self.assertEqual(code, 130)
        child.wait.assert_called_once_with(timeout=10)
        kill.assert_called_once_with(12345, signal.SIGINT)

    def test_normal_child_exit_propagates_status_without_signaling(self):
        code, _, kill = self.run_child([17], poll=17)
        self.assertEqual(code, 17)
        kill.assert_not_called()

    def test_expired_authorization_never_spawns(self):
        with mock.patch.object(staging.time, 'time', return_value=1501), \
                mock.patch.object(staging.subprocess, 'Popen') as popen:
            with self.assertRaises(ValueError):
                staging.bounded_g1_run({}, {}, 1500)
            popen.assert_not_called()


class G1SafetyGateTests(unittest.TestCase):
    def test_real_session_handshake_commands_reconnect_and_sqlite_reopen_stay_disabled(self):
        with tempfile.TemporaryDirectory() as directory:
            token = Path(directory) / 'token'
            token.write_text('offline-token')
            token.chmod(0o600)
            cfg = config_module().Config(realtime_enabled=True, commands_enabled=False,
                realtime_url=staging.G1_URL, realtime_token_file=str(token),
                state_dir=str(Path(directory) / 'state'), min_free_bytes=0,
                realtime_backoff_base=0.001, realtime_backoff_cap=0.001)
            store = RealtimeStore(cfg, clock=lambda: 1000)
            self.addCleanup(store.close)
            enqueued, sent, command_ids = [], [], []
            session = RealtimeSession(cfg, store, SimpleNamespace(submit=immediate),
                lambda ident: enqueued.append(ident) or True, threading.Event(),
                clock=lambda: 1000, rng=lambda low, high: high)
            digest = hashlib.sha256(b'offline-token').hexdigest()
            class Peer:
                def __init__(self, number):
                    self.number = number
                    self.pending = asyncio.Queue()
                    self.session_id = 'session-' + str(number)
                    self.commands_done = 0
                async def send(self, raw):
                    msg = wire.loads(raw)
                    sent.append(msg)
                    if msg['type'] == 'gateway.hello':
                        payload = dict(protocol_version=1, resume_required=True,
                            authenticated_robot_id=cfg.robot_id,
                            heartbeat_interval_seconds=10, presence_timeout_seconds=40,
                            token_expires_at=wire.utc_timestamp(2000))
                        kind = 'connection.established'
                    elif msg['type'] == 'session.resume':
                        payload = dict(stream_id=store.stream_id, backend_committed_through_seq=0,
                                       replay_from_seq=1, allow_new_steps=True)
                        kind = 'resume.accepted'
                    elif msg['type'] == 'robot.heartbeat':
                        assert msg['payload']['commands_ready'] is False
                        for command_kind in ('step.dispatch', 'step.cancel'):
                            ident = command_kind + '-' + str(self.number)
                            command_ids.append(ident)
                            body = dict(workflow_id='offline', step_id='step')
                            if command_kind == 'step.dispatch':
                                body.update(type='NAVIGATE', action='MOVE_TO_POINT', params={})
                            packet = wire.envelope(cfg, command_kind, body, message_id=ident,
                                session_id=self.session_id, timestamp=wire.utc_timestamp(1000),
                                expires_at=wire.utc_timestamp(1005),
                                correlation_id=command_ids[-2] if command_kind == 'step.cancel' else None)
                            self.pending.put_nowait(wire.canonical(packet))
                        return
                    else:
                        if msg['type'] == 'error' and msg['payload']['code'] == 'COMMANDS_DISABLED':
                            self.commands_done += 1
                        return
                    packet = wire.envelope(cfg, kind, payload, session_id=self.session_id,
                                           correlation_id=msg['message_id'])
                    self.pending.put_nowait(wire.canonical(packet))
                async def recv(self):
                    if self.commands_done == 2:
                        if self.number == 2:
                            session.stop_requested.set()
                        raise TransportError('OFFLINE_DISCONNECT')
                    return await self.pending.get()
            class Transport:
                attempts = 0
                @contextlib.asynccontextmanager
                async def connect(self, config, bearer):
                    self.attempts += 1
                    assert config.commands_enabled is False
                    assert bearer == 'offline-token'
                    yield Peer(self.attempts)
            transport = Transport()
            session.transport = transport
            async def trial():
                await asyncio.wait_for(session.run(), timeout=3)
            asyncio.run(trial())
            self.assertEqual((session.connections, transport.attempts, session.reconnects), (2, 2, 1))
            self.assertFalse(session.ready)
            self.assertFalse(session.permits('step.dispatch'))
            self.assertFalse(session.permits('step.cancel'))
            self.assertEqual(enqueued, [])
            self.assertEqual(len(command_ids), 4)
            self.assertEqual(len([m for m in sent if m['type'] == 'robot.heartbeat']), 2)
            for ident in command_ids:
                row = store.get_command(ident)
                self.assertEqual((row['state'], row['error']), ('REJECTED', 'COMMANDS_DISABLED'))
            stream = store.stream_id
            store.close()
            reopened = RealtimeStore(cfg, clock=lambda: 1000)
            try:
                reopened.disconnect()
                self.assertEqual(reopened.stream_id, stream)
                self.assertTrue(all(reopened.begin_publish(ident, 'session-2') is None for ident in command_ids))
            finally:
                reopened.close()

    def test_bridge_final_gate_blocks_step_and_cancel_even_with_durable_publish_intent(self):
        # Load the real bridge with only the ROS message type replaced. No ROS init,
        # node, session thread, timers or runtime constructors are called.
        messages = ModuleType('std_msgs.msg')
        messages.String = mock.Mock()
        spec = importlib.util.spec_from_file_location('g1_offline_bridge',
            ROOT / 'ros2_ws/src/robot_gateway/robot_gateway/ros_bridge.py')
        bridge_module = importlib.util.module_from_spec(spec)
        with mock.patch.dict(sys.modules, {'std_msgs.msg': messages}):
            spec.loader.exec_module(bridge_module)
        cfg = config_module().Config()
        for enabled, kind, expected in ((False, 'step.dispatch', 0),
                                         (False, 'step.cancel', 0),
                                         (True, 'step.dispatch', 1),
                                         (True, 'step.cancel', 1)):
            with self.subTest(enabled=enabled, kind=kind):
                bridge = bridge_module.RealtimeBridge.__new__(bridge_module.RealtimeBridge)
                bridge.config = replace(cfg, realtime_enabled=True, commands_enabled=enabled,
                    realtime_url=staging.G1_URL, realtime_token_file='/offline/token')
                bridge.session = RealtimeSession(bridge.config, None, None, None,
                                                  threading.Event(), clock=lambda: 1000)
                bridge.session.ready = bridge.session.allow_steps = True
                bridge.session.session_id = 'session'
                bridge.next_zone_write = float('inf')
                row = dict(kind=kind, session='session', deadline=1005, body={})
                future = Future()
                future.set_result(row)
                bridge.pending = ('offline-intent', future)
                bridge.journal, bridge.store, bridge.node = mock.Mock(), mock.Mock(), mock.Mock()
                bridge.fault = threading.Event()
                bridge.step_publisher, bridge.cancel_publisher = mock.Mock(), mock.Mock()
                bridge.tick()
                count = (bridge.step_publisher.publish.call_count + bridge.cancel_publisher.publish.call_count)
                self.assertEqual(count, expected)
                if not enabled:
                    bridge.journal.submit.assert_called_once_with(
                        bridge.store.not_published, 'offline-intent', 'SESSION_DISARMED')
                self.assertFalse(bridge.fault.is_set())


if __name__ == '__main__':
    unittest.main()
