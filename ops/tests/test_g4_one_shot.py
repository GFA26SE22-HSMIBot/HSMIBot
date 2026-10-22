"""Orchestration only: no real Docker, SSH, HTTPS, ROS or hardware boundary."""
import base64
import contextlib
import copy
import importlib.util
import io
import json
import os
from pathlib import Path
import sqlite3
import stat
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('g4_orchestration', ROOT / 'ops/g4_one_shot.py')
g4 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(g4)


def response():
    return dict(data=dict(runId=501, workflowId=1, robotId=1, status='RUNNING',
        tasks=[dict(steps=[dict(stepRunId=701, taskStepId=1, stepType='CONDITION',
                              action='WAIT', status='QUEUED', attempt=0)])]))


class IdentityTests(unittest.TestCase):
    def test_runtime_identity_is_not_definition_identity(self):
        self.assertEqual(g4.runtime_ids(response()), ('workflow-run:501', 'step-run:701'))
        for key, bad in (('runId', None), ('runId', True), ('runId', '501'),
                         ('robotId', True), ('workflowId', 2)):
            value = response()
            value['data'][key] = bad
            with self.assertRaises((g4.Refused, KeyError, TypeError)):
                g4.runtime_ids(value)
        value = response()
        del value['data']['runId']
        with self.assertRaises(KeyError):
            g4.runtime_ids(value)
        for key, bad in (('stepRunId', None), ('stepRunId', True), ('stepRunId', '701'), ('stepRunId', 2**63),
                         ('taskStepId', 2), ('action', 'CHECK_IF'), ('status', 'DISPATCHED'), ('attempt', 1)):
            value = response()
            value['data']['tasks'][0]['steps'][0][key] = bad
            with self.assertRaises(g4.Refused):
                g4.runtime_ids(value)

    def test_only_two_validated_runtime_numbers_cross_ssh(self):
        value = response()
        value['password'] = 'synthetic-secret'
        value['data']['accessToken'] = 'synthetic-jwt'
        identity = g4.probe_identity(value)
        self.assertEqual(identity, dict(runId=501, stepRunId=701))
        packet = dict(type='runtime_ids', run_id='g4_fixture', **identity)
        self.assertEqual(g4.received_ids(packet, 'g4_fixture'), ('workflow-run:501', 'step-run:701'))
        for change in (dict(run_id='other'), dict(stepRunId=True), dict(workflowId=1),
                       dict(type='response'), dict(stepRunId=0)):
            with self.assertRaises(g4.Refused):
                g4.received_ids(dict(packet, **change), 'g4_fixture')

    def test_separately_approved_fresh_definition_still_requires_new_runtime_ids(self):
        value = response()
        value['data']['workflowId'] = 41
        value['data']['tasks'][0]['steps'][0]['taskStepId'] = 61
        self.assertEqual(g4.runtime_ids(value, 41, 61), ('workflow-run:501', 'step-run:701'))
        with self.assertRaises(g4.Refused):
            g4.runtime_ids(value, 1, 1)

    def test_duplicates_nonfinite_oversize_and_unexpected_frames_rejected(self):
        for raw in ('{"runId":1,"runId":2}', '{"x":NaN}', ' ' * 65537):
            with self.assertRaises((g4.Refused, ValueError)):
                g4.decode(raw)
        with mock.patch.object(g4.select, 'select', return_value=([1], [], [])):
            for raw in (b'', b'{}', b'x' * 65537):
                with self.assertRaises(g4.Refused):
                    g4.packet_read(io.BytesIO(raw), 1)

    def test_exclusive_private_files_cannot_rearm_or_follow_symlink(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / 'claim'
            g4.write_new(p, b'one')
            self.assertEqual(stat.S_IMODE(p.stat().st_mode), 0o600)
            with self.assertRaises(FileExistsError):
                g4.write_new(p, b'two')
            link = Path(tmp) / 'link'
            link.symlink_to(p)
            with self.assertRaises((g4.Refused, FileExistsError)):
                g4.write_new(link, b'two')
            with self.assertRaises(g4.Refused):
                g4.private_file(link)

    def test_generated_auth_passes_real_staging_policy_without_runtime(self):
        spec = importlib.util.spec_from_file_location('g4_policy', ROOT / 'ops/container/gateway_staging.py')
        policy = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(policy)
        from robot_ops.inspection import _gateway_mapping
        from robot_gateway.realtime_protocol import epoch
        raw = (ROOT / 'ops/config/g4-wait-1s-gateway.yaml.example').read_bytes()
        digest = g4.hashlib.sha256(raw).hexdigest()
        auth = g4.authorization('g4_fixture', digest, ('workflow-run:501', 'step-run:701'), 1000)
        policy.validate_policy(_gateway_mapping(raw.decode()), auth, raw,
            dict(ROS_DOMAIN_ID='200', RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_LOCALHOST_ONLY='1'), 1000, epoch)
        self.assertEqual(auth['max_executions'], 1)
        self.assertEqual(auth['workflow_id'], 'workflow-run:501')
        args = g4.container_args() + g4.invocation('--run', g4.PRIVATE / 'authorization.json')
        for required in ('--restart=no', '--read-only', '--cap-drop=ALL', '--ipc=private',
                         '--env=ROS_DOMAIN_ID=200', '--env=ROS_LOCALHOST_ONLY=1', g4.IMAGE, g4.ENTRY):
            self.assertIn(required, args)
        self.assertNotIn('--privileged', args)
        self.assertNotIn('--rm', args)
        self.assertNotIn('--device', args)

    def test_cli_help_and_errors_do_not_invoke_tools_or_leak_credentials(self):
        with mock.patch.object(g4.subprocess, 'run') as run, mock.patch.object(g4.subprocess, 'Popen') as popen:
            with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(SystemExit) as exited:
                g4.main(['--help'])
            self.assertEqual(exited.exception.code, 0)
            run.assert_not_called()
            popen.assert_not_called()
        with mock.patch.object(g4, 'pi_session', side_effect=ValueError('SYNTHETIC_SECRET')), \
                mock.patch.object(g4, 'select_attempt'), \
                mock.patch.object(g4.signal, 'signal'), mock.patch.object(g4.os, 'umask'), \
                contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(g4.main(['pi', '--live-approved', '--dds-isolation-reviewed',
                '--attempt', 'fresh', '--image-id', 'sha256:' + 'b' * 64,
                '--source-revision', 'c' * 40]), 2)
            self.assertNotIn('SYNTHETIC_SECRET', err.getvalue())


class FreshAttemptTests(unittest.TestCase):
    def test_explicit_new_identity_maps_to_unchanged_container_policy(self):
        original = {k: getattr(g4, k) for k in
                    ('ROOT', 'PRIVATE', 'MEDIA', 'NAME', 'IMAGE', 'SOURCE_REVISION', 'ATTEMPT')}
        with mock.patch.multiple(g4, **original), \
                mock.patch.object(g4, 'write_new') as write, mock.patch.object(g4, 'docker') as docker:
            g4.select_attempt('fresh-20261023', 'sha256:' + 'b' * 64, 'c' * 40)
            self.assertEqual(str(g4.ROOT), str(g4.CONTAINER_ROOT) + '-fresh-20261023')
            self.assertEqual(g4.NAME, 'hsmibot-g4-wait-1s-fresh-20261023')
            args = g4.container_args()
            for host, target in ((g4.ROOT, g4.CONTAINER_ROOT), (g4.PRIVATE, g4.CONTAINER_PRIVATE),
                                 (g4.MEDIA, g4.CONTAINER_MEDIA)):
                self.assertTrue(any(f'source={host},target={target}' in arg for arg in args))
            invocation = g4.invocation('--run', g4.CONTAINER_PRIVATE / 'authorization.json')
            self.assertIn(str(g4.CONTAINER_ROOT), invocation)
            self.assertNotIn(str(g4.ROOT), invocation)
            write.assert_not_called()
            docker.assert_not_called()

    def test_unsafe_or_old_image_selection_fails_before_mutation(self):
        original = (g4.ROOT, g4.PRIVATE, g4.MEDIA, g4.NAME, g4.IMAGE)
        for attempt, image, revision in (('', 'sha256:' + 'b' * 64, 'c' * 40),
                ('../g4', 'sha256:' + 'b' * 64, 'c' * 40), ('fresh;id', 'sha256:' + 'b' * 64, 'c' * 40),
                ('fresh', g4.PREVIOUS_IMAGE, 'c' * 40), ('fresh', 'tag:latest', 'c' * 40),
                ('fresh', 'sha256:' + 'b' * 64, 'HEAD;id')):
            with self.subTest(attempt=attempt, image=image), self.assertRaises(g4.Refused):
                g4.select_attempt(attempt, image, revision)
            self.assertEqual((g4.ROOT, g4.PRIVATE, g4.MEDIA, g4.NAME, g4.IMAGE), original)

    def test_docker_logs_keeps_stderr_only_failures_and_other_commands_stay_structured(self):
        # A local Python fixture replaces Docker itself and emits only stderr.
        # Reproduce the old empty evidence and verify the repaired capture.
        fixture = (sys.executable, '-c', 'import sys; print("G4_RUNTIME_FAILED", file=sys.stderr)')
        with mock.patch.object(g4, 'DOCKER', fixture):
            self.assertEqual(g4.docker('logs', 'a' * 64), b'')
            self.assertEqual(g4.docker_logs('a' * 64), b'G4_RUNTIME_FAILED\n')
        with mock.patch.object(g4.subprocess, 'run', return_value=SimpleNamespace(
                returncode=0, stdout=b'G4_RUNTIME_FAILED; ERROR_AT=fixture.py:7\n')) as run:
            self.assertIn(b'ERROR_AT=fixture.py:7', g4.docker_logs('a' * 64))
            self.assertEqual(run.call_args.kwargs['stderr'], subprocess.STDOUT)
            self.assertEqual(run.call_args.args[0], g4.DOCKER + ('logs', '--timestamps', 'a' * 64))
        with mock.patch.object(g4.subprocess, 'run', return_value=SimpleNamespace(
                returncode=0, stdout=b'{"Running":false}', stderr=b'ignored')) as run:
            self.assertEqual(g4.command(('fixture',)), b'{"Running":false}')
            self.assertTrue(run.call_args.kwargs['capture_output'])



class HttpTests(unittest.TestCase):
    def test_owner_login_sends_mobile_client_type(self):
        payload = base64.urlsafe_b64encode(g4.encode(dict(sub='2', exp=1120))).decode().rstrip('=')
        token = 'header.' + payload + '.signature'
        conn = mock.Mock()
        conn.getresponse.return_value = SimpleNamespace(status=200,
            read=lambda _: g4.encode(dict(data=dict(accessToken=token))))
        with tempfile.TemporaryDirectory() as tmp:
            password = Path(tmp) / 'password'
            g4.write_new(password, b'synthetic-password\n')
            with mock.patch.object(g4.ssl, 'create_default_context'), \
                    mock.patch.object(g4.http.client, 'HTTPSConnection', return_value=conn), \
                    mock.patch.object(g4.time, 'time', return_value=1000):
                self.assertEqual(g4.owner_login(password, Path('/ca')), token)
        conn.request.assert_called_once_with('POST', '/api/auth/login',
            body=g4.encode(dict(email=g4.OWNER_EMAIL, password='synthetic-password')),
            headers={'Content-Type': 'application/json', 'X-Client-Type': 'mobile'})

    def test_wait_probe_request_has_no_client_type(self):
        conn = mock.Mock()
        conn.getresponse.return_value = SimpleNamespace(status=200, read=lambda _: g4.encode(response()))
        with mock.patch.object(g4.ssl, 'create_default_context'), \
                mock.patch.object(g4.http.client, 'HTTPSConnection', return_value=conn):
            self.assertEqual(g4.post_json('/api/houses/1/robot-realtime/wait-probe',
                dict(workflowId=1), Path('/ca'), 'synthetic-jwt'), response())
        conn.request.assert_called_once_with('POST', '/api/houses/1/robot-realtime/wait-probe',
            body=g4.encode(dict(workflowId=1)),
            headers={'Content-Type': 'application/json', 'Authorization': 'Bearer synthetic-jwt'})

    def test_one_https_request_no_retry_redirect_or_credential_diagnostics(self):
        for status in (200, 302, 401, 500):
            conn = mock.Mock()
            conn.getresponse.return_value = SimpleNamespace(status=status, read=lambda _: b'{"data":1}')
            with mock.patch.object(g4.ssl, 'create_default_context') as tls, \
                    mock.patch.object(g4.http.client, 'HTTPSConnection', return_value=conn) as factory:
                if status == 200:
                    self.assertEqual(g4.post_json('/api/auth/login', {}, Path('/ca')), dict(data=1))
                else:
                    with self.assertRaises(g4.Refused):
                        g4.post_json('/probe', {}, Path('/ca'), 'synthetic-jwt')
                self.assertEqual(conn.request.call_count, 1)
                self.assertEqual(factory.call_args.args, (g4.HOST, 443))
                self.assertEqual(factory.call_args.kwargs['timeout'], 5)
                self.assertEqual(conn.close.call_count, 1)
                tls.assert_called_once_with(cafile='/ca')

    def test_https_response_loss_is_not_retried(self):
        conn = mock.Mock()
        conn.getresponse.side_effect = TimeoutError('synthetic')
        with mock.patch.object(g4.ssl, 'create_default_context'), \
                mock.patch.object(g4.http.client, 'HTTPSConnection', return_value=conn):
            with self.assertRaises(TimeoutError):
                g4.post_json('/probe', {}, Path('/ca'), 'synthetic-jwt')
        self.assertEqual(conn.request.call_count, 1)

    def test_login_uses_mac_private_password_and_short_lived_owner_subject(self):
        with tempfile.TemporaryDirectory() as tmp:
            password = Path(tmp) / 'password'
            g4.write_new(password, b'synthetic-password\n')
            for sub, exp, valid in (('2', 1120, True), ('1', 1120, False), ('2', 1050, False), ('2', 2000, False)):
                payload = base64.urlsafe_b64encode(g4.encode(dict(sub=sub, exp=exp))).decode().rstrip('=')
                token = 'header.' + payload + '.signature'
                with mock.patch.object(g4, 'post_json', return_value=dict(data=dict(accessToken=token))) as post, \
                        mock.patch.object(g4.time, 'time', return_value=1000):
                    if valid:
                        self.assertEqual(g4.owner_login(password, Path('/ca')), token)
                    else:
                        with self.assertRaises(g4.Refused):
                            g4.owner_login(password, Path('/ca'))
                    self.assertEqual(post.call_args.args[:2], ('/api/auth/login',
                        dict(email=g4.OWNER_EMAIL, password='synthetic-password')))


class MacTests(unittest.TestCase):
    def setUp(self):
        selected = mock.patch.multiple(g4, ATTEMPT='fresh', IMAGE='sha256:' + 'b' * 64,
                                       SOURCE_REVISION='c' * 40)
        selected.start()
        self.addCleanup(selected.stop)

    def exercise(self, root, fail=None):
        evidence = root / 'evidence'
        ca = root / 'ca'
        ca.write_text('public fixture')
        sent = []
        class Input(io.BytesIO):
            def write(self, data):
                sent.append(g4.decode(data))
                return super().write(data)
        child = SimpleNamespace(stdin=Input(), stdout=io.BytesIO(), wait=mock.Mock(return_value=0),
                                poll=lambda: 0)
        finished = dict(type='finished', status='LOCAL_ACKED_WAIT', stopped=True, run_id='g4_fixture',
                        workflow_id='workflow-run:501', step_id='step-run:701')
        ready = dict(type='ready', run_id='g4_fixture', image=g4.IMAGE,
            attempt=g4.ATTEMPT, source_revision=g4.SOURCE_REVISION,
            script_sha256=g4.hashlib.sha256(Path(g4.__file__).read_bytes()).hexdigest())
        if fail == 'image':
            ready['image'] = 'bad'
        if fail == 'script':
            ready['script_sha256'] = 'bad'
        if fail in ('attempt', 'source_revision'):
            ready[fail] = 'bad'
        values = [ready, dict(type='begin_ack', run_id='g4_fixture',
            wall_time=g4.time.time() - (10 if fail == 'clock' else 0)), finished]
        kwargs = dict(pi='hsmibot@pi', ca_file=ca, password_file=root / 'password', evidence_dir=evidence,
                      workflow_id=1, task_step_id=1)
        with mock.patch.object(g4, 'owner_login', return_value='SYNTHETIC_OWNER_JWT'), \
                mock.patch.object(g4, 'check_owner_jwt'), \
                mock.patch.object(g4.signal, 'signal'), \
                mock.patch.object(g4.subprocess, 'Popen', return_value=child) as popen, \
                mock.patch.object(g4, 'packet_read', side_effect=values), \
                mock.patch.object(g4, 'post_json', side_effect=TimeoutError() if fail == 'http' else None,
                                  return_value=response()) as post, contextlib.redirect_stdout(io.StringIO()):
            if fail:
                with self.assertRaises((g4.Refused, TimeoutError)):
                    g4.mac_session(SimpleNamespace(**kwargs))
            else:
                g4.mac_session(SimpleNamespace(**kwargs))
            self.assertLessEqual(post.call_count, 1)
            if fail not in ('image', 'script', 'clock', 'attempt', 'source_revision'):
                self.assertEqual(post.call_count, 1)
                self.assertTrue((evidence / 'trigger.attempted').is_file())
            self.assertIn('StrictHostKeyChecking=yes', popen.call_args.args[0])
            self.assertIn('BatchMode=yes', popen.call_args.args[0])
            self.assertIn('--attempt fresh', popen.call_args.args[0][-1])
            self.assertIn('--source-revision ' + 'c' * 40, popen.call_args.args[0][-1])
        self.assertTrue(child.stdin.closed)
        self.assertNotIn('SYNTHETIC_OWNER_JWT', json.dumps(sent))
        for packet in sent:
            self.assertTrue(set(packet) <= {'type', 'run_id', 'runId', 'stepRunId'})
        return sent

    def test_success_transfers_only_actual_runtime_ids(self):
        with tempfile.TemporaryDirectory() as tmp:
            sent = self.exercise(Path(tmp))
            self.assertEqual(sent[-1], dict(type='runtime_ids', run_id='g4_fixture', runId=501, stepRunId=701))

    def test_uncertain_http_and_preflight_mismatch_never_retry(self):
        for fail in ('http', 'image', 'script', 'clock', 'attempt', 'source_revision'):
            with self.subTest(fail=fail), tempfile.TemporaryDirectory() as tmp:
                sent = self.exercise(Path(tmp), fail)
                self.assertFalse(any(x['type'] == 'runtime_ids' for x in sent))


class PiTests(unittest.TestCase):
    def exercise(self, tmp, fault=None):
        root, private, media = (tmp / name for name in ('root', 'private', 'media'))
        for p in (root, root / 'state', private, media):
            p.mkdir(mode=0o700)
        for n, raw in (('gateway.yaml', b'fixture-config'), ('token', b'SYNTHETIC_ROBOT_TOKEN'), ('ca.pem', b'public CA')):
            g4.write_new(private / n, raw)
        if fault == 'enrolled':
            g4.write_new(root / 'one-shot.enrolled', b'previous enrollment')
        output = io.BytesIO()
        now = [0.0]
        calls = []
        cid = 'a' * 64
        live = [False]
        stored_logs = [b'']
        def run_id():
            return g4.decode((root / 'one-shot.enrolled').read_bytes())['run_id']
        def logs():
            auth = g4.decode((private / 'authorization.json').read_bytes())
            event = dict(event='g4_agent_readiness', run_id=auth['run_id'], workflow_id=auth['workflow_id'], step_id=auth['step_id'])
            lines = [dict(event='realtime_state', state='ONLINE'), dict(event, ready=False), dict(event, ready=True)]
            if fault == 'readiness':
                lines.append(dict(event, ready=False))
            return b''.join(g4.encode(x) for x in lines)
        def docker(*args, **kwargs):
            calls.append(args)
            if args[:2] == ('image', 'inspect'):
                return g4.encode(dict(Id=g4.IMAGE, Os='linux', Architecture='arm64', RootFS=dict(Layers=[]),
                    Config=dict(User='ubuntu', Cmd=['--help'], Entrypoint=['/opt/robot-gateway/gateway-entrypoint.sh'],
                                Labels={'org.hsmibot.profile':'G4_WAIT_1S_ONLY',
                                    'org.opencontainers.image.revision':
                                    'wrong-revision' if fault == 'image-revision' else 'c' * 40})))
            if args[0] == 'ps':
                return b''
            if args[0] == 'run':
                self.assertIn('--verify', args)
                self.assertNotIn('--run', args)
                return b'STAGING_CONFIGURATION_VERIFIED; NOT_STARTED; DDS_BACKEND_UNVERIFIED\n'
            if args[0] == 'create':
                self.assertFalse((private / 'authorization.json').exists())
                self.assertIn('org.hsmibot.g4-enrollment=' + run_id(), args)
                g4.write_new(root / 'gateway.cid', (cid + '\n').encode())
                return (cid + '\n').encode()
            if args[0] == 'start':
                self.assertEqual(args, ('start', cid))
                auth = g4.decode((private / 'authorization.json').read_bytes())
                self.assertEqual((auth['workflow_id'], auth['step_id']), ('workflow-run:501', 'step-run:701'))
                self.make_db(root / 'state/realtime.sqlite3', auth, unacked=fault == 'unacked')
                live[0] = True
                stored_logs[0] = logs()
                if fault == 'child-exit':
                    live[0] = False
                    stored_logs[0] = b'G4_RUNTIME_FAILED; ERROR_TYPE=ValueError; ERROR_AT=fixture.py:7; STATE_PRESERVED\n'
                if fault == 'start':
                    raise subprocess.TimeoutExpired('docker', 3)
                return cid.encode()
            if args[0] == 'inspect':
                if args[2] == '{{json .}}':
                    return g4.encode(dict(Name='/' + g4.NAME, Config=dict(Image=g4.IMAGE,
                        Labels={'org.hsmibot.g4-enrollment': run_id()})))
                if args[2] == '{{json .State}}':
                    return g4.encode(dict(Running=live[0], OOMKilled=False))
                return b'0 no\n'
            if args[0] in ('stop', 'kill'):
                self.assertEqual(args[-1], cid)
                live[0] = False
                return cid.encode()
            if args[0] == 'logs':
                return stored_logs[0]
            raise AssertionError(args)
        packets = []
        def packet_read(reader, timeout):
            packet = dict(type='begin', run_id=run_id()) if not packets else dict(
                type='runtime_ids', run_id=run_id(), runId=501, stepRunId=701)
            if packets and fault == 'late':
                now[0] = 6
            if packets and fault == 'bad-id':
                packet['stepRunId'] = True
            if packets and fault == 'drift':
                (private / 'gateway.yaml').write_bytes(b'changed')
            packets.append(packet)
            return packet
        def sleep(_):
            now[0] += 12.5  # Two monitor passes, including replayed initial false log.
        with mock.patch.multiple(g4, ROOT=root, PRIVATE=private, MEDIA=media, REPO=Path.cwd(),
                SOURCE_REVISION='c' * 40, ATTEMPT='fresh', IMAGE='sha256:' + 'b' * 64), \
                mock.patch.object(g4, 'docker', side_effect=docker), \
                mock.patch.object(g4, 'docker_logs', side_effect=lambda cid, **kw: stored_logs[0]), \
                mock.patch.object(g4, 'command', side_effect=lambda args: b'c' * 40
                    if args[:2] == ('/usr/bin/git', 'rev-parse') else b''), \
                mock.patch.object(g4, 'tls_check', return_value=dict(tls='fixture')), \
                mock.patch.object(g4, 'packet_read', side_effect=packet_read), \
                mock.patch.object(g4.time, 'monotonic', side_effect=lambda: now[0]), \
                mock.patch.object(g4.time, 'sleep', side_effect=sleep), \
                mock.patch.object(g4.signal, 'signal'), \
                mock.patch.object(g4.select, 'select', return_value=([1], [], []) if fault == 'disconnect' else ([], [], [])):
            if fault:
                with self.assertRaises((g4.Refused, subprocess.TimeoutExpired, FileExistsError)):
                    g4.pi_session(io.BytesIO(), output)
            else:
                g4.pi_session(io.BytesIO(), output)
            self.assertTrue((root / 'one-shot.enrolled').is_file())
            self.assertFalse(live[0])
            self.assertEqual(sum(x[0] == 'start' for x in calls),
                0 if fault in ('late','bad-id','drift','enrolled','image-revision') else 1)
            if fault == 'enrolled':
                self.assertEqual((root / 'one-shot.enrolled').read_bytes(), b'previous enrollment')
            if fault == 'child-exit':
                self.assertEqual(list((root / 'evidence').glob('*/runtime.log'))[0].read_bytes(), stored_logs[0])
            if (private / 'authorization.json').exists():
                self.assertEqual(stat.S_IMODE((private / 'authorization.json').stat().st_mode), 0)
            if any(x[0] == 'start' for x in calls):
                self.assertTrue((root / 'state/realtime.sqlite3').is_file())
                self.assertTrue(list((root / 'evidence').glob('*/state-copy/realtime.sqlite3')))
        return [g4.decode(x) for x in output.getvalue().splitlines()]

    @staticmethod
    def make_db(path, auth, unacked=False):
        db = sqlite3.connect(path)
        db.executescript('CREATE TABLE inbox(id,kind,workflow,step,state,error); CREATE TABLE executions(workflow,step,command_id); '
                         'CREATE TABLE outbox(id,kind,correlation,payload,acked,seq); CREATE TABLE meta(key,value);')
        db.execute('INSERT INTO inbox VALUES(?,?,?,?,?,?)', ('command','step.dispatch',auth['workflow_id'],auth['step_id'],'RESULT_OBSERVED',None))
        db.execute('INSERT INTO executions VALUES(?,?,?)', (auth['workflow_id'],auth['step_id'],'command'))
        result = dict(workflow_id=auth['workflow_id'],step_id=auth['step_id'],status='SUCCEEDED',error=None,
                      output=dict(action='WAIT',duration_seconds=1,reason='DELAY'))
        db.execute('INSERT INTO outbox VALUES(?,?,?,?,?,?)', ('result','step.result','command',json.dumps(result),0 if unacked else 1,1))
        binding = {k:auth[k] for k in ('profile','run_id','workflow_id','step_id')}
        db.executemany('INSERT INTO meta VALUES(?,?)', [('g4_agent_used','command'),('g4_binding',json.dumps(binding)),('stream','fixture-stream'),('seq','1'),('acked','0' if unacked else '1')])
        db.commit()
        db.close()

    def test_complete_one_shot_preserves_state_and_does_not_claim_backend_db_pass(self):
        with tempfile.TemporaryDirectory() as tmp:
            events = self.exercise(Path(tmp))
            self.assertEqual(events[-1]['status'], 'LOCAL_ACKED_WAIT')
            self.assertTrue(events[-1]['stopped'])
            self.assertFalse(events[-1]['backend_database_verified'])
            self.assertNotIn('SYNTHETIC_ROBOT_TOKEN', json.dumps(events))

    def test_late_bad_response_config_drift_start_uncertainty_loss_and_missing_ack_fail_closed(self):
        for fault in ('late','bad-id','drift','start','disconnect','readiness','unacked',
                      'child-exit','enrolled','image-revision'):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as tmp:
                self.exercise(Path(tmp), fault)

    def test_cleanup_cannot_adopt_unenrolled_or_wrong_image_container(self):
        for image, label in ((g4.IMAGE, 'other'), ('bad', 'g4_fixture')):
            inspected = dict(Name='/' + g4.NAME, Config=dict(Image=image, Labels={'org.hsmibot.g4-enrollment':label}))
            with mock.patch.object(g4, 'docker', return_value=g4.encode(inspected)) as docker:
                with self.assertRaises(g4.Refused):
                    g4.stop_enrolled('a' * 64, 'g4_fixture')
                self.assertEqual(docker.call_count, 1)
                self.assertEqual(docker.call_args.args[0], 'inspect')

    def test_failed_stop_kills_only_enrolled_id_and_requires_stopped_confirmation(self):
        cid = 'a' * 64
        owned = dict(Name='/' + g4.NAME, Config=dict(Image=g4.IMAGE,
            Labels={'org.hsmibot.g4-enrollment': 'g4_fixture'}))
        effects = [g4.encode(owned), subprocess.TimeoutExpired('docker', 25), b'',
                   g4.encode(dict(Running=False))]
        with mock.patch.object(g4, 'docker', side_effect=effects) as docker:
            self.assertFalse(g4.stop_enrolled(cid, 'g4_fixture')['Running'])
            self.assertEqual(docker.call_args_list[1].args, ('stop', '--time=20', cid))
            self.assertEqual(docker.call_args_list[2].args, ('kill', '--signal=KILL', cid))
        with mock.patch.object(g4, 'docker', side_effect=[g4.encode(owned), b'', g4.encode(dict(Running=True))]):
            with self.assertRaises(g4.Refused):
                g4.stop_enrolled(cid, 'g4_fixture')



if __name__ == '__main__':
    unittest.main()
