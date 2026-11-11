"""AI lifecycle ownership and authenticated readiness without hardware."""

import io
import json
from pathlib import Path
from unittest import mock

import pytest

from robot_ops import face_ai
from robot_ops import full_session as fs
from test_full_session import FakeHost, FullSessionTestCase


AI_ID = 'd' * 64
CONFIG = dict(container=face_ai.DEFAULT_CONTAINER, token_file='/private/robot.json',
              model_root='/ssd/models', storage_fs_uuid='12345678-abcd')


class ManagedAiTests(FullSessionTestCase):
    def setUp(self):
        super().setUp()
        for name, replacement in [('load', mock.Mock(return_value=CONFIG.copy())),
                                  ('preflight', mock.Mock()), ('probe', mock.Mock(return_value='READY model'))]:
            patch = mock.patch.object(face_ai, name, replacement)
            patch.start()
            self.addCleanup(patch.stop)

    def host(self, state='exited'):
        host = FakeHost(ros_state='exited')
        host.containers[CONFIG['container']] = dict(id=AI_ID, state=state)
        return host

    def test_starts_ai_before_ros_and_stops_owned_ai_after_consumers(self):
        host = self.host()
        self.assertEqual(self.up(host, approved=False), 0)
        self.assertFalse(host.confirmed)
        self.assertTrue(self.record()['face_ai']['started_by_session'])
        ai_start = host.calls.index(('docker', 'start', AI_ID))
        ros_start = next(i for i, call in enumerate(host.calls) if call[0].endswith('start_hsmibot.sh'))
        self.assertLess(ai_start, ros_start)
        self.assertEqual(self.make(host).down(), 0)
        stops = [call[-1] for call in host.calls if call[:2] == ('docker', 'stop')]
        self.assertEqual(stops[-1], AI_ID)
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'exited')

    def test_reuses_preexisting_ai_and_down_leaves_it_running(self):
        host = self.host('running')
        self.assertEqual(self.up(host, approved=False), 0)
        self.assertFalse(self.record()['face_ai']['started_by_session'])
        self.assertNotIn(('docker', 'start', AI_ID), host.calls)
        self.assertEqual(self.make(host).down(), 0)
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'running')

    def test_ai_timeout_rolls_back_owned_container_before_starting_ros(self):
        host = self.host()
        face_ai.probe.side_effect = ValueError('not ready')
        self.assertEqual(self.up(host, approved=False), 3)
        self.assertIsNone(self.record())
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'exited')
        self.assertEqual(host.containers[fs.CONTAINER]['state'], 'exited')
        self.assertFalse(any(call[0].endswith('start_hsmibot.sh') for call in host.calls))

    def test_ai_timeout_does_not_stop_preexisting_ai(self):
        host = self.host('running')
        face_ai.probe.side_effect = ValueError('wrong model')
        self.assertEqual(self.up(host, approved=False), 3)
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'running')

    def test_interrupt_during_ai_probe_rolls_back_immediately(self):
        host = self.host()
        face_ai.probe.side_effect = fs.Failed('OPERATOR_INTERRUPTED')
        self.assertEqual(self.up(host, approved=False), 3)
        self.assertEqual(self.now, 0)
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'exited')

    def test_ai_lost_after_ros_launch_fails_startup_and_rolls_back(self):
        host = self.host()
        def fail_ai(_host):
            face_ai.probe.side_effect = ValueError('AI stopped after launch')
        host.after_launch = fail_ai
        self.assertEqual(self.up(host, approved=False), 3)
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'exited')

    def test_down_uses_recorded_id_and_does_not_stop_replacement(self):
        host = self.host()
        self.assertEqual(self.up(host, approved=False), 0)
        host.containers[CONFIG['container']]['id'] = 'e' * 64
        self.assertEqual(self.make(host).down(), 0)
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'running')

    def test_ros_launch_failure_rolls_back_ai(self):
        host = self.host()
        host.service_start_rc = 1  # the launch is started by its unit now
        self.assertEqual(self.up(host, approved=False), 3)
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'exited')

    def test_readonly_status_includes_ai_when_full_stopped(self):
        host = self.host('running')
        result = self.status(host)
        self.assertEqual(result['state'], 'STOPPED')
        self.assertEqual(next(r for r in result['rows'] if r['name'] == 'face_ai')['status'], 'OK')
        self.assertFalse(host.mutations())

    def test_readonly_status_detects_lost_ai_in_managed_session(self):
        host = self.host()
        self.assertEqual(self.up(host, approved=False), 0)
        face_ai.probe.side_effect = ValueError('auth failed')
        before = list(host.mutations())
        result = self.status(host)
        self.assertEqual(result['state'], 'DEGRADED')
        self.assertEqual(host.mutations(), before)

    def test_preflight_refuses_ai_configuration_without_mutations(self):
        host = self.host()
        face_ai.preflight.side_effect = ValueError('missing SSD')
        with self.assertRaises(fs.Refused):
            self.up(host, approved=False)
        self.assertFalse(host.mutations())


@pytest.fixture
def private_config(tmp_path):
    models = tmp_path / 'models'
    (models / 'antelopev2').mkdir(parents=True)
    for name in ('scrfd_10g_bnkps.onnx', 'glintr100.onnx'):
        (models / 'antelopev2' / name).write_bytes(b'weights')
    token_file = tmp_path / 'robot.json'
    token_file.write_text(json.dumps({'ai_token': 'fixture-token'}))
    token_file.chmod(0o600)
    return dict(CONFIG, model_root=str(models), token_file=str(token_file))


@pytest.mark.parametrize('fault', [None, 'ssd', 'writable', 'missing', 'token', 'model'])
def test_real_host_preflight_contract(private_config, fault):
    config = private_config
    inventory = {config['container']: dict(id=AI_ID, state='exited')}
    if fault == 'missing':
        inventory.clear()
    if fault == 'token':
        Path(config['token_file']).chmod(0o644)
    if fault == 'model':
        (Path(config['model_root']) / 'antelopev2/glintr100.onnx').unlink()

    def run(args, timeout, stdin):
        if args[0] == 'findmnt':
            return 0, 'wrong-uuid' if fault == 'ssd' else config['storage_fs_uuid'], ''
        return 0, json.dumps([dict(Type='bind', Source=config['model_root'], Destination='/app/models',
                                   RW=fault == 'writable')]), ''

    if fault:
        with pytest.raises(ValueError):
            face_ai.preflight(config, inventory, run)
    else:
        face_ai.preflight(config, inventory, run)


@pytest.mark.parametrize('fault', [None, 'not_ready', 'unloaded', 'detector', 'recognizer', 'fingerprint', 'large'])
def test_probe_checks_authenticated_ready_and_exact_model(private_config, fault):
    model = dict(loaded=True, detector='scrfd_10g_kps', recognizer='arcface_r100',
                 detectorFile='scrfd_10g_bnkps.onnx', recognizerFile='glintr100.onnx', fingerprint='a' * 64)
    if fault == 'unloaded':
        model['loaded'] = False
    elif fault in ('detector', 'recognizer', 'fingerprint'):
        model[fault] = 'wrong'
    requests = []

    def opener(request, timeout):
        requests.append(request)
        assert request.get_header('Authorization') == 'Bearer fixture-token'
        assert request.full_url.startswith('http://127.0.0.1:8100/')
        data = {'status': 'UP' if fault == 'not_ready' else 'READY'} if request.full_url.endswith('/ready') else {'models': [model]}
        return io.BytesIO(b' ' * 16385 if fault == 'large' else json.dumps(data).encode())

    if fault:
        with pytest.raises(ValueError):
            face_ai.probe(private_config, opener)
    else:
        assert face_ai.probe(private_config, opener).startswith('READY SCRFD_10G + ArcFace_R100')
        assert len(requests) == 2
