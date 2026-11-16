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


class RetiredManagedAiTests(FullSessionTestCase):
    def host(self, state='exited'):
        host = FakeHost(ros_state='exited')
        host.containers[CONFIG['container']] = dict(id=AI_ID, state=state)
        return host

    def test_robot_up_ignores_installed_ai_and_private_config(self):
        host = self.host()
        with mock.patch.object(face_ai, 'load', side_effect=AssertionError('retired config read')):
            self.assertEqual(self.up(host, approved=False), 0)
        self.assertNotIn('face_ai', self.record())
        self.assertNotIn(('docker', 'start', AI_ID), host.calls)
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'exited')
        self.assertEqual(self.make(host).down(), 0)

    def test_robot_status_does_not_probe_unmanaged_ai(self):
        host = self.host('running')
        with mock.patch.object(face_ai, 'probe', side_effect=AssertionError('unmanaged AI probe')):
            result = self.status(host)
        self.assertEqual(result['state'], 'STOPPED')
        self.assertNotIn('face_ai', [row['name'] for row in result['rows']])
        self.assertFalse(host.mutations())

    def test_robot_down_still_cleans_ai_owned_by_older_session(self):
        host = self.host()
        self.assertEqual(self.up(host, approved=False), 0)
        record = self.record()
        record['face_ai'] = dict(config=CONFIG.copy(), id=AI_ID, started_by_session=True)
        (self.tmp / 'state' / 'session.json').write_text(json.dumps(record))
        host.containers[CONFIG['container']]['state'] = 'running'
        self.assertEqual(self.make(host).down(), 0)
        self.assertEqual(host.containers[CONFIG['container']]['state'], 'exited')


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
