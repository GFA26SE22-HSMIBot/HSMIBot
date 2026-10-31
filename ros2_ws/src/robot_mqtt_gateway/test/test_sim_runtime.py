import json
import os
import tempfile
from pathlib import Path
from unittest.mock import patch

from robot_mqtt_gateway.config import Config
from robot_mqtt_gateway.sim_runtime import LoopbackTransport, maybe_loopback, maybe_seed_snapshot


def _config(directory):
    return Config(True, 'localhost', 8883, str(directory / 'ca.pem'),
                  'hsmibot-robot', str(directory / 'password'), 'hsmibot-robot',
                  'hsmibot/v2', str(directory), str(directory / 'review.json'),
                  profile='full_navigation')


def test_loopback_ingests_command_and_auto_acks_result():
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        directory.chmod(0o700)
        inbox = directory / 'inbox'
        with patch.dict(os.environ, {'HSMIBOT_EXECUTION_MODE': 'simulation',
                                     'HSMIBOT_SIM_MQTT_DIR': str(inbox)}):
            transport = LoopbackTransport(_config(directory))
            transport.start()
            command = dict(schemaVersion=2, type='COMMAND', robotId='hsmibot', commandId=1,
                           missionId=2, missionStepId=3, stepType='CONDITION', action='WAIT',
                           input={'duration_seconds': 1}, expiresAt='2026-10-30T00:00:30Z')
            (inbox / 'in-wait.json').write_text(json.dumps(command))
            event = transport.pop()
            assert event[0] == transport.topics['COMMAND']
            assert json.loads(event[1])['action'] == 'WAIT'
            payload = json.dumps(dict(command, type='STEP_RESULT', status='SUCCEEDED',
                                      output={'duration_seconds': 1}, error=None),
                                 separators=(',', ':')).encode()
            assert transport.publish(transport.topics['STEP_RESULT'], payload)
            ack = transport.pop()
            assert ack[0] == transport.topics['RESULT_ACK']
            assert json.loads(ack[1])['status'] == 'ACCEPTED'
            ack_body = json.dumps(dict(command, type='COMMAND_ACK', status='RECEIVED'),
                                  sort_keys=True, separators=(',', ':'))
            assert transport.publish(transport.topics['COMMAND_ACK'], ack_body)
            written = next((path for path in (inbox / 'out').iterdir() if path.name.startswith('ack-')), None)
            assert written is not None
            assert json.loads(written.read_text())['status'] == 'RECEIVED'


def test_loopback_off_when_not_simulation():
    with patch.dict(os.environ, {'HSMIBOT_EXECUTION_MODE': 'real', 'HSMIBOT_SIM_MQTT_LOOPBACK': '1'}):
        assert maybe_loopback(None) is None


def test_seed_skipped_unless_simulation(tmp_path):
    class Runtime:
        active = None

        def map(self):
            raise AssertionError('must not load')

        def apply(self, *args):
            raise AssertionError('must not apply')

    with patch.dict(os.environ, {'HSMIBOT_EXECUTION_MODE': 'real',
                                 'HSMIBOT_SIM_CONFIG_SNAPSHOT': str(tmp_path / 'x.json')}):
        maybe_seed_snapshot(Runtime())
