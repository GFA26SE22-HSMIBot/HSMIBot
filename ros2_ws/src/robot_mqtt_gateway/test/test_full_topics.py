"""Real transports built from the shipped configs, mocked Paho client only: every topic must match the ACL contract."""

from dataclasses import replace
from pathlib import Path
import ssl
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

import paho.mqtt.client as mqtt

from helpers import ROOT
from robot_mqtt_gateway.config import Config
from robot_mqtt_gateway.full_transport import FullMqttTransport
from robot_mqtt_gateway.mqtt_transport import MqttTransport
from robot_mqtt_gateway.telemetry import TelemetryConfig, TelemetryPublisher

# The Backend-reviewed matrix (contract copy) and the broker's installed copy.
ACLS = (ROOT / 'ops/mqtt/acl.contract.example', ROOT / 'ops/mqtt/broker/acl')


def grants(path):
    result, user = {}, None
    for line in path.read_text().splitlines():
        words = line.split()
        if not words or words[0].startswith('#'):
            continue
        if words[0] == 'user':
            user = words[1]
            result[user] = set()
        elif words[0] == 'topic':
            result[user].add((words[1], words[2]))
    return result


def topics(acl, user, access):
    return {topic for kind, topic in acl[user] if kind == access}


class FullTopicTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.password = Path(directory.name) / 'password'
        self.password.write_text('offline-fixture-password\n')
        self.password.chmod(0o600)
        self.client = mock.Mock()
        self.client.subscribe.return_value = (mqtt.MQTT_ERR_SUCCESS, 42)
        self.api = SimpleNamespace(Client=mock.Mock(return_value=self.client), CallbackAPIVersion=mqtt.CallbackAPIVersion,
                                   MQTTv5=mqtt.MQTTv5, MQTT_ERR_SUCCESS=mqtt.MQTT_ERR_SUCCESS)

    def gateway(self, cls, example):
        config = replace(Config.load(ROOT / 'ops/mqtt' / example), password_file=str(self.password))
        with mock.patch('ssl.create_default_context', return_value=ssl.create_default_context()):
            transport = cls(config, mqtt=self.api)
        transport.on_connect(self.client, None, None, SimpleNamespace(is_failure=False), None)
        subscribed = [topic for topic, _ in self.client.subscribe.call_args.args[0]]
        transport.on_subscribe(self.client, None, 42, [SimpleNamespace(value=1)] * len(subscribed), None)
        self.assertTrue(transport.ready)
        return transport, subscribed

    def test_full_gateway_subscribes_exactly_what_the_backend_publishes_to_the_robot(self):
        transport, subscribed = self.gateway(FullMqttTransport, 'gateway.full.json.example')
        root = 'hsmibot/v2/robots/hsmibot/'
        self.assertEqual(subscribed, [root + 'commands', root + 'result-acks', root + 'cancels',
                                      root + 'teleop', root + 'config-sync/requests', root + 'operations'])
        for path in ACLS:
            with self.subTest(acl=path.name):
                acl = grants(path)
                expected = set(subscribed)
                expected.add(root + 'emergency/events')
                self.assertEqual({root + 'emergency/events'}, topics(acl, 'hsmibot-ai-fire', 'write'))
                self.assertEqual(expected, topics(acl, 'hsmibot-robot', 'read'), 'a denied SUBACK keeps FULL never ready')
                self.assertEqual(set(subscribed), topics(acl, 'hsmibot-backend-active', 'write'))
                self.assertEqual({transport.topics['COMMAND_ACK'], transport.topics['STEP_RESULT'],
                                  transport.topics['TELEOP_ACK'], transport.topics['OPERATION_ACK']},
                                 topics(acl, 'hsmibot-robot', 'write'))
                self.assertIn(transport.topics['OPERATION_ACK'], topics(acl, 'hsmibot-backend-active', 'read'))
        # A Backend Sync Now notification on the granted topic reaches the sync queue, not the command queue.
        transport.on_message(self.client, None, SimpleNamespace(topic=root + 'config-sync/requests', qos=1, retain=False,
                                                                payload=b'{"type":"CONFIG_SYNC_REQUEST"}', mid=7))
        self.assertEqual(transport.pop_config(), b'{"type":"CONFIG_SYNC_REQUEST"}')
        self.client.ack.assert_called_once_with(7, 1)
        self.assertTrue(transport.events.empty())

    def test_fire_gateway_subscribes_to_robot_scoped_emergency_topic(self):
        config = replace(Config.load(ROOT / 'ops/mqtt/gateway.full.json.example'),
                         password_file=str(self.password))
        with mock.patch('ssl.create_default_context', return_value=ssl.create_default_context()):
            transport = FullMqttTransport(config, mqtt=self.api, fire_alarm=mock.Mock())
        transport.on_connect(self.client, None, None, SimpleNamespace(is_failure=False), None)
        subscribed = [topic for topic, _ in self.client.subscribe.call_args.args[0]]
        expected = 'hsmibot/v2/robots/hsmibot/emergency/events'
        self.assertEqual(subscribed[-1], expected)
        self.assertEqual(transport.topics['EMERGENCY'], expected)
        for path in ACLS:
            self.assertIn(expected, topics(grants(path), 'hsmibot-robot', 'read'))

    def test_wait_only_gateway_and_telemetry_use_granted_topics(self):
        _, subscribed = self.gateway(MqttTransport, 'gateway.c8.json.example')
        config = replace(TelemetryConfig.load(ROOT / 'ops/mqtt/telemetry.json.example'), password_file=str(self.password))
        with mock.patch('ssl.create_default_context', return_value=ssl.create_default_context()):
            telemetry = TelemetryPublisher(config, mqtt=self.api)
        for path in ACLS:
            with self.subTest(acl=path.name):
                acl = grants(path)
                self.assertLessEqual(set(subscribed), topics(acl, 'hsmibot-robot', 'read'))
                self.assertEqual({telemetry.topic}, topics(acl, 'hsmibot-robot-telemetry', 'write'))
                self.assertIn(telemetry.topic, topics(acl, 'hsmibot-backend-active', 'read'))


if __name__ == '__main__':
    unittest.main()
