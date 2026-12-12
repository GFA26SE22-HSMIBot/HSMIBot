"""Offline fixtures: fake clock, MQTT and ROS; no broker/runtime/device access."""

from dataclasses import replace
from datetime import datetime, timezone
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import threading
import unittest

from robot_mqtt_gateway.config import Config
from robot_mqtt_gateway.journal import Journal
from robot_mqtt_gateway.protocol import canonical, topics

ROOT = Path(__file__).resolve().parents[4]


class Clock:
    def __init__(self):
        self.wall, self.mono = 1800000000.0, 100.0

    def advance(self, seconds):
        self.wall += seconds
        self.mono += seconds


def command(clock, **changes):
    result = dict(schemaVersion=2, type='COMMAND', robotId='hsmibot', commandId=1,
                  missionId=2, missionStepId=3, stepType='CONDITION', action='WAIT',
                  input={'duration_seconds': 1},
                  expiresAt=datetime.fromtimestamp(clock.wall + 30, timezone.utc).isoformat().replace('+00:00', 'Z'))
    result.update(changes)
    return result


def result_ack(value):
    return {**{key: value[key] for key in ('schemaVersion', 'robotId', 'commandId', 'missionId', 'missionStepId')},
            'type': 'RESULT_ACK', 'status': 'ACCEPTED'}


class Transport:
    def __init__(self):
        self.ready, self.epoch = True, 1
        self.gate = threading.RLock()
        self.publications, self.acknowledgements, self.events = [], [], []

    def active(self, epoch):
        return self.ready and epoch == self.epoch

    def publish(self, topic, payload):
        if not self.ready:
            return False
        self.publications.append((topic, json.loads(payload)))
        return True

    def pop(self):
        return self.events.pop(0) if self.events else None

    def ack(self, mid, qos, epoch):
        if self.active(epoch):
            self.acknowledgements.append((mid, qos))


class Ros:
    def __init__(self):
        self.is_ready, self.requests = True, []
        self.active = self.nav_result = self.obstacle = self.patrol = None
        self.teleop_ticks = self.teleop_stops = 0

    def ready(self):
        return self.is_ready

    def idle(self):
        return True

    def teleop_tick(self):
        self.teleop_ticks += 1

    def mapping_tick(self):
        pass

    def stop_teleop(self):
        self.teleop_stops += 1

    def graph_ready(self):
        return self.is_ready

    def dispatch(self, value):
        self.requests.append(value)
        if value['action'] == 'MOVE_TO_POINT':
            self.active = value


class GatewayCase(unittest.TestCase):
    def setUp(self):
        from robot_mqtt_gateway.engine import Engine
        self.temp = tempfile.TemporaryDirectory(prefix='mqtt-offline-')
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.directory.chmod(0o700)
        self.config = Config(True, 'broker.staging.example', 8883, str(self.directory/'ca.pem'),
            'hsmibot-robot', str(self.directory/'password'), 'hsmibot-robot',
            'hsmibot/v2', str(self.directory), str(self.directory/'review.json'))
        self.clock, self.transport, self.ros = Clock(), Transport(), Ros()
        self.authority = SimpleNamespace(permits=lambda: True)
        self.journal = Journal(self.config)
        self.addCleanup(lambda: self.journal.close())
        self.engine = Engine(self.config, self.journal, self.transport, self.ros, self.authority,
                             clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        self.cmd = command(self.clock)
        self.topics = topics(self.config.topic_prefix)

    def receive(self, value=None, kind='COMMAND', **changes):
        args = dict(topic=self.topics[kind], raw=canonical(value if value is not None else self.cmd),
                    qos=1, retained=False, epoch=self.transport.epoch)
        args.update(changes)
        return self.engine.receive(**args)

    def dispatch(self):
        self.receive()
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)
        return self.ros.requests[0]

    def success(self, value=None):
        request = value if value is not None else self.ros.requests[-1]
        return dict(workflow_id=request['workflow_id'], step_id=request['step_id'], status='SUCCEEDED',
                    output=dict(action='WAIT', duration_seconds=1, reason='DELAY'), error=None)

    def complete(self):
        self.dispatch()
        self.clock.advance(1)
        self.engine.ros_result(canonical(self.success()))
        self.engine.tick()
        return self.journal.get(1)

    def reopen(self):
        from robot_mqtt_gateway.engine import Engine
        self.journal.close()
        self.journal = Journal(self.config)
        self.engine = Engine(self.config, self.journal, self.transport, self.ros, self.authority,
                             clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)

    def published(self, kind):
        return [value for topic, value in self.transport.publications if topic == self.topics[kind]]
