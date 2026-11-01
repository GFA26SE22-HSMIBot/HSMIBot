"""Simulation-only FULL helpers. Inactive unless HSMIBOT_EXECUTION_MODE=simulation.

REAL_ROBOT never imports these paths: callers gate on execution_mode().
Loopback is not a second Agent. It only replaces the MQTT socket so WAIT and
MOVE_TO_POINT still go through FullEngine / FullRos / Nav2.
"""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import queue
import threading

from robot_mqtt_gateway.full_ros import execution_mode


def maybe_seed_snapshot(runtime):
    path = os.environ.get('HSMIBOT_SIM_CONFIG_SNAPSHOT')
    if execution_mode() != 'simulation' or not path or getattr(runtime, 'active', None) is not None:
        return
    from robot_agent.configuration import AppliedConfiguration
    from robot_mqtt_gateway.config_sync import pending
    raw = Path(path).read_bytes()
    document = json.loads(raw)
    request = dict(
        schemaVersion=1, robotId=document['robotId'], requestId=document['requestId'],
        configVersion=document['configVersion'],
        snapshotSha256=hashlib.sha256(raw).hexdigest(), status='PENDING_SYNC')
    prepared = AppliedConfiguration(raw, pending(request, document['robotId']), runtime.map())
    runtime.apply(prepared, lambda: True)
    print('SIM_CONFIG_SEEDED configVersion=%s' % document['configVersion'], flush=True)


class LoopbackTransport:
    """File inbox that speaks the FULL transport contract. No broker, no TLS."""

    def __init__(self, config):
        from robot_mqtt_gateway import full_protocol
        self.config = config
        self.topics = full_protocol.topics(config.topic_prefix)
        self.config_topic = config.topic_prefix + '/config-sync/requests'
        self.topics['CONFIG_SYNC'] = self.config_topic
        self.events = queue.Queue()
        self.gate = threading.RLock()
        self.ready = False
        self.epoch = 1
        self._mid = 1
        self.publications = []
        self.inbox = Path(os.environ.get('HSMIBOT_SIM_MQTT_DIR', '/tmp/hsmibot-sim-mqtt'))
        self.inbox.mkdir(parents=True, exist_ok=True)
        (self.inbox / 'out').mkdir(exist_ok=True)

    def start(self):
        self.ready = True
        print('SIM_MQTT_LOOPBACK inbox=%s' % self.inbox, flush=True)

    def active(self, epoch):
        return self.ready and epoch == self.epoch

    def pop_config(self):
        return None

    def _ingest(self):
        for path in sorted(self.inbox.glob('in-*.json')):
            try:
                payload = path.read_bytes()
                kind = json.loads(payload).get('type')
                topic = { 'COMMAND': self.topics['COMMAND'], 'RESULT_ACK': self.topics['RESULT_ACK'],
                          'CANCEL': self.topics['CANCEL'] }.get(kind)
                if topic is None:
                    path.unlink()
                    continue
                with self.gate:
                    mid = self._mid
                    self._mid += 1
                self.events.put((topic, payload, 1, False, mid, self.epoch))
            except (OSError, ValueError, TypeError):
                pass
            try:
                path.unlink()
            except OSError:
                pass

    def pop(self):
        if not self.ready:
            return None
        self._ingest()
        try:
            return self.events.get_nowait()
        except queue.Empty:
            return None

    def ack(self, mid, qos, epoch):
        return None

    def publish(self, topic, payload):
        from robot_mqtt_gateway.protocol import Rejected, decode
        if topic not in (self.topics['COMMAND_ACK'], self.topics['STEP_RESULT']):
            raise Rejected('UNAUTHORIZED_PUBLICATION_TOPIC')
        with self.gate:
            if not self.ready:
                return False
            self.publications.append((topic, payload))
            name = 'ack' if topic == self.topics['COMMAND_ACK'] else 'result'
            raw = payload if isinstance(payload, (bytes, bytearray)) else payload.encode('utf-8')
            target = self.inbox / 'out' / ('%s-%s.json' % (name, hashlib.sha256(raw).hexdigest()[:12]))
            target.write_bytes(raw)
            if topic == self.topics['STEP_RESULT']:
                value = decode(payload)
                ack = {key: value[key] for key in (
                    'schemaVersion', 'robotId', 'commandId', 'missionId', 'missionStepId')}
                ack.update(type='RESULT_ACK', status='ACCEPTED')
                body = json.dumps(ack, separators=(',', ':')).encode()
                mid = self._mid
                self._mid += 1
                self.events.put((self.topics['RESULT_ACK'], body, 1, False, mid, self.epoch))
            return True

    def close(self):
        with self.gate:
            self.ready = False


def maybe_loopback(config):
    if execution_mode() == 'simulation' and os.environ.get('HSMIBOT_SIM_MQTT_LOOPBACK') == '1':
        return LoopbackTransport(config)
    return None
