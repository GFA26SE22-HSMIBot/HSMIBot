"""Opt-in navigation on the durable MQTT v1 transport/journal machinery."""

import json

from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.engine import Engine
from robot_mqtt_gateway.protocol import Rejected, decode

BACKEND_LEASE_SECONDS = 2.0


class FullEngine(Engine):
    validate = staticmethod(full_protocol.validate)
    message = staticmethod(full_protocol.message)
    insufficient_deadline_code = 'INSUFFICIENT_NAVIGATION_DEADLINE'
    result_deadline_code = 'NAVIGATION_RESULT_DEADLINE_EXCEEDED'

    def __init__(self, *args, **kwargs):
        self.backend_seen = {}
        journal = args[1] if len(args) > 1 else kwargs['journal']
        uncertain = bool(journal.rows('RECEIVED', 'IN_FLIGHT'))
        super().__init__(*args, **kwargs)
        self.topics = full_protocol.topics(self.config.topic_prefix)
        if uncertain:
            self.ros.stop(None, fault=True)

    def required_seconds(self, command):
        return command['input']['timeout_seconds']

    def dispatchable(self):
        # A canceled goal's worker must exit before another goal may start.
        return self.ros.ready() and self.ros.idle()

    def isolation_lost(self):
        # The execution's own failure latch must not relabel its actual Nav2 result.
        return not self.ros.graph_ready()

    def request(self, row):
        return dict(workflow_id=row['ros_workflow'], step_id=row['ros_step'],
                    type='NAVIGATE', action='MOVE_TO_POINT',
                    params=full_protocol.parameters(json.loads(row['command'])['input']))

    def receive(self, topic, raw, qos, retained, epoch):
        arrived = self.monotonic()
        # Expiry wins over a delayed duplicate: never resume interrupted motion.
        self.fence_pending()
        if topic == self.topics['CANCEL']:
            self.cancel(raw, qos, retained)
            return
        if topic == self.topics['COMMAND']:
            value = self.validate(decode(raw), 'COMMAND')
            old = self.journal.get(value['commandId'])
            if not old and (self.ros.faulted or self.journal.rows('RECEIVED', 'IN_FLIGHT')):
                raise Rejected('FULL_NAVIGATION_BUSY_OR_FAULTED')
        super().receive(topic, raw, qos, retained, epoch)
        if topic == self.topics['COMMAND']:
            row = self.journal.get(value['commandId'])
            if row and row['state'] == 'RECEIVED' and self.journal.canceled(row['id']):
                # Never dispatched, so there is no motion to revoke.
                Engine.failure(self, row, full_protocol.CANCELED_BY_BACKEND)
            elif row and row['state'] in ('RECEIVED', 'IN_FLIGHT'):
                # Persistence/ACK latency must not manufacture fresher authority.
                self.backend_seen[row['id']] = arrived

    def cancel(self, raw, qos, retained):
        # Stopping is always permitted: no authority, epoch or renewal check.
        if self.closed:
            raise Rejected('GATEWAY_CLOSED')
        if qos != 1 or retained:
            raise Rejected('QOS_OR_RETAIN_REJECTED')
        value = full_protocol.validate_cancel(decode(raw))
        self.journal.cancel(value)  # Commit the tombstone BEFORE inbound MQTT PUBACK.
        row = self.journal.get(value['commandId'])
        if row is None or row['state'] not in ('RECEIVED', 'IN_FLIGHT'):
            return  # unknown yet, or terminal: the cached result is replayed as usual
        with self.transport.gate:
            self.ros.cancel(row['ros_step'])  # revoke motor authority before persistence
            Engine.failure(self, row, full_protocol.CANCELED_BY_BACKEND)
            self.started.pop(row['id'], None)
            self.backend_seen.pop(row['id'], None)

    def failure(self, row, code):
        # Revoke physical authority first, even if durable failure recording fails.
        self.ros.stop(row['ros_step'], fault=True)
        super().failure(row, code)

    def fence_pending(self):
        super().fence_pending()
        for row in self.journal.rows('RECEIVED', 'IN_FLIGHT'):
            seen = self.backend_seen.get(row['id'])
            if seen is None or self.monotonic() - seen >= BACKEND_LEASE_SECONDS:
                self.failure(row, 'BACKEND_EXECUTION_LEASE_LOST')
            elif row['state'] == 'IN_FLIGHT':
                began = self.started.get(row['id'])
                timeout = self.required_seconds(json.loads(row['command']))
                if began is None or self.monotonic() - began >= timeout:
                    self.failure(row, 'NAVIGATION_EXECUTION_TIMEOUT')

    def success_output(self, row, value):
        if value['output'] != {'action': 'MOVE_TO_POINT'} or value['error'] is not None:
            raise Rejected('INVALID_NAVIGATION_SUCCESS')
        return value['output']

    def tick(self):
        super().tick()
        if self.closed:
            return
        result = self.ros.poll()
        if result is not None:
            self.ros_result(full_protocol.canonical(result))
        rows = self.journal.rows('IN_FLIGHT')
        if rows:
            row = rows[0]
            # Recheck after result processing and before issuing any motor lease.
            with self.transport.gate:
                self.fence_pending()
                if self.journal.get(row['id'])['state'] == 'IN_FLIGHT':
                    left = BACKEND_LEASE_SECONDS - (self.monotonic() - self.backend_seen[row['id']])
                    self.ros.renew(row['ros_step'], left)

    def close(self):
        self.closed = True
        self.ros.stop(None, fault=True)
