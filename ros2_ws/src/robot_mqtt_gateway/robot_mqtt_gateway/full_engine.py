"""FULL profile on the durable MQTT v2 transport/journal machinery.

MOVE_TO_POINT needs the Backend's 50 ms renewal (lost after 2 s); WAIT runs in the Gateway and the
non-motion effects in robot_agent_effects. One execution at a time, whatever its kind.
"""

import json

from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.engine import Engine
from robot_mqtt_gateway.protocol import Rejected, decode

BACKEND_LEASE_SECONDS = 2.0


class FullEngine(Engine):
    validate = staticmethod(full_protocol.validate)
    message = staticmethod(full_protocol.message)
    insufficient_deadline_code = 'INSUFFICIENT_EXECUTION_DEADLINE'
    result_deadline_code = 'EXECUTION_RESULT_DEADLINE_EXCEEDED'

    def __init__(self, *args, **kwargs):
        self.backend_seen = {}
        journal = args[1] if len(args) > 1 else kwargs['journal']
        uncertain = bool(journal.rows('RECEIVED', 'IN_FLIGHT'))
        super().__init__(*args, **kwargs)
        self.topics = full_protocol.topics(self.config.topic_prefix)
        if uncertain:
            self.ros.stop(None, fault=True)

    @staticmethod
    def kind(command):
        return full_protocol.action(command).kind

    def row_kind(self, row):
        return self.kind(json.loads(row['command']))

    def required_seconds(self, command):
        return full_protocol.action(command).seconds(command['input'])

    def dispatchable(self, row=None):
        # A canceled goal's worker must exit before another goal may start.
        if row is None or self.row_kind(row) == 'navigation':
            return self.ros.ready() and self.ros.idle()
        return self.ros.local_ready(self.row_kind(row))

    def isolation_lost(self, row=None):
        # The execution's own failure latch must not relabel its actual Nav2 result.
        if row is None or self.row_kind(row) == 'navigation':
            return not self.ros.graph_ready()
        return self.row_kind(row) == 'effect' and not self.ros.effects_ready()

    def request(self, row):
        command = json.loads(row['command'])
        spec = full_protocol.action(command)
        params = {'duration_seconds': 1} if spec.kind == 'wait' else spec.parameters(command['input'])
        return dict(workflow_id=row['ros_workflow'], step_id=row['ros_step'],
                    type=command['stepType'], action=command['action'], params=params)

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
                raise Rejected('FULL_EXECUTION_BUSY_OR_FAULTED')
        super().receive(topic, raw, qos, retained, epoch)
        if topic == self.topics['COMMAND']:
            row = self.journal.get(value['commandId'])
            if row and row['state'] == 'RECEIVED' and self.journal.canceled(row['id']):
                # Never dispatched, so there is nothing to revoke.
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
        # FullRos only latches a navigation fault when this row owns the navigation execution.
        self.ros.stop(row['ros_step'], fault=True)
        super().failure(row, code)

    def fence_pending(self):
        super().fence_pending()
        for row in self.journal.rows('RECEIVED', 'IN_FLIGHT'):
            navigation = self.row_kind(row) == 'navigation'
            seen = self.backend_seen.get(row['id'])
            if navigation and (seen is None or self.monotonic() - seen >= BACKEND_LEASE_SECONDS):
                self.failure(row, 'BACKEND_EXECUTION_LEASE_LOST')
            elif row['state'] == 'IN_FLIGHT':
                began = self.started.get(row['id'])
                timeout = self.required_seconds(json.loads(row['command']))
                if began is None or self.monotonic() - began >= timeout:
                    self.failure(row, 'NAVIGATION_EXECUTION_TIMEOUT' if navigation else 'EXECUTION_TIMEOUT')

    def success_output(self, row, value):
        command = json.loads(row['command'])
        spec = full_protocol.action(command)
        if value['error'] is not None:
            raise Rejected('INVALID_ROS_SUCCESS')
        if spec.kind == 'wait':
            return Engine.success_output(self, row, value)
        # Navigation and (already compacted) effect outputs must match the command's own action exactly.
        full_protocol.OUTPUTS[command['action']](value['output'])
        return value['output']

    def bounded(self, result):
        """Compact an effect's detailed output before the 4096-byte envelope; an unusable result fails the step."""
        try:
            rows = [r for r in self.journal.rows('IN_FLIGHT') if r['ros_step'] == result['step_id']]
            if rows and result['status'] == 'SUCCEEDED':
                command = json.loads(rows[0]['command'])
                if self.kind(command) == 'effect':
                    result = dict(result, output=full_protocol.compact(command, result['output']))
            return full_protocol.canonical(result)
        except (Rejected, KeyError, TypeError):
            return full_protocol.canonical(dict(workflow_id=result.get('workflow_id'), step_id=result.get('step_id'),
                                                status='FAILED', output={}, error='INVALID_EFFECT_RESULT'))

    def tick(self):
        super().tick()
        if self.closed:
            return
        result = self.ros.poll()
        if isinstance(result, dict):
            self.ros_result(self.bounded(result))
        rows = self.journal.rows('IN_FLIGHT')
        if rows and self.row_kind(rows[0]) == 'navigation':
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
