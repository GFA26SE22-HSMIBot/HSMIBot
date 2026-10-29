"""Serialized WAIT bridge state machine. Injected transports make offline tests real."""

from collections import Counter
from decimal import Decimal
import json
import time

from robot_mqtt_gateway.protocol import (
    Rejected, canonical, decode, instant, message, topics, validate,
)

SESSION_SECONDS = 86400


class Engine:
    validate = staticmethod(validate)
    message = staticmethod(message)
    insufficient_deadline_code = 'INSUFFICIENT_WAIT_DEADLINE'
    result_deadline_code = 'WAIT_RESULT_DEADLINE_EXCEEDED'

    def required_seconds(self, command):
        return 1

    def request(self, row):
        return dict(workflow_id=row['ros_workflow'], step_id=row['ros_step'],
                    type='CONDITION', action='WAIT', params={'duration_seconds': 1})

    def dispatchable(self, row=None):
        return self.ros.ready()

    def isolation_lost(self, row=None):
        return not self.ros.ready()

    def success_output(self, row, value):
        out = value['output']
        if (not isinstance(out, dict) or set(out) != {'action', 'duration_seconds', 'reason'} or
                out['action'] != 'WAIT' or type(out['duration_seconds']) is not int or
                out['duration_seconds'] != 1 or out['reason'] != 'DELAY' or value['error'] is not None):
            raise Rejected('INVALID_ROS_SUCCESS')
        began = self.started.get(row['id'])
        if began is None or self.monotonic() - began < 1.0:
            raise Rejected('PREMATURE_WAIT_SUCCESS')
        return {'duration_seconds': 1}

    def __init__(self, config, journal, transport, ros, authority,
                 clock=time.time, monotonic=time.monotonic):
        self.config, self.journal, self.transport, self.ros = config, journal, transport, ros
        self.authority, self.clock, self.monotonic = authority, clock, monotonic
        self.topics = topics(config.topic_prefix)
        self.diagnostics = Counter()
        self.started = {}
        self.receipt_epochs = {}
        self.connection_epoch = transport.epoch
        self.closed = False
        self.clock_origin = (clock(), monotonic())
        # Receipt without result is ambiguous even if the last process crashed
        # before ROS publication. Availability is sacrificed to prevent replay.
        for row in journal.rows('RECEIVED', 'IN_FLIGHT'):
            if self.now() < Decimal(row['deadline']):
                self.failure(row, 'GATEWAY_RESTART_EXECUTION_UNCERTAIN')
            else:
                journal.mark(row['id'], 'REVIEW')

    def now(self):
        return Decimal(str(self.clock()))

    def note(self, code):
        # Fixed codes only; no payloads, credentials, broker errors or ROS errors.
        self.diagnostics[code] = min(self.diagnostics[code] + 1, 2147483647)

    def clock_consistent(self):
        wall, mono = self.clock_origin
        return abs((self.clock() - wall) - (self.monotonic() - mono)) <= 0.5

    def failure(self, row, code):
        if self.now() >= Decimal(row['deadline']):
            self.journal.mark(row['id'], 'REVIEW')
            return
        command = json.loads(row['command'])
        self.journal.result(row['id'], self.message(command, 'STEP_RESULT',
                            status='FAILED', output=None, error=code))

    def publish(self, kind, value):
        return self.transport.publish(self.topics[kind], canonical(value))

    def receive(self, topic, raw, qos, retained, epoch):
        if self.closed:
            raise Rejected('GATEWAY_CLOSED')
        if not self.transport.active(epoch):
            raise Rejected('STALE_MQTT_CONNECTION')
        if qos != 1 or retained:
            raise Rejected('QOS_OR_RETAIN_REJECTED')
        if not self.authority.permits():
            raise Rejected('AUTHORITY_REVIEW_EXPIRED')
        kind = next((kind for kind in ('COMMAND', 'RESULT_ACK') if self.topics[kind] == topic), None)
        if kind is None:
            raise Rejected('UNAUTHORIZED_TOPIC')
        value = self.validate(decode(raw), kind)
        if kind == 'RESULT_ACK':
            self.journal.acknowledge(value)  # Commit BEFORE inbound MQTT PUBACK.
            return
        expected = self.config.expected_command_ids
        if expected is not None and [value[key] for key in ('commandId', 'missionId', 'missionStepId')] != expected:
            raise Rejected('COMMAND_OUTSIDE_C8_SCOPE')
        old = self.journal.get(value['commandId'])
        if not old and (self.now() >= instant(value['expiresAt']) or not self.clock_consistent()):
            raise Rejected('EXPIRED_COMMAND_OR_CLOCK_JUMP')
        row, new = self.journal.accept(value)  # Commit BEFORE COMMAND_ACK/ROS.
        if new:
            self.receipt_epochs[row['id']] = epoch
        ack_sent = self.publish('COMMAND_ACK', self.message(value, 'COMMAND_ACK', status='RECEIVED'))
        if not new:
            # DUP flag and MQTT packet/client IDs have no role in idempotency.
            if row['result'] and self.now() <= Decimal(row['deadline']) + SESSION_SECONDS:
                self.publish('STEP_RESULT', json.loads(row['result']))
            return
        if not ack_sent:
            self.failure(row, 'COMMAND_ACK_DELIVERY_UNCERTAIN')
            return
        if instant(value['expiresAt']) - self.now() <= self.required_seconds(value) + self.config.transit_margin_seconds:
            self.failure(row, self.insufficient_deadline_code)

    def pump(self, maximum=16):
        """MQTT network callbacks only enqueue; all SQLite/ROS mutations occur here."""
        for _ in range(maximum):
            event = self.transport.pop()
            if event is None:
                break
            topic, payload, qos, retain, mid, epoch = event
            try:
                self.receive(topic, payload, qos, retain, epoch)
            except Rejected as exc:
                self.note(exc.args[0])
            # Storage or unexpected failures propagate: do NOT PUBACK lost work.
            self.transport.ack(mid, qos, epoch)

    def tick(self):
        if self.closed:
            return
        self.fence_pending()
        self.pump()
        for row in self.journal.rows('IN_FLIGHT'):
            if Decimal(row['deadline']) - self.now() <= self.config.transit_margin_seconds:
                self.failure(row, self.result_deadline_code)
                self.started.pop(row['id'], None)
        inflight = self.journal.rows('IN_FLIGHT')
        for row in self.journal.rows('RECEIVED', limit=16):
            required = self.required_seconds(json.loads(row['command']))
            remaining = Decimal(row['deadline']) - self.now()
            if remaining <= required + self.config.transit_margin_seconds:
                self.failure(row, self.insufficient_deadline_code)
                continue
            if (inflight or not self.transport.ready or not self.authority.permits() or
                    not self.clock_consistent() or not self.dispatchable(row)):
                continue
            # Recheck the deadline after ROS graph observation, immediately before
            # the irreversible durable intent. Never retry this ROS publication.
            if Decimal(row['deadline']) - self.now() <= required + self.config.transit_margin_seconds:
                self.failure(row, self.insufficient_deadline_code)
                continue
            self.journal.mark_dispatch(row['id'])
            # FULL synchronous commit can itself consume deadline budget or race
            # with a disconnect/revocation. Fence again after the commit.
            with self.transport.gate:
                if (Decimal(row['deadline']) - self.now() <= required + self.config.transit_margin_seconds or
                        not self.transport.active(self.receipt_epochs.get(row['id'])) or
                        not self.authority.permits() or not self.clock_consistent()):
                    self.failure(row, 'DISPATCH_FENCED_AFTER_DURABLE_INTENT')
                    break
                self.started[row['id']] = self.monotonic()
                try:
                    self.ros.dispatch(self.request(row))
                except Exception:
                    self.failure(row, 'ROS_PUBLICATION_UNCERTAIN')
                    self.started.pop(row['id'], None)
            break
        self.retry_results()

    def fence_pending(self):
        """A reconnect never revives work whose execution became uncertain."""
        lost = not self.transport.ready or self.transport.epoch != self.connection_epoch
        self.connection_epoch = self.transport.epoch
        rows = self.journal.rows('RECEIVED', 'IN_FLIGHT')
        for row in rows:
            code = None
            if lost:
                code = 'MQTT_DELIVERY_UNCERTAIN'
            elif not self.authority.permits() or not self.clock_consistent():
                code = 'EXECUTION_AUTHORITY_OR_CLOCK_LOST'
            elif row['state'] == 'IN_FLIGHT' and self.isolation_lost(row):
                code = 'ROS_GRAPH_ISOLATION_LOST'
            if code:
                self.failure(row, code)
                self.started.pop(row['id'], None)

    def ros_result(self, raw):
        # Serialize result commit against MQTT disconnect/reconnect callbacks.
        with self.transport.gate:
            return self._ros_result(raw)

    def _ros_result(self, raw):
        if self.closed:
            return
        self.fence_pending()
        try:
            value = decode(raw)
            if set(value) != {'workflow_id', 'step_id', 'status', 'output', 'error'}:
                raise Rejected('INVALID_ROS_RESULT')
            rows = self.journal.rows('IN_FLIGHT')
            row = next((row for row in rows if row['ros_step'] == value['step_id'] and
                        row['ros_workflow'] == value['workflow_id']), None)
            if row is None:
                raise Rejected('UNOWNED_OR_DUPLICATE_ROS_RESULT')
            if self.isolation_lost(row):
                raise Rejected('ROS_GRAPH_ISOLATION_LOST')
            if self.now() >= Decimal(row['deadline']):
                self.journal.mark(row['id'], 'REVIEW')
                raise Rejected('EXPIRED_ROS_RESULT')
            if value['status'] == 'SUCCEEDED':
                output = self.success_output(row, value)
                command = json.loads(row['command'])
                self.journal.result(row['id'], self.message(command, 'STEP_RESULT', status='SUCCEEDED',
                                    output=output, error=None))
            elif (value['status'] == 'FAILED' and isinstance(value['error'], str) and
                  value['error'].strip() and isinstance(value['output'], dict)):
                # The wire failure shape has output:null and a 256-code-point
                # error bound. Preserve the actual isolated Agent's error text;
                # it is never printed in operational diagnostics.
                self.failure(row, value['error'].strip()[:256])
            else:
                raise Rejected('INVALID_ROS_RESULT')
            self.started.pop(row['id'], None)
            return value
        except Rejected as exc:
            self.note(exc.args[0])

    def retry_results(self):
        for row in self.journal.due_results(self.clock()):
            now = self.now()
            if now > Decimal(row['deadline']) + SESSION_SECONDS:
                self.journal.mark(row['id'], 'UNCONFIRMED')
                self.note('RESULT_ACK_WINDOW_EXHAUSTED')
                continue
            if self.transport.ready and self.clock() >= row['next_retry']:
                self.publish('STEP_RESULT', json.loads(row['result']))
                self.journal.attempted(row['id'], self.clock())

    def close(self):
        self.closed = True  # No new dispatch; journal intent survives shutdown.
