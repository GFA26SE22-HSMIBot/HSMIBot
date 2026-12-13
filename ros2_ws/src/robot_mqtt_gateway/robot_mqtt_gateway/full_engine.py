"""FULL profile on the durable MQTT v2 transport/journal machinery.

The Backend sends a Mission's Robot steps together in one WORKFLOW message. They are queued in the
journal and run one at a time in order; each reports its own STEP_RESULT. A failed step stops the rest
of that Mission. WAIT runs in the Gateway, MOVE_TO_POINT through Nav2 (bounded by its timeout) and the
non-motion effects in robot_agent_effects. PATROL_ZONE is one step that drives each leg through Nav2 and runs
its stop effects in robot_agent_effects, one at a time. A failed navigation stops its own Mission only: the
next Mission clears the latch once Nav2 is idle.
"""

from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
import json
from datetime import datetime, timezone

from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.engine import Engine
from robot_mqtt_gateway.mission_preparation import MissionPreparation, PREPARATION_SECONDS
from robot_mqtt_gateway.protocol import Rejected, canonical, decode, instant

# Recent OPERATION requestIds; a broker redelivery inside the 10 s window re-sends the original ACK.
OPERATION_ACK_CACHE = 128
# Brief DDS/graph_ready flaps under Nav2 load must not abort a healthy Mission as
# ROS_GRAPH_ISOLATION_LOST (which then fences the Gateway until a relaunch).
ISOLATION_GRACE_SECONDS = 1.0


def observed(wall):
    return datetime.fromtimestamp(wall, timezone.utc).isoformat(timespec='milliseconds').replace('+00:00', 'Z')


class FullEngine(Engine):
    validate = staticmethod(full_protocol.validate)
    message = staticmethod(full_protocol.message)
    insufficient_deadline_code = 'INSUFFICIENT_EXECUTION_DEADLINE'
    result_deadline_code = 'EXECUTION_RESULT_DEADLINE_EXCEEDED'

    def __init__(self, *args, **kwargs):
        journal = args[1] if len(args) > 1 else kwargs['journal']
        uncertain = bool(journal.rows('RECEIVED', 'IN_FLIGHT'))
        self.mission_preparation = None
        self.prepared_command = None
        super().__init__(*args, **kwargs)
        self.topics = full_protocol.topics(self.config.topic_prefix)
        self.operation_acks = OrderedDict()
        self.location_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='localization')
        self.mission_map = self.prepared_mission = None
        self.preparation_alerts = {}
        self.abandoned_match = None
        self.alert_location = None
        self.alert_location_interrupted = False
        self._isolation_since = {}
        if uncertain:
            self.ros.stop(None, fault=True)

    @staticmethod
    def kind(command):
        return full_protocol.action(command).kind

    def row_kind(self, row):
        return self.kind(json.loads(row['command']))

    def required_seconds(self, command):
        return full_protocol.action(command).seconds(command['input'])

    def _patrol_needs_effects(self, row):
        """Match FullRos._dispatch: dwell-only PATROL_ZONE never touches robot_agent_effects."""
        command = json.loads(row['command'])
        return (self.kind(command) == 'patrol'
                and not full_protocol.patrol_dwell_only(command.get('input') or {}))

    def dispatchable(self, row=None):
        # Strict workflow order: only the oldest queued step may start, never a later one that happens to be ready.
        oldest = self.journal.rows('RECEIVED', limit=1)
        if row is not None and (not oldest or oldest[0]['id'] != row['id']):
            return False
        if row is not None and self.mission_map is not None and self.mission_map[0] == row['workflow']:
            if not self._prepare_mission(row):
                return False
        # A canceled goal's worker must exit before another goal may start.
        kind = None if row is None else self.row_kind(row)
        if kind in (None, 'navigation', 'patrol'):
            ready = (self.ros.ready() and self.ros.idle()
                     and (row is None or not self._patrol_needs_effects(row) or self.ros.effects_ready()))
        else:
            ready = self.ros.local_ready(kind)
        if not ready and row is not None and self.prepared_command is not None and self.prepared_command.command_id == row['id']:
            self.failure(row, 'NAVIGATION_NOT_READY')
        return ready

    def _emergency_pending(self):
        alarm = getattr(self.transport, 'fire_alarm', None)
        return alarm is not None and alarm.blocks_mission()

    def _prepare_mission(self, row):
        if self.prepared_mission == row['workflow']:
            return True
        if self._emergency_pending():
            self.failure(row, 'LOCALIZATION_EMERGENCY_ACTIVE')
            return False
        if self.mission_preparation is None:
            self.mission_preparation = MissionPreparation(
                row['workflow'], row['id'], self.mission_map[1], self.ros,
                self.location_worker, self.monotonic())
        now = self.monotonic()
        if (self.alert_location is not None or self._match_still_running()) and now < self.mission_preparation.deadline:
            return False
        try:
            if not self.mission_preparation.poll(now):
                return False
        except Rejected as exc:
            self.failure(row, exc.args[0])
            return False
        except Exception:
            self.failure(row, 'NAVIGATION_NOT_READY')
            return False
        self.prepared_mission = row['workflow']
        self.prepared_command = self.mission_preparation
        self._finish_preparation()
        return True

    def _match_still_running(self):
        if self.abandoned_match is not None and not self.abandoned_match.done():
            return True
        self.abandoned_match = None
        return False

    def _finish_preparation(self):
        pending = self.mission_preparation
        if pending is None:
            return
        self.mission_preparation = None
        pending.close()
        if pending.work is not None and not pending.work.done():
            self.abandoned_match = pending.work
        for identity, (event_at, expires) in self.preparation_alerts.items():
            try:
                if self.now() >= expires:
                    raise Rejected('REQUEST_EXPIRED')
                if pending.pose is None:
                    raise Rejected('ALERT_POSITION_CHANGED_OR_UNKNOWN')
                result = self.ros.finish_alert_location(
                    pending.local, pending.pose, 'AMCL', min(event_at, pending.since))
            except Rejected as exc:
                self._send_operation_ack(identity, False, exc.args[0])
            except Exception:
                self._send_operation_ack(identity, False, 'NOT_READY')
            else:
                self._send_operation_ack(identity, True, 'ALERT_LOCATION_RESOLVED', result)
        self.preparation_alerts.clear()

    def before_dispatch(self, row):
        if self.mission_map is None or self.mission_map[0] != row['workflow']:
            return None
        if self.prepared_mission != row['workflow']:
            return 'LOCALIZATION_UNCERTAIN'
        prepared = self.prepared_command
        first = prepared is not None and prepared.command_id == row['id']
        try:
            if not first:
                self.ros.mission_local_map(self.mission_map[1])
                return None
            if self._emergency_pending():
                return 'LOCALIZATION_EMERGENCY_ACTIVE'
            current = self.ros.check_mission_map(prepared.identity)
        except Rejected as exc:
            return exc.args[0]
        if current.record != prepared.local.record:
            return 'LOCALIZATION_MAP_MISMATCH'
        if self.ros.localization.stationary_through(prepared.since) is None or not self.ros.ready():
            return 'LOCALIZATION_UNCERTAIN'
        self.prepared_command = None
        return None

    def isolation_lost(self, row=None):
        # The execution's own failure latch must not relabel its actual Nav2 result.
        kind = None if row is None else self.row_kind(row)
        if kind in (None, 'navigation', 'patrol'):
            # Dwell-only patrol must not die when effects ownership flaps under Nav2 load.
            lost = (not self.ros.graph_ready()
                    or (row is not None and self._patrol_needs_effects(row) and not self.ros.effects_ready()))
        else:
            lost = kind == 'effect' and not self.ros.effects_ready()
        key = None if row is None else row['id']
        if not lost:
            self._isolation_since.pop(key, None)
            return False
        now = self.monotonic()
        started = self._isolation_since.get(key)
        if started is None:
            self._isolation_since[key] = now
            return False
        return now - started >= ISOLATION_GRACE_SECONDS

    def isolation_failure_code(self, row):
        # CANCEL commits its tombstone before acquiring the transport gate; a concurrent fence must
        # keep CANCELED_BY_BACKEND so Backend can finish CANCELLED instead of waiting on graph loss.
        if self.journal.canceled(row['id']):
            return full_protocol.CANCELED_BY_BACKEND
        return 'ROS_GRAPH_ISOLATION_LOST'

    def request(self, row):
        command = json.loads(row['command'])
        spec = full_protocol.action(command)
        params = ({'duration_seconds': command['input']['duration_seconds']} if spec.kind == 'wait'
                  else spec.parameters(command['input']))
        return dict(workflow_id=row['ros_workflow'], step_id=row['ros_step'],
                    type=command['stepType'], action=command['action'], params=params)

    def receive(self, topic, raw, qos, retained, epoch):
        if topic == self.topics['TELEOP']:
            if self.closed or not self.transport.active(epoch):
                raise Rejected('STALE_MQTT_CONNECTION')
            if qos != 1 or retained:
                raise Rejected('QOS_OR_RETAIN_REJECTED')
            value = None
            try:
                value = full_protocol.validate_teleop(decode(raw), self.now())
                moving = value['linear']['x'] != 0 or value['angular']['z'] != 0
                if moving and (not self.authority.permits() or not self.clock_consistent()):
                    raise Rejected('EXECUTION_AUTHORITY_OR_CLOCK_LOST')
                if moving and self.mission_map is not None and self.journal.rows('RECEIVED', 'IN_FLIGHT'):
                    raise Rejected('ROBOT_BUSY')
                status = self.ros.teleop(value)
                if not moving:
                    self._stop_mission_preparation()
                self._teleop_ack(value, True, status)
            except Rejected as exc:
                if isinstance(value, dict):
                    self._teleop_ack(value, False, exc.args[0])
                raise
            return
        if topic == self.topics['OPERATION']:
            if self.closed or not self.transport.active(epoch):
                raise Rejected('STALE_MQTT_CONNECTION')
            if qos != 1 or retained:
                raise Rejected('QOS_OR_RETAIN_REJECTED')
            self._operation(raw)
            return
        if topic == self.topics['COMMAND']:
            envelope = decode(raw, limit=full_protocol.WORKFLOW_MAX_BYTES)
            if envelope.get('type') == 'WORKFLOW':
                # Validate every step before queuing any of them: all or nothing.
                commands = full_protocol.workflow_commands(envelope)
                mission_id, mission_map = envelope['missionId'], envelope.get('missionMap')
                known = self.mission_map is not None and self.mission_map[0] == mission_id
                if known and self.mission_map[1] != mission_map:
                    raise Rejected('INVALID_WORKFLOW')
                for command in commands:
                    ident = command['commandId']
                    previous = self.journal.get(ident)
                    self.receive_one(topic, canonical(command), qos, retained, epoch)
                    row = self.journal.get(ident)
                    if mission_map is not None and row is not None and row['state'] == 'RECEIVED':
                        self.mission_map = (mission_id, mission_map)
                        if previous is None and self.execution_bounded(command):
                            deadline = instant(command['expiresAt']) + PREPARATION_SECONDS
                            self.journal.extend_deadline(ident, deadline)
                return
        self.receive_one(topic, raw, qos, retained, epoch)

    def _stop_mission_preparation(self):
        if self.mission_map is None:
            return
        rows = self.journal.rows('RECEIVED', limit=1)
        if not rows or rows[0]['workflow'] != self.mission_map[0]:
            return
        row = rows[0]
        if self.prepared_mission != row['workflow'] or self.prepared_command is not None:
            self.failure(row, 'LOCALIZATION_STOPPED')

    def _teleop_ack(self, value, accepted, status):
        ack = dict(schemaVersion=2, type='TELEOP_ACK', robotId='hsmibot',
                   sessionId=value['sessionId'], sequence=value['sequence'], accepted=accepted,
                   status=status, acceptedAt=datetime.now(timezone.utc).isoformat().replace('+00:00', 'Z'))
        self.transport.publish(self.topics['TELEOP_ACK'], full_protocol.canonical(ack))

    def _operation(self, raw):
        """Localization and Mapping Studio operations: never while anything executes; one ACK per requestId."""
        value = decode(raw)
        identity = full_protocol.operation_identity(value)
        if identity is not None and identity[0] in self.operation_acks:
            ack = self.operation_acks[identity[0]]
            self.operation_acks.move_to_end(identity[0])
            self.transport.publish(self.topics['OPERATION_ACK'], full_protocol.canonical(ack))
            return  # a redelivery never executes again
        result = None
        try:
            full_protocol.validate_operation(value, self.now())
            alert_request = identity[1] == 'AUTO_LOCALIZE' and value['params'].get('purpose') == 'ALERT'
            if self.alert_location is not None and self.alert_location[0] == identity:
                return  # operation redelivery while the scan match is running
            if alert_request and self.mission_preparation is not None:
                if identity not in self.preparation_alerts and len(self.preparation_alerts) >= 8:
                    raise Rejected('ROBOT_BUSY')
                self.preparation_alerts.setdefault(
                    identity, (float(instant(value['params']['eventAt'])), instant(value['expiresAt'])))
                return
            if identity[1] in full_protocol.LOCALIZATION_OPERATIONS and self._match_still_running():
                raise Rejected('ROBOT_BUSY')
            if self.alert_location is not None and identity[1] in full_protocol.LOCALIZATION_OPERATIONS:
                raise Rejected('ROBOT_BUSY')
            # AUTO frontier holds an internal Teleop lease; that alone must not block Mapping Studio
            # STOP/SAVE/APPLY/ROLLBACK (mapping_operation clears the lease before Mode Manager enqueue).
            mapping_interrupt = identity[1] in (
                'STOP_MAPPING', 'SAVE_MAP', 'APPLY_MAP', 'ROLLBACK_MAP')
            auto_busy = getattr(self.ros, 'auto_mapping_only_busy', None)
            auto_only = bool(mapping_interrupt and callable(auto_busy) and auto_busy())
            if (self.journal.rows('RECEIVED', 'IN_FLIGHT') or self.ros.active is not None
                    or (not self.ros.idle() and not auto_only)):
                raise Rejected('ROBOT_BUSY')
            if not alert_request and self.ros.faulted and not self.ros.clear_fault():
                raise Rejected('GOAL_UNRESOLVED')
            if identity[1] == 'SET_INITIAL_POSE':
                params = value['params']
                status = self.ros.set_initial_pose(params, params['saveAsStart'], request_id=identity[0])
            elif identity[1] == 'CONFIRM_LOCALIZATION':
                status = self.ros.confirm_localization()
            elif identity[1] == 'AUTO_LOCALIZE':
                if not alert_request:
                    status = self.ros.auto_localize()
                else:
                    event_at = float(instant(value['params']['eventAt']))
                    local, pose, scan, since = self.ros.prepare_alert_location(event_at)
                    if pose is None:
                        work = self.location_worker.submit(self.ros._match_pose, local, scan)
                        self.alert_location = (identity, local, since, instant(value['expiresAt']), work)
                        self.alert_location_interrupted = False
                        return
                    result = self.ros.finish_alert_location(local, pose, 'AMCL', since)
                    status = 'ALERT_LOCATION_RESOLVED'
            else:
                # Asynchronous host request; the outcome arrives in telemetry `mode`.
                status = self.ros.mapping_operation(identity[1], value['params'], identity[0])
            accepted = True
        except Rejected as exc:
            status, accepted = exc.args[0], False
        except Exception:
            # An unexpected local failure is still answered; the operation is never retried.
            status, accepted = 'NOT_READY', False
        if identity is None:
            raise Rejected(status)  # no well-formed requestId to answer
        self._send_operation_ack(identity, accepted, status, result)
        if not accepted:
            raise Rejected(status)

    def _send_operation_ack(self, identity, accepted, status, result=None):
        ack = full_protocol.operation_ack(identity[0], identity[1], accepted, status, observed(self.clock()), result)
        self.operation_acks[identity[0]] = ack
        while len(self.operation_acks) > OPERATION_ACK_CACHE:
            self.operation_acks.popitem(last=False)
        self.transport.publish(self.topics['OPERATION_ACK'], full_protocol.canonical(ack))

    def _poll_alert_location(self):
        if self.alert_location is None:
            return
        identity, local, since, expires, work = self.alert_location
        if self.journal.rows('IN_FLIGHT') or not self.ros.idle() or self.ros.active is not None:
            self.alert_location_interrupted = True
        if not work.done():
            return
        self.alert_location = None
        try:
            if self.now() >= expires:
                raise Rejected('REQUEST_EXPIRED')
            if self.alert_location_interrupted:
                raise Rejected('ROBOT_BUSY')
            result = self.ros.finish_alert_location(local, work.result()[:3], 'SCAN_MATCHING', since)
        except Rejected as exc:
            self._send_operation_ack(identity, False, exc.args[0])
        except Exception:
            self._send_operation_ack(identity, False, 'NOT_READY')
        else:
            self._send_operation_ack(identity, True, 'ALERT_LOCATION_RESOLVED', result)

    def receive_one(self, topic, raw, qos, retained, epoch):
        self.fence_pending()
        if topic == self.topics['CANCEL']:
            self.cancel(raw, qos, retained)
            return
        if topic == self.topics['COMMAND']:
            value = self.validate(decode(raw), 'COMMAND')
            old = self.journal.get(value['commandId'])
            # Steps of the same Mission queue behind each other; another Mission must wait for this one.
            outstanding = self.journal.rows('RECEIVED', 'IN_FLIGHT')
            busy = any(row['workflow'] != value['missionId'] for row in outstanding)
            if not old and not outstanding and self.ros.faulted:
                self.ros.clear_fault()  # the previous Mission already failed; do not block every later demo run
            if not old and (self.ros.faulted or busy):
                raise Rejected('FULL_EXECUTION_BUSY_OR_FAULTED')
        super().receive(topic, raw, qos, retained, epoch)
        if topic == self.topics['COMMAND']:
            row = self.journal.get(value['commandId'])
            if row and row['state'] == 'RECEIVED' and self.journal.canceled(row['id']):
                # Never dispatched, so there is nothing to revoke.
                Engine.failure(self, row, full_protocol.CANCELED_BY_BACKEND)

    def cancel(self, raw, qos, retained):
        # Stopping is always permitted: no authority or epoch check.
        if self.closed:
            raise Rejected('GATEWAY_CLOSED')
        if qos != 1 or retained:
            raise Rejected('QOS_OR_RETAIN_REJECTED')
        value = full_protocol.validate_cancel(decode(raw))
        self.journal.cancel(value)  # Commit the tombstone BEFORE inbound MQTT PUBACK.
        self._finish_cancel(value['commandId'])

    def _finish_cancel(self, command_id):
        with self.transport.gate:
            row = self.journal.get(command_id)
            if row is None or row['state'] not in ('RECEIVED', 'IN_FLIGHT'):
                return  # unknown yet, or terminal: the cached result is replayed as usual
            if self.mission_preparation is not None and self.mission_preparation.mission_id == row['workflow']:
                self._finish_preparation()
            if self.prepared_command is not None and self.prepared_command.mission_id == row['workflow']:
                self.ros.localization.reset()
                self.prepared_command = None
            self.ros.cancel(row['ros_step'])  # revoke motor authority before persistence
            Engine.failure(self, row, full_protocol.CANCELED_BY_BACKEND)
            self.started.pop(row['id'], None)
            # A CANCEL stops the whole Mission: its queued steps never start, even before their own CANCEL arrives.
            for queued in self.journal.rows('RECEIVED'):
                if queued['workflow'] == row['workflow']:
                    Engine.failure(self, queued, full_protocol.CANCELED_BY_BACKEND)

    def failure(self, row, code):
        current = self.journal.get(row['id'])
        if current is None or current['state'] not in ('RECEIVED', 'IN_FLIGHT'):
            return  # already reported
        # Revoke physical authority first, even if durable failure recording fails.
        # FullRos only latches a navigation fault when this row owns the navigation execution.
        self.ros.stop(row['ros_step'], fault=True)
        if self.mission_preparation is not None and self.mission_preparation.mission_id == row['workflow']:
            self._finish_preparation()
        if self.prepared_command is not None and self.prepared_command.mission_id == row['workflow']:
            self.ros.localization.reset()
            self.prepared_command = None
        super().failure(row, code)
        # The rest of this Mission's workflow never starts after a failed step.
        reason = code if code == full_protocol.CANCELED_BY_BACKEND else 'PREVIOUS_STEP_FAILED'
        for queued in self.journal.rows('RECEIVED'):
            if queued['workflow'] == row['workflow'] and queued['id'] != row['id']:
                Engine.failure(self, queued, reason)
                self.started.pop(queued['id'], None)

    def execution_bounded(self, command):
        # PATROL_ZONE and every other action keep their own timeout. Only MOVE_TO_POINT runs until Nav2 returns.
        return command.get('action') != 'MOVE_TO_POINT'

    def on_execution_started(self, row):
        if json.loads(row['command']).get('action') == 'MOVE_TO_POINT':
            self.journal.record_execution_start(row['id'], self.clock())

    def on_execution_finished(self, row):
        if json.loads(row['command']).get('action') == 'MOVE_TO_POINT':
            self.journal.record_execution_finish(row['id'], self.clock())

    def fence_pending(self):
        # A durable cancel takes effect even during the isolation grace window.
        for ident in self.journal.pending_cancels():
            self._finish_cancel(ident)
        super().fence_pending()
        for row in self.journal.rows('IN_FLIGHT'):
            command = json.loads(row['command'])
            if not self.execution_bounded(command):
                continue
            began = self.started.get(row['id'])
            timeout = self.required_seconds(command)
            if began is None or self.monotonic() - began >= timeout:
                navigation = self.row_kind(row) in ('navigation', 'patrol')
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
                elif self.kind(command) == 'patrol':
                    full_protocol.patrol_output(result['output'])  # built from already compacted stop effects
            return full_protocol.canonical(result)
        except (Rejected, KeyError, TypeError):
            return full_protocol.canonical(dict(workflow_id=result.get('workflow_id'), step_id=result.get('step_id'),
                                                status='FAILED', output={}, error='INVALID_EFFECT_RESULT'))

    def tick(self):
        self.ros.teleop_tick()
        self.ros.mapping_tick()  # bookkeeping only; preview HTTP runs on its own worker
        if not self.journal.rows('RECEIVED', 'IN_FLIGHT'):
            # Clock jumps (e.g. NTP stepping after boot) only matter during an execution: re-anchor while idle.
            self.clock_origin = (self.clock(), self.monotonic())
        super().tick()
        if self.closed:
            return
        self._poll_alert_location()
        result = self.ros.poll()
        if isinstance(result, dict):
            self.ros_result(self.bounded(result))
        rows = self.journal.rows('IN_FLIGHT')
        if rows and self.row_kind(rows[0]) in ('navigation', 'patrol'):
            row = rows[0]
            # Recheck after result processing and before issuing any motor lease. The Gateway renews the
            # local motor lease itself until the step's own timeout; the motor bridge stops if this loop dies.
            with self.transport.gate:
                self.fence_pending()
                if self.journal.get(row['id'])['state'] == 'IN_FLIGHT':
                    # Recover a MOVE_TO_POINT that lost ROS ownership without a STEP_RESULT
                    # (silent renew abort, or Gateway restart while the journal row stayed IN_FLIGHT).
                    if (self.row_kind(row) == 'navigation' and self.ros.active is None
                            and self.ros.nav_result is None and self.ros.obstacle is None
                            and self.ros.patrol is None):
                        Engine.failure(self, row, 'PATROL_NAVIGATION_NOT_READY')
                        return
                    command = json.loads(row['command'])
                    # MOVE_TO_POINT / PATROL_ZONE keep a short repeating lease for the whole Nav2 run.
                    # Do not shrink the lease window from remaining step budget: near the end that
                    # publishes deadline<=now and the motor bridge latches LEASE_TIMEOUT, which then
                    # looks like ROS_GRAPH_ISOLATION_LOST. Step timeout still ends the command above.
                    if command.get('action') in ('MOVE_TO_POINT', 'PATROL_ZONE'):
                        left = 1.0
                    else:
                        left = self.required_seconds(command) - (self.monotonic() - self.started[row['id']])
                    self.ros.renew(row['ros_step'], left)

    def close(self):
        self.closed = True
        if self.mission_preparation is not None:
            self.mission_preparation.close()
        self.location_worker.shutdown(wait=False, cancel_futures=True)
        self.ros.stop_teleop()
        self.ros.stop(None, fault=True)
