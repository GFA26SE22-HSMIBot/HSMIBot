"""FULL profile on the durable MQTT v2 transport/journal machinery.

The Backend sends a Mission's Robot steps together in one WORKFLOW message. They are queued in the
journal and run one at a time in order; each reports its own STEP_RESULT. A failed step stops the rest
of that Mission. WAIT runs in the Gateway, MOVE_TO_POINT through Nav2 (bounded by its timeout) and the
non-motion effects in robot_agent_effects. PATROL_ZONE is one step that drives each leg through Nav2 and runs
its stop effects in robot_agent_effects, one at a time. A failed navigation stops its own Mission only: the
next Mission clears the latch once Nav2 is idle.
"""

from collections import OrderedDict
import json
import logging
from datetime import datetime, timezone
from pathlib import Path

from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.engine import Engine
from robot_mqtt_gateway.protocol import Rejected, canonical, decode

# Recent OPERATION requestIds; a broker redelivery inside the 10 s window re-sends the original ACK.
OPERATION_ACK_CACHE = 128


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
        super().__init__(*args, **kwargs)
        self.topics = full_protocol.topics(self.config.topic_prefix)
        self.operation_acks = OrderedDict()
        self.emergency_lock = None
        lock_path = self._emergency_lock_path()
        if lock_path is not None:
            try:
                if lock_path.is_file():
                    loaded = json.loads(lock_path.read_text(encoding='utf-8'))
                    if isinstance(loaded, dict) and loaded.get('sessionId'):
                        self.emergency_lock = loaded
                        self.ros.emergency_motion_lock = True
                        self.ros._emergency_session_id = loaded.get('sessionId')
            except (OSError, json.JSONDecodeError, TypeError, AttributeError):
                pass
        if uncertain:
            self.ros.stop(None, fault=True)

    def _emergency_lock_path(self):
        directory = getattr(self.journal, 'directory', None)
        if directory is None:
            return None
        try:
            return Path(directory) / 'emergency_lock.json'
        except (TypeError, ValueError):
            return None

    @staticmethod
    def kind(command):
        return full_protocol.action(command).kind

    def row_kind(self, row):
        return self.kind(json.loads(row['command']))

    def required_seconds(self, command):
        return full_protocol.action(command).seconds(command['input'])

    def dispatchable(self, row=None):
        # Fire emergency: never start another leg/step while the lock is active (Phase 2).
        if self.emergency_lock or getattr(self.ros, 'emergency_motion_lock', False):
            return False
        # Strict workflow order: only the oldest queued step may start, never a later one that happens to be ready.
        oldest = self.journal.rows('RECEIVED', limit=1)
        if row is not None and oldest and oldest[0]['id'] != row['id']:
            return False
        # A canceled goal's worker must exit before another goal may start.
        kind = None if row is None else self.row_kind(row)
        if kind in (None, 'navigation', 'patrol'):
            return self.ros.ready() and self.ros.idle() and (kind != 'patrol' or self.ros.effects_ready())
        return self.ros.local_ready(kind)

    def isolation_lost(self, row=None):
        # The execution's own failure latch must not relabel its actual Nav2 result.
        kind = None if row is None else self.row_kind(row)
        if kind in (None, 'navigation', 'patrol'):
            reason = ('NAVIGATION_GRAPH_NOT_READY' if not self.ros.graph_ready() else
                      'EFFECTS_GRAPH_NOT_READY' if kind == 'patrol' and not self.ros.effects_ready() else None)
        else:
            reason = 'EFFECTS_GRAPH_NOT_READY' if kind == 'effect' and not self.ros.effects_ready() else None
        if reason:
            # Preserve the fail-closed wire error; record which readiness gate actually failed.
            status = getattr(self.ros, 'status', None)
            status = status if isinstance(status, dict) else {}
            logging.getLogger(__name__).warning(
                'ROS_GRAPH_ISOLATION_LOST commandId=%s missionId=%s missionStepId=%s reason=%s '
                'adapterReadiness=%s adapterFault=%s',
                row.get('id') if row else None, row.get('workflow') if row else None,
                row.get('step') if row else None, reason,
                status.get('readiness_reason'), status.get('fault_reason'))
        return reason is not None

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
                # Emergency Stop (zero twist) always allowed; motion blocked under fire lock.
                if moving and (self.emergency_lock or getattr(self.ros, 'emergency_motion_lock', False)):
                    raise Rejected('EMERGENCY_MOTION_LOCKED')
                if moving and (not self.authority.permits() or not self.clock_consistent()):
                    raise Rejected('EXECUTION_AUTHORITY_OR_CLOCK_LOST')
                status = self.ros.teleop(value)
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
                for command in full_protocol.workflow_commands(envelope):
                    self.receive_one(topic, canonical(command), qos, retained, epoch)
                return
        if topic == self.topics['RESULT_ACK']:
            if self.closed:
                raise Rejected('GATEWAY_CLOSED')
            if qos != 1 or retained:
                raise Rejected('QOS_OR_RETAIN_REJECTED')
            value = self.validate(decode(raw), 'RESULT_ACK')
            row = self.journal.get(value['commandId'])
            if row and row.get('result'):
                try:
                    payload = json.loads(row['result'])
                    if (payload.get('output') or {}).get('action') == 'MISSION_RESUMED':
                        self.journal.reopen_for_resume(row['id'])
                        self._clear_emergency_lock()
                        return
                except (json.JSONDecodeError, TypeError, KeyError):
                    pass
            self.journal.acknowledge(value)
            return
        self.receive_one(topic, raw, qos, retained, epoch)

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
        detail = None
        accepted = True
        try:
            full_protocol.validate_operation(value, self.now())
            if identity[1] == 'EMERGENCY_PAUSE':
                # Fire emergency must run while Nav2/patrol is active; do not use the idle gate.
                status = self._emergency_pause(value.get('params') or {})
            elif identity[1] == 'EMERGENCY_SELECT_SAFE':
                status, detail = self._emergency_select_safe(value.get('params') or {})
                accepted = status != 'RETREAT_BLOCKED'
            elif identity[1] == 'EMERGENCY_RETREAT':
                status, detail = self._emergency_retreat(value.get('params') or {})
                accepted = status == 'RETREAT_SUCCEEDED'
            elif identity[1] == 'RESUME_MISSION':
                status = self._emergency_resume(value.get('params') or {})
            elif identity[1] == 'EMERGENCY_UNLOCK':
                status = self._emergency_unlock(value.get('params') or {})
            else:
                if self.journal.rows('RECEIVED', 'IN_FLIGHT') or not self.ros.idle() or self.ros.active is not None:
                    raise Rejected('ROBOT_BUSY')
                if self.ros.faulted and not self.ros.clear_fault():
                    raise Rejected('GOAL_UNRESOLVED')
                if identity[1] == 'SET_INITIAL_POSE':
                    params = value['params']
                    status = self.ros.set_initial_pose(params, params['saveAsStart'], request_id=identity[0])
                elif identity[1] == 'CONFIRM_LOCALIZATION':
                    status = self.ros.confirm_localization()
                elif identity[1] == 'AUTO_LOCALIZE':
                    status = self.ros.auto_localize()
                else:
                    # Asynchronous host request; the outcome arrives in telemetry `mode`.
                    status = self.ros.mapping_operation(identity[1], value['params'], identity[0])
        except Rejected as exc:
            status, accepted = exc.args[0], False
        except Exception:
            # An unexpected local failure is still answered; the operation is never retried.
            status, accepted = 'NOT_READY', False
        if identity is None:
            raise Rejected(status)  # no well-formed requestId to answer
        ack = full_protocol.operation_ack(identity[0], identity[1], accepted, status,
                                          observed(self.clock()), detail=detail)
        self.operation_acks[identity[0]] = ack
        while len(self.operation_acks) > OPERATION_ACK_CACHE:
            self.operation_acks.popitem(last=False)
        self.transport.publish(self.topics['OPERATION_ACK'], full_protocol.canonical(ack))
        if not accepted:
            raise Rejected(status)

    def _emergency_pause(self, params):
        """Stop Nav2/patrol, lock motion, emit EMERGENCY_PAUSED STEP_RESULT for the in-flight command."""
        session_id = params.get('sessionId')
        if not isinstance(session_id, str) or not session_id:
            raise Rejected('CONFIG_INVALID')
        checkpoint = self.ros.emergency_pause(params)
        self.emergency_lock = {
            'sessionId': session_id,
            'missionId': params.get('missionId'),
            'alertId': params.get('alertId'),
            'checkpoint': checkpoint,
            'pausedAt': datetime.now(timezone.utc).isoformat().replace('+00:00', 'Z'),
        }
        # Persist lock across gateway restart (best-effort JSON beside the journal).
        path = self._emergency_lock_path()
        if path is not None:
            try:
                path.write_text(json.dumps(self.emergency_lock), encoding='utf-8')
            except OSError:
                pass
        rows = self.journal.rows('IN_FLIGHT') or self.journal.rows('RECEIVED', limit=1)
        if rows:
            row = rows[0]
            command = json.loads(row['command'])
            output = {
                'action': 'EMERGENCY_PAUSED',
                'sessionId': session_id,
                'checkpoint': checkpoint,
            }
            if params.get('alertId') is not None:
                output['alertId'] = params['alertId']
            # Record a successful STEP_RESULT without failing sibling RECEIVED steps (Phase 4 resume).
            self.journal.result(row['id'], self.message(command, 'STEP_RESULT', status='SUCCEEDED', output=output))
            self.publish('STEP_RESULT', json.loads(self.journal.get(row['id'])['result']))
            self.started.pop(row['id'], None)
        elif params.get('noMission'):
            return 'EMERGENCY_LOCKED_NO_MISSION'
        # Robot-initiated safe selection after pause (pose + config cache on device).
        # No-mission path never receives BE SELECT/RETREAT (no mission_step); auto-retreat here.
        try:
            if self.emergency_lock:
                selection = self.ros.emergency_select_safe(params)
                detail = selection.to_detail(session_id, self.emergency_lock.get('missionId'))
                self.emergency_lock['safeSelection'] = detail
                self._persist_emergency_lock()
                if selection.status == 'SAFE_SELECTED' and params.get('noMission'):
                    try:
                        status, endpoint = self.ros.emergency_retreat(params)
                        from robot_agent.emergency.safe_point_selector import SafeSelectionResult
                        wire_id = SafeSelectionResult._wire_id(endpoint.endpoint_id)
                        retreat = dict(sessionId=session_id, status=status, selectedSafeEndpointId=wire_id,
                                       missionId=self.emergency_lock.get('missionId'), auto=True)
                        self.emergency_lock['retreat'] = retreat
                        self.emergency_lock['phase'] = 'RETREAT_SUCCEEDED'
                        self._persist_emergency_lock()
                    except Rejected as retreat_exc:
                        self.emergency_lock['retreat'] = dict(
                            sessionId=session_id, status=retreat_exc.args[0], auto=True,
                            missionId=self.emergency_lock.get('missionId'))
                        self._persist_emergency_lock()
        except Rejected:
            pass
        return 'EMERGENCY_PAUSED'

    def _persist_emergency_lock(self):
        path = self._emergency_lock_path()
        if path is not None and self.emergency_lock is not None:
            try:
                path.write_text(json.dumps(self.emergency_lock), encoding='utf-8')
            except OSError:
                pass

    def _emergency_select_safe(self, params):
        if not self.emergency_lock:
            raise Rejected('EMERGENCY_NOT_LOCKED')
        session_id = params.get('sessionId')
        if session_id != self.emergency_lock.get('sessionId'):
            raise Rejected('EMERGENCY_SESSION_MISMATCH')
        selection = self.ros.emergency_select_safe(params)
        detail = selection.to_detail(session_id, self.emergency_lock.get('missionId'))
        self.emergency_lock['safeSelection'] = detail
        self._persist_emergency_lock()
        return selection.status, detail

    def _emergency_retreat(self, params):
        if not self.emergency_lock:
            raise Rejected('EMERGENCY_NOT_LOCKED')
        session_id = params.get('sessionId')
        if session_id != self.emergency_lock.get('sessionId'):
            raise Rejected('EMERGENCY_SESSION_MISMATCH')
        from robot_agent.emergency.safe_point_selector import SafeSelectionResult
        selection = self.ros._emergency_safe_selection
        selected = (SafeSelectionResult._wire_id(selection.selected.endpoint_id)
                    if selection is not None and selection.selected is not None else None)
        try:
            status, endpoint = self.ros.emergency_retreat(params)
        except Rejected as exc:
            detail = dict(sessionId=session_id, status=exc.args[0], selectedSafeEndpointId=selected,
                          missionId=self.emergency_lock.get('missionId'))
            self.emergency_lock['retreat'] = detail
            self._persist_emergency_lock()
            return exc.args[0], detail
        wire_id = SafeSelectionResult._wire_id(endpoint.endpoint_id)
        detail = dict(sessionId=session_id, status=status, selectedSafeEndpointId=wire_id,
                      missionId=self.emergency_lock.get('missionId'))
        self.emergency_lock['retreat'] = detail
        self.emergency_lock['phase'] = 'RETREAT_SUCCEEDED'
        self._persist_emergency_lock()
        return status, detail

    def _emergency_resume(self, params):
        session_id = params.get('sessionId')
        if not isinstance(session_id, str) or not session_id:
            raise Rejected('CONFIG_INVALID')
        if not self.emergency_lock or self.emergency_lock.get('sessionId') != session_id:
            raise Rejected('EMERGENCY_SESSION_MISMATCH')
        checkpoint = params.get('checkpoint') or self.emergency_lock.get('checkpoint')
        command_id = params.get('commandId')
        row = self.journal.get(command_id) if command_id is not None else None
        if row is None:
            rows = self.journal.rows('RESULT', 'ACKED', 'IN_FLIGHT')
            row = rows[0] if rows else None
        if row is None:
            raise Rejected('EMERGENCY_RESUME_NO_COMMAND')
        command = json.loads(row['command'])
        if command.get('action') != 'PATROL_ZONE':
            raise Rejected('EMERGENCY_RESUME_UNSUPPORTED')
        self.journal.reopen_for_resume(row['id'])
        self.ros.emergency_resume_patrol(self.request(row), checkpoint)
        output = {'action': 'MISSION_RESUMED', 'sessionId': session_id}
        if params.get('alertId') is not None:
            output['alertId'] = params['alertId']
        self.journal.result(row['id'], self.message(command, 'STEP_RESULT', status='SUCCEEDED', output=output))
        self.publish('STEP_RESULT', json.loads(self.journal.get(row['id'])['result']))
        self.started[row['id']] = self.monotonic()
        return 'MISSION_RESUMED'

    def _emergency_unlock(self, params):
        session_id = params.get('sessionId')
        if not isinstance(session_id, str) or not session_id:
            raise Rejected('CONFIG_INVALID')
        if self.emergency_lock and self.emergency_lock.get('sessionId') != session_id:
            raise Rejected('EMERGENCY_SESSION_MISMATCH')
        self._clear_emergency_lock()
        return 'EMERGENCY_UNLOCKED'

    def _clear_emergency_lock(self):
        self.emergency_lock = None
        self.ros.emergency_motion_lock = False
        self.ros._last_emergency_checkpoint = None
        path = self._emergency_lock_path()
        if path is not None and path.is_file():
            try:
                path.unlink()
            except OSError:
                pass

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
        row = self.journal.get(value['commandId'])
        if row is None or row['state'] not in ('RECEIVED', 'IN_FLIGHT'):
            return  # unknown yet, or terminal: the cached result is replayed as usual
        with self.transport.gate:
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
                    command = json.loads(row['command'])
                    # MOVE_TO_POINT keeps a short repeating lease for the whole Nav2 run.
                    # The lease is not a maximum travel time; renew stops when the step ends or this loop dies.
                    if command.get('action') == 'MOVE_TO_POINT':
                        left = 1.0
                    else:
                        left = self.required_seconds(command) - (self.monotonic() - self.started[row['id']])
                    self.ros.renew(row['ros_step'], left)

    def close(self):
        self.closed = True
        self.ros.stop_teleop()
        self.ros.stop(None, fault=True)
