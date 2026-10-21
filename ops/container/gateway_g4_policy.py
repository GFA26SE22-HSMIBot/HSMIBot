"""G4 restrictions on the existing Gateway journal/session. No ROS imports."""

import threading
import time

from robot_gateway.realtime_protocol import canonical, epoch
from robot_gateway.realtime_session import RealtimeSession
from robot_gateway.realtime_store import RealtimeError, RealtimeStore


def wait_error(payload, authorization):
    if (not isinstance(payload, dict) or
            set(payload) != {'workflow_id', 'step_id', 'type', 'action', 'params'} or
            payload['workflow_id'] != authorization['workflow_id'] or
            payload['step_id'] != authorization['step_id'] or
            payload['type'] != 'CONDITION' or payload['action'] != 'WAIT'):
        return 'G4_WAIT_SCOPE_REJECTED'
    params = payload['params']
    if (not isinstance(params, dict) or set(params) - {'duration_seconds', 'reason'} or
            type(params.get('duration_seconds')) is not int or params['duration_seconds'] != 1 or
            params.get('reason', 'DELAY') not in ('USER_INSPECTION', 'DELAY', 'CAMERA_STABILIZATION')):
        return 'G4_WAIT_PARAMS_REJECTED'
    return None


class AgentReadiness:
    """Explicit local readiness proof, refreshed by the shared ROS executor."""

    def __init__(self, authorization, clock=time.time, monotonic=time.monotonic):
        self.clock, self.monotonic = clock, monotonic
        self.expiry = epoch(authorization['expires_at'])
        self.deadline = monotonic() + max(0, self.expiry - clock())
        self.lock = threading.RLock()
        self.confirmed = None
        self.used = threading.Event()

    def confirm(self, matched):
        with self.lock:
            self.confirmed = self.monotonic() if matched else None

    def ready(self):
        with self.lock:
            now = self.monotonic()
            return (self.confirmed is not None and 0 <= now - self.confirmed <= 1 and
                    now < self.deadline and self.clock() < self.expiry)


class G4Store(RealtimeStore):
    def __init__(self, config, authorization, readiness, **kwargs):
        self.authorization, self.readiness = authorization, readiness
        super().__init__(config, **kwargs)
        try:
            binding = canonical({key: authorization[key] for key in
                                 ('profile', 'run_id', 'workflow_id', 'step_id')})
            with self.write():
                old = self.db.execute("SELECT value FROM meta WHERE key='g4_binding'").fetchone()
                if old is None:
                    if any(self.db.execute('SELECT 1 FROM ' + table + ' LIMIT 1').fetchone()
                           for table in ('inbox', 'outbox', 'executions', 'telemetry')):
                        raise RealtimeError('G4_EXISTING_NON_G4_STATE')
                    self.db.execute("INSERT INTO meta VALUES('g4_binding',?)", (binding,))
                elif old[0] != binding:
                    raise RealtimeError('G4_STATE_AUTHORIZATION_MISMATCH')
                if self.db.execute('SELECT 1 FROM executions LIMIT 1').fetchone():
                    readiness.used.set()  # Never replay/re-arm an accepted command after restart.
        except BaseException:
            self.close()
            raise

    def admission_error(self, message):
        if message['type'] != 'step.dispatch':
            return 'G4_CANCEL_FORBIDDEN'
        error = wait_error(message['payload'], self.authorization)
        if error:
            return error
        if not self.readiness.ready():
            return 'G4_AGENT_NOT_READY'
        # Runs under the real receive transaction. Even NOT_PUBLISHED consumes
        # the sole admission. A new message ID, reconnect or restart cannot reset it.
        if self.db.execute('SELECT 1 FROM executions LIMIT 1').fetchone():
            return 'G4_SINGLE_EXECUTION_CONSUMED'
        return None

    def begin_publish(self, ident, session):
        with self.lock:
            row = self.get_command(ident)
            if row and (row['kind'] != 'step.dispatch' or
                        wait_error(row['body'], self.authorization) or not self.readiness.ready()):
                self.not_published(ident, 'G4_PUBLICATION_DISARMED')
                return None
            return super().begin_publish(ident, session)

    def published(self, ident):
        super().published(ident)
        self.readiness.used.set()

    def not_published(self, ident, error):
        super().not_published(ident, error)
        self.readiness.used.set()

    def disconnect(self, session=None):
        super().disconnect(session)
        with self.lock:
            if self.db.execute('SELECT 1 FROM executions LIMIT 1').fetchone():
                self.readiness.used.set()

    def claim_agent_execution(self, payload):
        """Commit before the existing Agent submits work; fail closed on crash."""
        error = wait_error(payload, self.authorization)
        if error or not self.readiness.ready():
            return error or 'G4_AGENT_NOT_READY'
        with self.write():
            if self.db.execute("SELECT 1 FROM meta WHERE key='g4_agent_used'").fetchone():
                return 'G4_AGENT_EXECUTION_CONSUMED'
            row = self.db.execute("""SELECT id,body FROM inbox WHERE kind='step.dispatch'
                AND workflow=? AND step=? AND state IN ('PUBLISH_INTENT','PUBLISHED')""",
                (payload['workflow_id'], payload['step_id'])).fetchone()
            if row is None:
                return 'G4_NO_GATEWAY_PUBLICATION_INTENT'
            if row['body'] != canonical(payload):
                return 'G4_AGENT_PAYLOAD_MISMATCH'
            self.db.execute("INSERT INTO meta VALUES('g4_agent_used',?)", (row['id'],))
        return None


class G4Session(RealtimeSession):
    def permits(self, kind, session=None):
        return (kind == 'step.dispatch' and self.store.readiness.ready() and
                not self.store.readiness.used.is_set() and super().permits(kind, session))
