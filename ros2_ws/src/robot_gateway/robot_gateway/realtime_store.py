"""Independent M4 journal. Never changes Media v1 tables or command identities."""

from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
import sqlite3
import stat
import threading
import time
import uuid

from robot_gateway.media_paths import open_directory
from robot_gateway.realtime_protocol import (
    canonical, command_error, command_hash, envelope, epoch, ros_payload, utc_timestamp,
)


class RealtimeError(RuntimeError):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


class RealtimeStore:
    def __init__(self, config, clock=time.time):
        self.config, self.clock = config, clock
        self.lock = threading.RLock()
        self.dir_fd = self.lock_fd = self.db = None
        try:
            self.dir_fd = open_directory(config.state_dir, create=True)
            info = os.fstat(self.dir_fd)
            if info.st_uid != os.geteuid() or info.st_mode & 0o077:
                raise RealtimeError('UNSAFE_STATE_DIRECTORY')
            for name in ('realtime.sqlite3', 'realtime.sqlite3-wal',
                         'realtime.sqlite3-shm', 'realtime.lock'):
                try:
                    info = os.stat(name, dir_fd=self.dir_fd, follow_symlinks=False)
                    if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                            or info.st_nlink != 1 or info.st_mode & 0o077):
                        raise RealtimeError('UNSAFE_STATE_FILE')
                except FileNotFoundError:
                    pass
            fd = os.open('realtime.sqlite3', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
                         0o600, dir_fd=self.dir_fd)
            os.fsync(fd)
            os.close(fd)
            os.fsync(self.dir_fd)
            self.db = sqlite3.connect(f'/proc/self/fd/{self.dir_fd}/realtime.sqlite3',
                                      timeout=1, check_same_thread=False)
            self.db.row_factory = sqlite3.Row
            for pragma in ('journal_mode=WAL', 'synchronous=FULL',
                           'wal_autocheckpoint=32', 'journal_size_limit=131072'):
                self.db.execute('PRAGMA ' + pragma)
            size = self.db.execute('PRAGMA page_size').fetchone()[0]
            self.db.execute('PRAGMA max_page_count=' + str(max(32, config.realtime_max_state_bytes // size)))
            with self.write():
                self.db.execute('CREATE TABLE IF NOT EXISTS meta(key TEXT PRIMARY KEY,value TEXT NOT NULL)')
                self.db.execute('''CREATE TABLE IF NOT EXISTS inbox(
                    id TEXT PRIMARY KEY, hash TEXT NOT NULL, kind TEXT NOT NULL,
                    workflow TEXT NOT NULL, step TEXT NOT NULL, state TEXT NOT NULL,
                    body TEXT NOT NULL, session TEXT NOT NULL, deadline REAL NOT NULL,
                    error TEXT, updated REAL NOT NULL)''')
                self.db.execute('CREATE INDEX IF NOT EXISTS command_business ON inbox(workflow,step,kind)')
                self.db.execute('''CREATE TABLE IF NOT EXISTS executions(
                    workflow TEXT,step TEXT,command_id TEXT NOT NULL,
                    PRIMARY KEY(workflow,step))''')
                self.db.execute('''CREATE TABLE IF NOT EXISTS outbox(
                    seq INTEGER PRIMARY KEY,id TEXT NOT NULL UNIQUE,kind TEXT NOT NULL,
                    payload TEXT NOT NULL,correlation TEXT,stamp TEXT NOT NULL,
                    acked INTEGER NOT NULL DEFAULT 0,created REAL NOT NULL,
                    fingerprint TEXT UNIQUE)''')
                self.db.execute('''CREATE TABLE IF NOT EXISTS telemetry(
                    id INTEGER PRIMARY KEY CHECK(id=1),payload TEXT NOT NULL,stamp TEXT NOT NULL)''')
                for key, value in [('stream', str(uuid.uuid4())), ('seq', '0'),
                                   ('acked', '0'), ('pruned', '0'), ('robot', config.robot_id)]:
                    self.db.execute('INSERT OR IGNORE INTO meta VALUES(?,?)', (key, value))
                if self.meta('robot') != config.robot_id:
                    raise RealtimeError('STATE_IDENTITY_MISMATCH')
            self.stream_id = self.meta('stream')
        except BaseException:
            self.close()
            raise

    @contextmanager
    def write(self):
        with self.lock:
            self.db.execute('BEGIN IMMEDIATE')
            try:
                yield
                self.db.commit()
            except BaseException:
                self.db.rollback()
                raise

    def meta(self, key):
        with self.lock:
            return self.db.execute('SELECT value FROM meta WHERE key=?', (key,)).fetchone()[0]

    def set_meta(self, key, value):
        self.db.execute('UPDATE meta SET value=? WHERE key=?', (str(value), key))

    def acquire(self):
        self.lock_fd = os.open('realtime.lock', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
                               0o600, dir_fd=self.dir_fd)
        try:
            fcntl.flock(self.lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BaseException:
            os.close(self.lock_fd)
            self.lock_fd = None
            raise

    def capacity(self, reserve=False):
        with os.scandir(self.dir_fd) as entries:
            used = sum(e.stat(follow_symlinks=False).st_size for e in entries
                       if e.name.startswith('realtime.sqlite3'))
        margin = min(524288, self.config.realtime_max_state_bytes // 4) if reserve else 0
        space = os.fstatvfs(self.dir_fd)
        count = self.db.execute('SELECT count(*) FROM inbox').fetchone()[0]
        count += self.db.execute('SELECT count(*) FROM outbox').fetchone()[0]
        if (used + margin >= self.config.realtime_max_state_bytes or
                count + (8 if reserve else 0) >= self.config.realtime_max_records or
                space.f_bavail * space.f_frsize < self.config.min_free_bytes):
            raise RealtimeError('QUEUE_FULL')

    def _event(self, kind, payload, correlation=None, fingerprint=None):
        if fingerprint:
            old = self.db.execute('SELECT id FROM outbox WHERE fingerprint=?', (fingerprint,)).fetchone()
            if old:
                return old['id']
        self.capacity()
        seq, ident = int(self.meta('seq')) + 1, str(uuid.uuid4())
        self.db.execute('INSERT INTO outbox VALUES(?,?,?,?,?,?,0,?,?)',
                        (seq, ident, kind, canonical(payload), correlation,
                         utc_timestamp(self.clock()), self.clock(), fingerprint))
        self.set_meta('seq', seq)
        return ident

    def _transition(self, ident, state, error=None):
        row = self.get_command(ident)
        if row['state'] == state:
            return
        self.db.execute('UPDATE inbox SET state=?,error=?,updated=? WHERE id=?',
                        (state, error, self.clock(), ident))
        self._event('command.status', dict(command_id=ident, state=state,
                    agent_acceptance='UNKNOWN', error=error), ident)

    def get_command(self, ident):
        with self.lock:
            row = self.db.execute('SELECT * FROM inbox WHERE id=?', (ident,)).fetchone()
            if row is None:
                return None
            result = dict(row)
            result['body'] = json.loads(result['body'])
            return result

    def admission_error(self, message):
        # Opt-in staging subclasses may narrow admission inside this transaction.
        return None

    def receive(self, message, allow_steps=True):
        ident, body, kind = message['message_id'], message['payload'], message['type']
        digest = command_hash(message)
        with self.write():
            old = self.get_command(ident)
            if old:
                if old['hash'] != digest:
                    raise RealtimeError('ID_CONFLICT')
                return old, False
            self.capacity(reserve=True)
            error = command_error(message, self.config, self.clock()) or self.admission_error(message)
            if kind == 'step.dispatch':
                previous = self.db.execute('''SELECT i.state FROM executions e
                    JOIN inbox i ON e.command_id=i.id WHERE e.workflow=? AND e.step=?''',
                    (body['workflow_id'], body['step_id'])).fetchone()
                active = self.db.execute('''SELECT 1 FROM inbox WHERE kind='step.dispatch'
                    AND state IN ('RECEIVED','PUBLISH_INTENT','PUBLISHED','DELIVERY_UNCERTAIN')''').fetchone()
                if not error and previous and previous['state'] != 'NOT_PUBLISHED':
                    error = 'EXECUTION_ID_REUSED'
                if not error and active:
                    error = 'STEP_UNRESOLVED'
                if not error and not allow_steps:
                    error = 'SESSION_NOT_ARMED'
            else:
                parent = self.get_command(message['correlation_id'])
                if not error and (parent is None or parent['kind'] != 'step.dispatch'
                                  or parent['workflow'] != body['workflow_id']
                                  or parent['step'] != body['step_id']
                                  or parent['state'] not in ('PUBLISH_INTENT','PUBLISHED','DELIVERY_UNCERTAIN')):
                    error = 'TARGET_NOT_ACTIVE'
                prior_cancel = self.db.execute('''SELECT 1 FROM inbox WHERE
                    kind='step.cancel' AND workflow=? AND step=? AND
                    state NOT IN ('REJECTED','NOT_PUBLISHED')''',
                    (body['workflow_id'], body['step_id'])).fetchone()
                if not error and prior_cancel:
                    error = 'CANCEL_ALREADY_SUBMITTED'
            state = 'REJECTED' if error else 'RECEIVED'
            self.db.execute('INSERT INTO inbox VALUES(?,?,?,?,?,?,?,?,?,?,?)',
                (ident, digest, kind, body['workflow_id'], body['step_id'], state,
                 canonical(body), message['session_id'], epoch(message['expires_at']),
                 error, self.clock()))
            if not error and kind == 'step.dispatch':
                self.db.execute('INSERT OR REPLACE INTO executions VALUES(?,?,?)',
                                (body['workflow_id'], body['step_id'], ident))
            if error:
                self._event('command.status', dict(command_id=ident, state=state,
                            agent_acceptance='UNKNOWN', error=error), ident)
            return self.get_command(ident), True

    def begin_publish(self, ident, session):
        with self.write():
            row = self.get_command(ident)
            if row is None or row['state'] != 'RECEIVED':
                return None
            if row['session'] != session or row['deadline'] <= self.clock():
                self._transition(ident, 'NOT_PUBLISHED', 'STALE_SESSION_OR_EXPIRED')
                return None
            self._transition(ident, 'PUBLISH_INTENT')
            return self.get_command(ident)

    def published(self, ident):
        with self.write():
            row = self.get_command(ident)
            if row and row['state'] == 'PUBLISH_INTENT':
                self._transition(ident, 'PUBLISHED')

    def not_published(self, ident, error):
        with self.write():
            row = self.get_command(ident)
            if row and row['state'] == 'RECEIVED':
                self._transition(ident, 'NOT_PUBLISHED', error)
            elif row and row['state'] == 'PUBLISH_INTENT':
                self._transition(ident, 'DELIVERY_UNCERTAIN', error)

    def disconnect(self, session=None):
        with self.write():
            rows = self.db.execute('''SELECT * FROM inbox WHERE state IN
                ('RECEIVED','PUBLISH_INTENT','PUBLISHED')''').fetchall()
            for row in rows:
                if session is None or row['session'] == session:
                    state = 'NOT_PUBLISHED' if row['state'] == 'RECEIVED' else 'DELIVERY_UNCERTAIN'
                    self._transition(row['id'], state, 'CONNECTION_OR_PROCESS_INTERRUPTED')

    def ingest_ros(self, kind, raw):
        payload = ros_payload(kind, raw, self.config)
        with self.write():
            if kind == 'zone.current':
                self.capacity()
                self.db.execute('INSERT OR REPLACE INTO telemetry VALUES(1,?,?)',
                                (canonical(payload), utc_timestamp(self.clock())))
                return None
            command = None
            if payload['workflow_id'] is not None and payload['step_id'] is not None:
                command = self.db.execute('''SELECT * FROM inbox WHERE
                    workflow=? AND step=? AND kind=? AND state IN
                    ('PUBLISH_INTENT','PUBLISHED','DELIVERY_UNCERTAIN','RESULT_OBSERVED')
                    ORDER BY updated DESC LIMIT 1''',
                    (payload['workflow_id'], payload['step_id'],
                     'step.dispatch' if kind == 'step.result' else 'step.cancel')).fetchone()
            correlation = command['id'] if command else None
            fingerprint = hashlib.sha256((kind + canonical(payload) + correlation).encode()).hexdigest() if correlation else None
            ident = self._event(kind, payload, correlation, fingerprint)
            terminal = kind == 'cancel.result' or payload['status'] in ('SUCCEEDED','FAILED','CANCELED')
            if command and terminal and command['state'] != 'RESULT_OBSERVED':
                self.db.execute("UPDATE inbox SET state='RESULT_OBSERVED',updated=? WHERE id=?",
                                (self.clock(), correlation))
            return ident

    def next_event(self, after):
        with self.lock:
            if after < int(self.meta('pruned')):
                raise RealtimeError('RESUME_GAP')
            row = self.db.execute('SELECT * FROM outbox WHERE seq>? ORDER BY seq LIMIT 1', (after,)).fetchone()
            return dict(row) if row else None

    def event_message(self, row, session):
        return envelope(self.config, row['kind'], json.loads(row['payload']),
                        session_id=session, correlation_id=row['correlation'],
                        stream_id=self.stream_id, seq=row['seq'], message_id=row['id'],
                        timestamp=row['stamp'])

    def acknowledge(self, seq, ident):
        with self.write():
            row = self.db.execute('SELECT id FROM outbox WHERE seq=?', (seq,)).fetchone()
            if row is None or row['id'] != ident:
                raise RealtimeError('INVALID_ACK')
            current = int(self.meta('acked'))
            if seq > current + 1:
                raise RealtimeError('ACK_SEQUENCE_GAP')
            self.db.execute('UPDATE outbox SET acked=1 WHERE seq=?', (seq,))
            self.set_meta('acked', max(seq, current))

    def resume(self, stream, committed):
        with self.write():
            if (stream != self.stream_id or committed < int(self.meta('pruned'))
                    or committed > int(self.meta('seq'))):
                raise RealtimeError('RESUME_GAP')
            if committed > int(self.meta('acked')):
                self.db.execute('UPDATE outbox SET acked=1 WHERE seq<=?', (committed,))
                self.set_meta('acked', committed)
            return committed

    def resume_payload(self):
        with self.lock:
            rows = self.db.execute('''SELECT * FROM inbox WHERE state IN
                ('RECEIVED','PUBLISH_INTENT','PUBLISHED','DELIVERY_UNCERTAIN') LIMIT 65''').fetchall()
            if len(rows) > 64:
                raise RealtimeError('RECONCILIATION_LIMIT')
            return dict(stream_id=self.stream_id, last_backend_acked_seq=int(self.meta('acked')),
                        highest_created_seq=int(self.meta('seq')), unresolved_commands=[
                            dict(command_id=r['id'], state=r['state'], workflow_id=r['workflow'],
                                 step_id=r['step']) for r in rows])

    def latest_zone(self):
        with self.lock:
            row = self.db.execute('SELECT * FROM telemetry WHERE id=1').fetchone()
            return dict(row) if row else None

    def prune(self):
        """Delete only a contiguous acknowledged, old prefix. Keep command tombstones."""
        with self.write():
            boundary = int(self.meta('pruned'))
            cutoff = self.clock() - self.config.realtime_ack_retention
            for row in self.db.execute('SELECT * FROM outbox ORDER BY seq'):
                if row['seq'] != boundary + 1 or not row['acked'] or row['created'] > cutoff:
                    break
                boundary = row['seq']
            self.db.execute('DELETE FROM outbox WHERE seq<=?', (boundary,))
            self.set_meta('pruned', boundary)
            return boundary

    def summary(self):
        with self.lock:
            result = dict(self.db.execute('SELECT state,count(*) FROM inbox GROUP BY state').fetchall())
            result['outbox_pending'] = self.db.execute('SELECT count(*) FROM outbox WHERE acked=0').fetchone()[0]
            result['step_unresolved'] = self.db.execute('''SELECT count(*) FROM inbox
                WHERE kind='step.dispatch' AND state IN
                ('RECEIVED','PUBLISH_INTENT','PUBLISHED','DELIVERY_UNCERTAIN')''').fetchone()[0]
            return result

    def close(self):
        with self.lock:
            if self.db is not None:
                self.db.close()
                self.db = None
            for name in ('lock_fd', 'dir_fd'):
                fd = getattr(self, name)
                if fd is not None:
                    os.close(fd)
                    setattr(self, name, None)
