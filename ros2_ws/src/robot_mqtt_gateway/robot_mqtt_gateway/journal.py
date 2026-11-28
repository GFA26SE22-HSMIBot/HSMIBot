"""Durable at-most-once dispatch intent and immutable application-result outbox."""

from decimal import Decimal
import fcntl
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import stat
import uuid

from robot_mqtt_gateway.protocol import Rejected, canonical, fingerprint, instant


class Journal:
    def __init__(self, config):
        self.config, self.db, self.lock = config, None, None
        self.directory = Path(config.state_dir)
        try:
            if self.directory.is_symlink():
                raise Rejected('UNSAFE_STATE_DIRECTORY')
            info = self.directory.stat()
            if (not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or
                    info.st_mode & 0o077 or self.directory.resolve() != self.directory):
                raise Rejected('UNSAFE_STATE_DIRECTORY')
            self.lock = os.open(self.directory / 'instance.lock',
                                os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
            info = os.fstat(self.lock)
            if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077):
                raise Rejected('UNSAFE_INSTANCE_LOCK')
            try:
                fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise Rejected('GATEWAY_ALREADY_RUNNING') from None
            for name in ('journal.sqlite3', 'journal.sqlite3-wal', 'journal.sqlite3-shm'):
                path = self.directory / name
                if path.is_symlink():
                    raise Rejected('UNSAFE_STATE_FILE')
                if path.exists():
                    info = path.stat()
                    if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077):
                        raise Rejected('UNSAFE_STATE_FILE')
            self.capacity()
            path = self.directory / 'journal.sqlite3'
            fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
            os.close(fd)
            self.db = sqlite3.connect(path, timeout=1.0)
            self.db.row_factory = sqlite3.Row
            self.db.execute('PRAGMA journal_mode=WAL')
            self.db.execute('PRAGMA synchronous=FULL')
            self.db.execute('PRAGMA foreign_keys=ON')
            self.db.execute('PRAGMA wal_autocheckpoint=32')
            with self.db:
                self.db.execute('CREATE TABLE IF NOT EXISTS metadata (key TEXT PRIMARY KEY, value TEXT NOT NULL)')
                expected = {'version': '2', 'namespace': config.namespace, 'robot': 'hsmibot'}
                previous = dict(self.db.execute('SELECT key,value FROM metadata'))
                if previous and previous != expected:
                    raise Rejected('JOURNAL_NAMESPACE_MISMATCH')
                if not previous:
                    self.db.executemany('INSERT INTO metadata VALUES (?,?)', expected.items())
                self.db.execute('''CREATE TABLE IF NOT EXISTS commands (
                    id INTEGER PRIMARY KEY, workflow INTEGER NOT NULL, step INTEGER NOT NULL,
                    command TEXT NOT NULL, fingerprint TEXT NOT NULL, deadline TEXT NOT NULL,
                    ros_workflow TEXT NOT NULL, ros_step TEXT NOT NULL UNIQUE,
                    state TEXT NOT NULL CHECK(state IN ('RECEIVED','IN_FLIGHT','RESULT','ACKED','REVIEW','UNCONFIRMED')),
                    result TEXT, attempts INTEGER NOT NULL DEFAULT 0, next_retry REAL NOT NULL DEFAULT 0,
                    UNIQUE(workflow, step))''')
                # A CANCEL may arrive before its COMMAND; the tombstone prevents a later dispatch.
                self.db.execute('''CREATE TABLE IF NOT EXISTS cancels (
                    id INTEGER PRIMARY KEY, workflow INTEGER NOT NULL, step INTEGER NOT NULL)''')
                # Monitoring only. Not a timeout and not part of the MQTT contract.
                self.db.execute('''CREATE TABLE IF NOT EXISTS execution_timing (
                    id INTEGER PRIMARY KEY, started TEXT, completed TEXT, duration_seconds TEXT)''')
            self.db.execute('CREATE INDEX IF NOT EXISTS result_due ON commands(state,next_retry,id)')
            fd = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        except BaseException:
            self.close()
            raise

    def capacity(self, inserting=False):
        if sum(p.stat().st_size for p in self.directory.iterdir() if p.is_file()) >= self.config.max_state_bytes:
            raise Rejected('JOURNAL_CAPACITY_REQUIRES_REVIEW')
        if inserting and self.db.execute('SELECT count(*) FROM commands').fetchone()[0] >= self.config.max_records:
            raise Rejected('JOURNAL_TOMBSTONE_LIMIT')

    def get(self, ident):
        row = self.db.execute('SELECT * FROM commands WHERE id=?', (ident,)).fetchone()
        return dict(row) if row else None

    def rows(self, *states, limit=None):
        placeholders = ','.join('?' for _ in states)
        return [dict(row) for row in self.db.execute(
            'SELECT * FROM commands WHERE state IN (' + placeholders + ') ORDER BY id' +
            (' LIMIT ?' if limit is not None else ''), (*states, limit) if limit is not None else states)]

    def due_results(self, now):
        return [dict(row) for row in self.db.execute(
            "SELECT * FROM commands WHERE state='RESULT' AND next_retry<=? ORDER BY next_retry,id LIMIT 16", (now,))]

    def accept(self, command):
        old = self.get(command['commandId'])
        digest = fingerprint(command)
        if old:
            if old['fingerprint'] != digest:
                raise Rejected('COMMAND_ID_CONFLICT')
            return old, False
        self.capacity(inserting=True)
        namespace = hashlib.sha256(self.config.namespace.encode()).hexdigest()[:16]
        ros_workflow = 'mqtt-v2:' + namespace + ':' + str(command['missionId'])
        ros_step = 'mqtt-v2:' + str(command['commandId']) + ':' + uuid.uuid4().hex
        try:
            with self.db:
                self.db.execute('''INSERT INTO commands
                    (id,workflow,step,command,fingerprint,deadline,ros_workflow,ros_step,state)
                    VALUES (?,?,?,?,?,?,?,?, 'RECEIVED')''',
                    (command['commandId'], command['missionId'], command['missionStepId'],
                     canonical(command), digest, str(instant(command['expiresAt'])), ros_workflow, ros_step))
        except sqlite3.IntegrityError:
            raise Rejected('RUN_STEP_OWNERSHIP_CONFLICT') from None
        return self.get(command['commandId']), True

    def extend_deadline(self, ident, deadline):
        with self.db:
            self.db.execute("UPDATE commands SET deadline=? WHERE id=? AND state='RECEIVED'", (str(deadline), ident))

    def record_execution_start(self, ident, wall):
        """Wall time when Nav2 was actually dispatched. Not an execution limit."""
        with self.db:
            self.db.execute('''INSERT INTO execution_timing(id, started) VALUES(?,?)
                ON CONFLICT(id) DO UPDATE SET started=excluded.started''', (ident, str(wall)))

    def record_execution_finish(self, ident, wall):
        row = self.db.execute('SELECT started FROM execution_timing WHERE id=?', (ident,)).fetchone()
        if row is None or row[0] is None:
            return
        duration = Decimal(str(wall)) - Decimal(row[0])
        with self.db:
            self.db.execute('''UPDATE execution_timing SET completed=?, duration_seconds=? WHERE id=?''',
                            (str(wall), str(duration), ident))

    def execution_timing(self, ident):
        row = self.db.execute('SELECT started, completed, duration_seconds FROM execution_timing WHERE id=?',
                              (ident,)).fetchone()
        if row is None:
            return None
        return {'started': row[0], 'completed': row[1], 'duration': row[2]}

    def mark_dispatch(self, ident):
        self.capacity()
        with self.db:
            changed = self.db.execute("UPDATE commands SET state='IN_FLIGHT' WHERE id=? AND state='RECEIVED'", (ident,))
            if changed.rowcount != 1:
                raise Rejected('DISPATCH_INTENT_ALREADY_USED')

    def result(self, ident, value):
        payload = canonical(value)
        row = self.get(ident)
        if row['result'] is not None:
            if row['result'] != payload:
                raise Rejected('IMMUTABLE_RESULT_CONFLICT')
            return False
        self.capacity()
        with self.db:
            self.db.execute("UPDATE commands SET state='RESULT', result=?,next_retry=0 WHERE id=?", (payload, ident))
        return True

    def mark(self, ident, state):
        with self.db:
            self.db.execute('UPDATE commands SET state=? WHERE id=?', (state, ident))

    def reopen_for_resume(self, ident):
        """After EMERGENCY_PAUSED RESULT is ACKed, resume patrol on the same journal row."""
        with self.db:
            changed = self.db.execute(
                "UPDATE commands SET state='IN_FLIGHT', result=NULL WHERE id=? AND state IN ('RESULT','ACKED')",
                (ident,))
            if changed.rowcount != 1:
                raise Rejected('RESUME_OWNERSHIP_MISMATCH')

    def attempted(self, ident, now):
        row = self.get(ident)
        delay = min(5.0, 0.5 * 2 ** min(row['attempts'], 4))
        with self.db:
            self.db.execute('UPDATE commands SET attempts=attempts+1,next_retry=? WHERE id=?', (now + delay, ident))

    def cancel(self, value):
        ident, owner = value['commandId'], (value['missionId'], value['missionStepId'])
        row = self.get(ident)
        if row and (row['workflow'], row['step']) != owner:
            raise Rejected('CANCEL_OWNERSHIP_MISMATCH')
        old = self.db.execute('SELECT workflow, step FROM cancels WHERE id=?', (ident,)).fetchone()
        if old:
            if tuple(old) != owner:
                raise Rejected('CANCEL_OWNERSHIP_MISMATCH')
            return False
        self.capacity()
        with self.db:
            self.db.execute('INSERT INTO cancels (id, workflow, step) VALUES (?,?,?)', (ident, *owner))
        return True

    def canceled(self, ident):
        return self.db.execute('SELECT 1 FROM cancels WHERE id=?', (ident,)).fetchone() is not None

    def acknowledge(self, ack):
        row = self.get(ack['commandId'])
        if (not row or row['workflow'] != ack['missionId'] or row['step'] != ack['missionStepId']
                or row['result'] is None):
            raise Rejected('RESULT_ACK_OWNERSHIP_MISMATCH')
        self.mark(row['id'], 'ACKED')

    def close(self):
        try:
            if self.db is not None:
                self.db.close()
        finally:
            self.db = None
            if self.lock is not None:
                os.close(self.lock)
                self.lock = None
