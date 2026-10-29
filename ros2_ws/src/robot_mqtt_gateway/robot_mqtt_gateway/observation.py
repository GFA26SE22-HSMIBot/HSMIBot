"""Local C8 evidence only. No ROS, transport, credential or Journal construction."""

import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import sqlite3
import stat
import time
import uuid

from robot_mqtt_gateway.protocol import canonical, decode, fingerprint, instant, validate


def private_path(path, directory=False):
    path = Path(path)
    info = path.lstat()
    if (path.resolve() != path or info.st_uid != os.getuid() or info.st_mode & 0o077 or
            not (stat.S_ISDIR(info.st_mode) if directory else stat.S_ISREG(info.st_mode))):
        raise ValueError('UNSAFE_OBSERVATION_PATH')
    return path


def process_start(pid, proc=Path('/proc')):
    fields = (proc / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()
    if fields[0] in ('Z', 'X'):
        raise ValueError('PROCESS_NOT_RUNNING')
    return fields[19]


class Snapshot:
    """Exclusive per-launch directory; stale/conflicting directories block startup."""

    def __init__(self, directory):
        self.directory = Path(directory)
        if not self.directory.is_absolute() or self.directory.resolve() != self.directory:
            raise ValueError('UNSAFE_OBSERVATION_PATH')
        self.directory.mkdir(mode=0o700, exist_ok=False)
        private_path(self.directory, directory=True)
        self.identity = dict(instance=uuid.uuid4().hex, pid=os.getpid(),
                             start=process_start(os.getpid()))

    def write(self, **fields):
        payload = dict(fields, **self.identity, observed_monotonic=time.monotonic())
        temporary = self.directory / 'next.json'
        fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
        with os.fdopen(fd, 'w') as output:
            json.dump(payload, output, sort_keys=True)
        os.replace(temporary, self.directory / 'status.json')


def ready_snapshot(directory, ids, instance=None, proc=Path('/proc')):
    directory = private_path(directory, directory=True)
    path = private_path(directory / 'status.json')
    if path.stat().st_size > 16384:
        raise ValueError('OBSERVATION_TOO_LARGE')
    row = decode(path.read_bytes(), limit=16384)
    age = time.monotonic() - row['observed_monotonic']
    if not math.isfinite(age) or not 0 <= age <= 7:
        raise ValueError('STALE_OBSERVATION')
    if (type(row['pid']) is not int or row['pid'] < 1 or
            not isinstance(row['instance'], str) or len(row['instance']) != 32 or
            (instance is not None and row['instance'] != instance) or
            row['expected_command_ids'] != ids or
            any(type(value) is not int for value in row['expected_command_ids'])):
        raise ValueError('OBSERVATION_OWNER_OR_SCOPE_MISMATCH')
    pid = row['pid']
    fd = os.pidfd_open(pid)
    try:
        args = (proc / str(pid) / 'cmdline').read_bytes().split(b'\0')
        if (process_start(pid, proc) != row['start'] or
                not any(args[i:i+2] == [b'-m', b'robot_mqtt_gateway'] for i in range(len(args)))):
            raise ValueError('OBSERVATION_PROCESS_MISMATCH')
        poller = select.poll()
        poller.register(fd, select.POLLIN)
        if poller.poll(0):
            raise ValueError('OBSERVATION_PROCESS_EXITED')
    finally:
        os.close(fd)
    if row['lifecycle'] != 'running' or any(row[key] is not True for key in
            ('mqtt_connected', 'ros_wait_graph_ready', 'authority_valid', 'clock_consistent')):
        raise ValueError('GATEWAY_NOT_READY')
    return row


def inspect_ack(directory, namespace, ids):
    """Post-stop read-only inspection. Never acquire a Journal writer or ignore WAL."""
    directory = private_path(directory, directory=True)
    lock = private_path(directory / 'instance.lock')
    fd = os.open(lock, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        # immutable=1 is safe only with the writer fenced and no pending WAL.
        # mode=ro alone can create/write SQLite shared-memory sidecars.
        for name in ('journal.sqlite3-wal', 'journal.sqlite3-shm'):
            path = directory / name
            if path.exists() or path.is_symlink():
                private_path(path)
                if name.endswith('-wal') and path.stat().st_size:
                    raise ValueError('WAL_PRESENT_REQUIRES_REVIEW')
        path = private_path(directory / 'journal.sqlite3')
        db = sqlite3.connect(path.as_uri() + '?mode=ro&immutable=1', uri=True, timeout=1)
        try:
            db.row_factory = sqlite3.Row
            db.execute('PRAGMA query_only=ON')
            if dict(db.execute('SELECT key,value FROM metadata')) != dict(
                    version='2', namespace=namespace, robot='hsmibot'):
                raise ValueError('JOURNAL_NAMESPACE_MISMATCH')
            rows = db.execute('SELECT * FROM commands WHERE id=? OR (workflow=? AND step=?)', ids).fetchall()
            if len(rows) != 1:
                raise ValueError('MISSING_OR_CONFLICTING_COMMAND')
            row = dict(rows[0])
            if [row['id'], row['workflow'], row['step']] != ids:
                raise ValueError('JOURNAL_SCOPE_MISMATCH')
            command = decode(row['command'])
            validate(command, 'COMMAND')
            if ([command[key] for key in ('commandId', 'missionId', 'missionStepId')] != ids or
                    fingerprint(command) != row['fingerprint']):
                raise ValueError('JOURNAL_COMMAND_CONFLICT')
            result = decode(row['result']) if row['result'] else None
            if result is not None:
                validate(result, 'STEP_RESULT')
                if [result[key] for key in ('commandId', 'missionId', 'missionStepId')] != ids:
                    raise ValueError('JOURNAL_RESULT_CONFLICT')
            acked = row['state'] == 'ACKED' and result is not None
            return dict(event='C8_JOURNAL_INSPECTED', expected_command_ids=ids,
                        namespace=namespace, state=row['state'], acked=acked,
                        result_status=result['status'] if result else None,
                        result_sha256=hashlib.sha256(canonical(result).encode()).hexdigest() if result else None,
                        command_fingerprint=row['fingerprint'], ros_workflow=row['ros_workflow'],
                        ros_step=row['ros_step'], live_execution_verified=False)
        finally:
            db.close()
    finally:
        os.close(fd)


def gateway_exited(row, container_id, started_at):
    """Validate allowlisted Docker metadata captured AFTER wait for the owned ID.

    Input is evidence supplied by the live operator, not an offline attestation.
    A stop command's exit status alone cannot meet these checks.
    """
    if (len(container_id) != 64 or any(c not in '0123456789abcdef' for c in container_id) or
            row['id'] != container_id or row['name'] != '/hsmibot-c8-mqtt-gateway' or
            row['started_at'] != started_at):
        raise ValueError('GATEWAY_CONTAINER_OWNER_CHANGED')
    began, ended = instant(started_at), instant(row['finished_at'])
    if (began <= 0 or ended < began or row['status'] != 'exited' or
            row['running'] is not False or type(row['pid']) is not int or row['pid'] != 0 or
            type(row['exit_code']) is not int or row['exit_code'] != 0 or
            type(row['restart_count']) is not int or row['restart_count'] != 0 or
            row['oom_killed'] is not False or row['error'] != ''):
        raise ValueError('GATEWAY_CLEAN_EXIT_UNCONFIRMED')
    return dict(event='OWNED_GATEWAY_EXIT_CONFIRMED', container_id=container_id,
                started_at=started_at, finished_at=row['finished_at'], exit_code=0,
                restart_count=0, pid=0)
