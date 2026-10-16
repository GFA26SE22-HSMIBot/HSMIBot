"""Durable bounded journal with atomic transactions across connections."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import sqlite3
import stat
import threading
import time

from robot_gateway.media_paths import open_directory


class QueueError(RuntimeError):
    """Persistence is unavailable or at capacity; the event was not accepted."""


class Store:
    def __init__(self, config, clock=time.time):
        self.config = config
        self.clock = clock
        self.lock = threading.RLock()
        self.directory = Path(config.state_dir)
        self.dir_fd = None
        self.db = None
        try:
            self.dir_fd = open_directory(str(self.directory), create=True)
            info = os.fstat(self.dir_fd)
            if info.st_uid != os.geteuid() or info.st_mode & 0o077:
                raise QueueError('state_directory_must_be_private_and_owned')
            for name in ('queue.sqlite3', 'queue.sqlite3-wal', 'queue.sqlite3-shm',
                         'worker.lock'):
                try:
                    info = os.stat(name, dir_fd=self.dir_fd, follow_symlinks=False)
                    if (not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or
                            info.st_uid != os.geteuid() or info.st_mode & 0o077):
                        raise QueueError('unsafe_state_file')
                except FileNotFoundError:
                    pass
            fd = os.open('queue.sqlite3', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
                         0o600, dir_fd=self.dir_fd)
            os.close(fd)
            # Linux /proc descriptor path pins the verified state directory.
            self.db = sqlite3.connect(f'/proc/self/fd/{self.dir_fd}/queue.sqlite3',
                                      timeout=1.0, check_same_thread=False)
            self.db.row_factory = sqlite3.Row
            self.db.execute('PRAGMA journal_mode=WAL')
            self.db.execute('PRAGMA synchronous=FULL')
            self.db.execute('PRAGMA wal_autocheckpoint=64')
            self.db.execute('PRAGMA journal_size_limit=262144')
            page_size = self.db.execute('PRAGMA page_size').fetchone()[0]
            self.db.execute('PRAGMA max_page_count=' + str(
                max(16, config.max_state_bytes // page_size)))
            self._schema()
        except BaseException:
            self.close()
            raise

    @contextmanager
    def _write(self):
        # SQLite's connection context alone starts a transaction only at DML;
        # SELECT/check/UPDATE sequences need an explicit cross-process write lock.
        with self.lock:
            self.db.execute('BEGIN IMMEDIATE')
            try:
                yield
                self.db.commit()
            except BaseException:
                self.db.rollback()
                raise

    def _schema(self):
        with self._write():
            self.db.execute('''CREATE TABLE IF NOT EXISTS jobs (
                key TEXT PRIMARY KEY, event TEXT NOT NULL, status TEXT NOT NULL,
                attempts INTEGER NOT NULL DEFAULT 0, next_at REAL NOT NULL DEFAULT 0,
                checksum TEXT, receipt TEXT, error TEXT, created_at REAL NOT NULL,
                updated_at REAL NOT NULL, source_path TEXT)''')
            columns = {row['name'] for row in self.db.execute('PRAGMA table_info(jobs)')}
            if 'source_path' not in columns:
                self.db.execute('ALTER TABLE jobs ADD COLUMN source_path TEXT')
                rows = self.db.execute('SELECT key,event FROM jobs').fetchall()
                for row in rows:
                    path = json.loads(row['event'])['capture'].get('file_path')
                    self.db.execute('UPDATE jobs SET source_path=? WHERE key=?',
                                    (path, row['key']))
            self.db.execute('CREATE INDEX IF NOT EXISTS jobs_due ON jobs(status,next_at)')
            self.db.execute('CREATE INDEX IF NOT EXISTS jobs_path ON jobs(source_path)')
            self.db.execute('''CREATE TABLE IF NOT EXISTS announcements (
                key TEXT PRIMARY KEY, event TEXT NOT NULL,
                created_at REAL NOT NULL, updated_at REAL NOT NULL)''')
            self.db.execute('''CREATE TABLE IF NOT EXISTS orphans (
                path TEXT PRIMARY KEY, size INTEGER NOT NULL, mtime_ns INTEGER NOT NULL,
                status TEXT NOT NULL DEFAULT 'RECONCILIATION_REQUIRED')''')
            # Preserve any journal produced by the initial uncommitted Media v1.
            rows = self.db.execute("SELECT * FROM jobs WHERE status='DEFERRED'").fetchall()
            for row in rows:
                if json.loads(row['event'])['mode'] == 'STREAM':
                    self.db.execute('''INSERT OR IGNORE INTO announcements
                        VALUES(?,?,?,?)''', (row['key'], row['event'],
                                             row['created_at'], row['updated_at']))
                    self.db.execute('DELETE FROM jobs WHERE key=?', (row['key'],))

    def _capacity(self, adding=False):
        with os.scandir(self.dir_fd) as entries:
            used = sum(e.stat(follow_symlinks=False).st_size for e in entries
                       if e.name.startswith('queue.sqlite3'))
        if used >= self.config.max_state_bytes:
            raise QueueError('state_size_limit')
        space = os.fstatvfs(self.dir_fd)
        if space.f_bavail * space.f_frsize < self.config.min_free_bytes:
            raise QueueError('disk_space_limit')
        if adding:
            count = sum(self.db.execute(f'SELECT count(*) FROM {table}').fetchone()[0]
                        for table in ('jobs', 'announcements', 'orphans'))
            if count >= self.config.max_jobs:
                raise QueueError('queue_capacity')

    def ingest(self, event):
        key = event['idempotency_key']
        encoded = json.dumps(event, sort_keys=True, separators=(',', ':'))
        stream = event['mode'] == 'STREAM'
        table = 'announcements' if stream else 'jobs'
        source_path = event['capture'].get('file_path')
        with self._write():
            previous = self.db.execute(f'SELECT event FROM {table} WHERE key=?',
                                       (key,)).fetchone()
            if previous:
                if previous['event'] != encoded:
                    raise QueueError('conflicting_duplicate')
                self.db.execute('DELETE FROM orphans WHERE path=?', (source_path,))
                return False
            orphan = self.db.execute('SELECT 1 FROM orphans WHERE path=?',
                                     (source_path,)).fetchone()
            self._capacity(adding=not orphan)
            now = self.clock()
            if stream:
                self.db.execute('INSERT INTO announcements VALUES(?,?,?,?)',
                                (key, encoded, now, now))
            else:
                self.db.execute('''INSERT INTO jobs
                    (key,event,status,created_at,updated_at,source_path)
                    VALUES (?,?,'PENDING',?,?,?)''',
                                (key, encoded, now, now, source_path))
            self.db.execute('DELETE FROM orphans WHERE path=?', (source_path,))
        return True

    def recover(self):
        with self._write():
            self.db.execute('''UPDATE jobs SET
                status=CASE WHEN attempts>=? THEN 'FAILED' ELSE 'RETRY_WAIT' END,
                next_at=0,error='interrupted_upload',updated_at=?
                WHERE status='UPLOADING' ''',
                            (self.config.max_attempts, self.clock()))

    def claim(self):
        with self._write():
            self._capacity()
            row = self.db.execute('''SELECT * FROM jobs WHERE
                status IN ('PENDING','RETRY_WAIT') AND next_at<=?
                ORDER BY created_at,key LIMIT 1''', (self.clock(),)).fetchone()
            if row is None:
                return None
            if row['attempts'] >= self.config.max_attempts:
                self.db.execute('''UPDATE jobs SET status='FAILED',error='retry_exhausted',
                    updated_at=? WHERE key=?''', (self.clock(), row['key']))
                return None
            self.db.execute('''UPDATE jobs SET status='UPLOADING',attempts=attempts+1,
                updated_at=? WHERE key=?''', (self.clock(), row['key']))
            return self.get(row['key'])

    def get(self, key):
        with self.lock:
            row = self.db.execute('SELECT * FROM jobs WHERE key=?', (key,)).fetchone()
            if row is None:
                return None
            result = dict(row)
            result['event'] = json.loads(result['event'])
            return result

    def update(self, key, status, *, error=None, next_at=0, checksum=None, receipt=None):
        with self._write():
            self.db.execute('''UPDATE jobs SET status=?,error=?,next_at=?,
                checksum=COALESCE(?,checksum),receipt=COALESCE(?,receipt),
                updated_at=? WHERE key=?''',
                            (status, error, next_at, checksum,
                             json.dumps(receipt) if receipt is not None else None,
                             self.clock(), key))

    def pin_checksum(self, key, checksum):
        with self._write():
            previous = self.get(key)['checksum']
            if previous is not None and previous != checksum:
                return False
            self.db.execute('UPDATE jobs SET checksum=? WHERE key=?', (checksum, key))
            return True

    def summary(self):
        with self.lock:
            result = dict(self.db.execute(
                'SELECT status,count(*) FROM jobs GROUP BY status').fetchall())
            streams = self.db.execute('SELECT count(*) FROM announcements').fetchone()[0]
            if streams:
                result['DEFERRED'] = streams
            result['ORPHANS'] = self.db.execute('SELECT count(*) FROM orphans').fetchone()[0]
            return result

    def retry(self, key):
        """Explicit operator replay, preserving checksum and original budget."""
        with self._write():
            row = self.get(key)
            if (row is None or row['status'] not in ('FAILED', 'RECONCILIATION_REQUIRED')
                    or row['attempts'] >= self.config.max_attempts):
                raise QueueError('retry_not_permitted')
            self.db.execute('''UPDATE jobs SET status='RETRY_WAIT',next_at=0,
                error='operator_retry',updated_at=? WHERE key=?''',
                            (self.clock(), key))

    def discover(self):
        """Record flat-directory candidates only; never fabricate capture events."""
        fd = open_directory(self.config.media_root)
        found = 0
        try:
            with os.scandir(fd) as entries:
                for entry in entries:
                    if Path(entry.name).suffix.lower() not in ('.jpg', '.mp4'):
                        continue
                    info = entry.stat(follow_symlinks=False)
                    if not stat.S_ISREG(info.st_mode) or info.st_size == 0:
                        continue
                    path = str(Path(self.config.producer_media_root) / entry.name)
                    with self._write():
                        if self.db.execute('SELECT 1 FROM jobs WHERE source_path=?',
                                           (path,)).fetchone():
                            continue
                        if self.db.execute('SELECT 1 FROM orphans WHERE path=?',
                                           (path,)).fetchone():
                            continue
                        self._capacity(adding=True)
                        self.db.execute('INSERT INTO orphans(path,size,mtime_ns) VALUES(?,?,?)',
                                        (path, info.st_size, info.st_mtime_ns))
                    found += 1
        finally:
            os.close(fd)
        return found

    def close(self):
        with self.lock:
            if self.db is not None:
                self.db.close()
                self.db = None
            if self.dir_fd is not None:
                os.close(self.dir_fd)
                self.dir_fd = None
