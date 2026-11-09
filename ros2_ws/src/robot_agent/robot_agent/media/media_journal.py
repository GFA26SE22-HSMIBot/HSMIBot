"""SQLite WAL journal: commit work intent before invoking external effects."""

import json
import sqlite3
import time
import uuid


def request_id(value):
    """Return a canonical UUID, never a filesystem path supplied by the server."""
    return str(uuid.UUID(str(value)))


class MediaJournal:
    """Single-owner journal; the runtime holds the storage root process lock."""

    def __init__(self, root, clock=time.time):
        self.clock = clock
        path = root / 'journal.sqlite3'
        if path.is_symlink():
            raise ValueError('Journal must not be a symlink')
        self.db = sqlite3.connect(str(path))
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.execute('PRAGMA synchronous=FULL')
        self.db.execute('CREATE TABLE IF NOT EXISTS jobs (id TEXT PRIMARY KEY, body TEXT NOT NULL)')
        self.db.execute('CREATE TABLE IF NOT EXISTS context (id INTEGER PRIMARY KEY CHECK(id=1), origin TEXT, robot INTEGER)')
        self.db.commit()

    def bind_backend(self, origin, robot):
        """Changing Backend/Robot must use an explicitly reviewed separate storage root."""
        with self.db:
            previous = self.db.execute('SELECT origin,robot FROM context WHERE id=1').fetchone()
            if previous and previous != (origin, robot):
                raise ValueError('Storage root belongs to a different Backend/Robot')
            self.db.execute('INSERT OR IGNORE INTO context VALUES (1,?,?)', (origin, robot))

    def accept(self, remote):
        """Persist immutable job identity before claim; old claims without a journal are uncertain."""
        identity = request_id(remote['requestId'])
        media_id = remote['media']['id']
        if remote.get('mode') != 'SNAPSHOT' or type(media_id) is not int or media_id <= 0:
            raise ValueError('Only reserved JPEG SNAPSHOT jobs are supported')
        current = self.get(identity)
        binding = {key: remote[key] for key in ('houseId', 'robotId', 'mode', 'origin')}
        binding['media_id'] = media_id
        if current:
            if any(current[key] != value for key, value in binding.items()):
                raise ValueError('Capture identity changed')
            return current
        state = 'RECEIVED' if remote['captureStatus'] == 'QUEUED' else 'UNCERTAIN'
        job = dict(binding, request_id=identity, capture_state=state,
                   ai_state='PENDING', upload_state='PENDING', claim_token=remote.get('claimToken'),
                   manifest=None, reported=False, created_at=self.clock(),
                   ai_attempts=0, upload_attempts=0, ai_next=0, upload_next=0)
        if remote['captureStatus'] == 'LOCAL_READY':
            job['manifest'] = remote['localManifest']
            job['capture_state'] = 'REMOTE_READY'
        with self.db:
            self.db.execute('INSERT INTO jobs VALUES (?,?)', (identity, self._json(job)))
        return job

    def get(self, identity):
        row = self.db.execute('SELECT body FROM jobs WHERE id=?', (request_id(identity),)).fetchone()
        return json.loads(row[0]) if row else None

    def jobs(self):
        return [json.loads(row[0]) for row in self.db.execute('SELECT body FROM jobs ORDER BY id')]

    def update(self, identity, **changes):
        if set(changes) & {'request_id', 'houseId', 'robotId', 'mode', 'origin', 'media_id'}:
            raise ValueError('Job identity is immutable')
        with self.db:
            job = self.get(identity)
            if job is None:
                raise ValueError('Unknown capture')
            job.update(changes)
            self.db.execute('UPDATE jobs SET body=? WHERE id=?', (self._json(job), job['request_id']))
        return job

    @staticmethod
    def _json(job):
        return json.dumps(job, separators=(',', ':'), allow_nan=False)

    def close(self):
        self.db.close()
