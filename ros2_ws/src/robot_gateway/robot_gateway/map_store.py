"""Independent bounded M5 cache/proposal journal. Never writes World Model files."""

from contextlib import contextmanager
import hashlib
import json
import os
import sqlite3
import stat
import threading

from robot_gateway.map_catalog import validate_catalog
from robot_gateway.map_models import MapError, Snapshot
from robot_gateway.media_paths import open_directory
from robot_gateway.realtime_protocol import canonical, command_hash, epoch


class MapStore:
    def __init__(self, config):
        self.config = config
        self.lock = threading.RLock()
        self.dir_fd = self.db = None
        try:
            self.dir_fd = open_directory(config.state_dir, create=True)
            info = os.fstat(self.dir_fd)
            if info.st_uid != os.geteuid() or info.st_mode & 0o077:
                raise MapError('UNSAFE_MAP_STATE')
            for name in ('maps.sqlite3','maps.sqlite3-wal','maps.sqlite3-shm'):
                try:
                    info = os.stat(name,dir_fd=self.dir_fd,follow_symlinks=False)
                    if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or info.st_nlink != 1 or info.st_mode & 0o077:
                        raise MapError('UNSAFE_MAP_STATE')
                except FileNotFoundError:
                    pass
            fd = os.open('maps.sqlite3',os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW,0o600,dir_fd=self.dir_fd)
            os.fsync(fd); os.close(fd); os.fsync(self.dir_fd)
            self.db = sqlite3.connect(f'/proc/self/fd/{self.dir_fd}/maps.sqlite3',timeout=1,check_same_thread=False)
            self.db.execute('PRAGMA journal_mode=WAL')
            self.db.execute('PRAGMA synchronous=FULL')
            self.db.execute('PRAGMA max_page_count=4096')
            self.db.execute('PRAGMA wal_autocheckpoint=32')
            self.db.execute('PRAGMA journal_size_limit=131072')
            with self.write():
                self.db.execute('CREATE TABLE IF NOT EXISTS identity(id INTEGER PRIMARY KEY CHECK(id=1), value TEXT)')
                identity = canonical([config.robot_id,config.map_id,config.map_frame])
                self.db.execute('INSERT OR IGNORE INTO identity VALUES(1,?)',(identity,))
                if self.db.execute('SELECT value FROM identity WHERE id=1').fetchone()[0] != identity:
                    raise MapError('MAP_STATE_IDENTITY_MISMATCH')
                self.db.execute('CREATE TABLE IF NOT EXISTS snapshot(id INTEGER PRIMARY KEY CHECK(id=1), metadata TEXT, data BLOB)')
                self.db.execute('CREATE TABLE IF NOT EXISTS proposals(id TEXT PRIMARY KEY,digest TEXT,version INTEGER,body TEXT,result TEXT)')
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

    def capacity(self):
        space = os.fstatvfs(self.dir_fd)
        if space.f_bavail*space.f_frsize < self.config.min_free_bytes:
            raise MapError('MAP_STORAGE_FULL')

    def load(self):
        with self.lock:
            row = self.db.execute('SELECT metadata,data FROM snapshot WHERE id=1').fetchone()
        if row is None:
            return None
        metadata = json.loads(row[0])
        identity_metadata = dict(metadata)
        transfer_id = identity_metadata.pop('transfer_id',None)
        if (len(row[1]) > self.config.map_max_cells+4096 or
                transfer_id != hashlib.sha256(canonical(identity_metadata).encode()).hexdigest() or
                metadata['map_id'] != self.config.map_id or metadata['frame_id'] != self.config.map_frame or
                hashlib.sha256(row[1]).hexdigest() != metadata['compressed_sha256']):
            raise MapError('MAP_CACHE_IDENTITY_OR_CHECKSUM')
        return Snapshot(metadata,row[1])

    def save(self, snapshot):
        with self.write():
            self.capacity()
            self.db.execute('INSERT OR REPLACE INTO snapshot VALUES(1,?,?)',
                            (canonical(snapshot.metadata),snapshot.compressed))

    def stage(self, message, snapshot, active_catalog, active_hash, now):
        ident, digest, body = message['message_id'], command_hash(message), message['payload']
        result = dict(schema_version=1,status='REJECTED',code='VALIDATION_FAILED',
                      config_version=body['config_version'],activation='BLOCKED',catalog_hash=None)
        with self.write():
            old = self.db.execute('SELECT digest,result FROM proposals WHERE id=?',(ident,)).fetchone()
            if old:
                if old[0] != digest:
                    raise MapError('CATALOG_MESSAGE_ID_CONFLICT')
                return json.loads(old[1])
            self.capacity()
            if self.db.execute('SELECT count(*) FROM proposals').fetchone()[0] >= 128:
                raise MapError('CATALOG_PROPOSAL_LIMIT')
            try:
                sent, expires = epoch(message['timestamp']), epoch(message['expires_at'])
                if not sent <= now+self.config.realtime_clock_skew or expires <= now or not 0 < expires-sent <= self.config.realtime_command_ttl:
                    raise MapError('CATALOG_EXPIRED_OR_INVALID_DEADLINE')
                if not self.config.catalog_sync_enabled:
                    raise MapError('CATALOG_SYNC_DISABLED')
                if snapshot is None or active_catalog is None:
                    raise MapError('CATALOG_ACTIVE_IDENTITY_UNAVAILABLE')
                if (body['map_id'] != self.config.map_id or body['snapshot_hash'] != snapshot.metadata['snapshot_hash']
                        or body['base_catalog_hash'] != active_hash
                        or body['catalog']['map']['map_version'] != active_catalog['map']['map_version']):
                    raise MapError('CATALOG_VERSION_CONFLICT')
                digest_catalog = validate_catalog(body['catalog'],self.config)
                previous = self.db.execute("SELECT version,body FROM proposals WHERE json_extract(result,'$.status')='STAGED_NOT_ACTIVE' ORDER BY version DESC LIMIT 1").fetchone()
                if previous and (body['config_version'] < previous[0] or
                        body['config_version'] == previous[0] and canonical(body) != previous[1]):
                    raise MapError('CATALOG_STALE_OR_CONFLICT')
                result.update(status='STAGED_NOT_ACTIVE',code='ACTIVATION_NOT_IMPLEMENTED',catalog_hash=digest_catalog)
            except MapError as exc:
                result['code'] = str(exc)
            self.db.execute('INSERT INTO proposals VALUES(?,?,?,?,?)',
                            (ident,digest,body['config_version'],canonical(body),canonical(result)))
        return result

    def close(self):
        if self.db is not None:
            self.db.close(); self.db = None
        if self.dir_fd is not None:
            os.close(self.dir_fd); self.dir_fd = None
