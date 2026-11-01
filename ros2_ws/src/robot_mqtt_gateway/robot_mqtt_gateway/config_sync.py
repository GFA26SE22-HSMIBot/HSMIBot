"""Explicit manual requests only: authenticated HTTPS, durable local state and idle apply.

Runs inside the existing FULL Gateway. HTTP work stays off its 50 ms engine loop.
No ROS/motor imports, no latest-version polling and no writes to tracked configs.
"""

from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import queue
import re
import sqlite3
import ssl
import stat
import threading
import time
from urllib.parse import urlsplit
import urllib.error
import urllib.request

from robot_agent.configuration import AppliedConfiguration, ConfigurationError, LocalMap, HASH, UUID, MAX_BYTES, decode, identifier, keys, target_permitted
from robot_mqtt_gateway.config import private_file

TERMINAL = ('APPLIED', 'SYNC_FAILED', 'MAP_MISMATCH')


def pending(value, robot_id):
    keys(value, 'schemaVersion robotId requestId configVersion snapshotSha256 status')
    if type(value['schemaVersion']) is not int or value['schemaVersion'] != 1:
        raise ConfigurationError('SCHEMA_UNSUPPORTED')
    if identifier(value['robotId']) != robot_id or not isinstance(value['requestId'], str) or not UUID.fullmatch(value['requestId']):
        raise ConfigurationError('CONFIG_INVALID')
    identifier(value['configVersion'])
    if not isinstance(value['snapshotSha256'], str) or not HASH.fullmatch(value['snapshotSha256']) or value['status'] not in ('PENDING_SYNC', 'DEFERRED', 'SYNCING') + TERMINAL:
        raise ConfigurationError('CONFIG_INVALID')
    return value


def notification(raw, robot_id):
    if len(raw) > 4096:
        raise ConfigurationError('CONFIG_INVALID')
    value = decode(raw)
    keys(value, 'schemaVersion type robotId requestId configVersion snapshotSha256')
    if value.pop('type') != 'CONFIG_SYNC_REQUEST':
        raise ConfigurationError('CONFIG_INVALID')
    value['status'] = 'PENDING_SYNC'
    return pending(value, robot_id)


@dataclass(frozen=True)
class Settings:
    base_url: str
    robot_id: int
    key: str
    ca_file: str = ''

    def __post_init__(self):
        u = urlsplit(self.base_url)
        if (u.scheme != 'https' or not u.hostname or u.username is not None or u.password is not None or
                u.path not in ('', '/') or u.query or u.fragment or not self.key or len(self.key) > 4096 or
                any(ord(c) < 33 or ord(c) > 126 for c in self.key)):
            raise ConfigurationError('CONFIG_SYNC_SETTINGS_INVALID')
        identifier(self.robot_id)

    @classmethod
    def from_env(cls, env=None):
        env = os.environ if env is None else env
        url = env.get('HSMIBOT_BACKEND_URL', '').strip()
        if not url:
            return None
        try:
            key = env.get('HSMIBOT_ROBOT_GATEWAY_KEY')
            if not key and env.get('HSMIBOT_ROBOT_GATEWAY_KEY_FILE'):
                key = private_file(env['HSMIBOT_ROBOT_GATEWAY_KEY_FILE'], 4096).decode('ascii').strip()
            return cls(url.rstrip('/'), int(env.get('HSMIBOT_CONFIG_ROBOT_ID', '')),
                       key or '', env.get('HSMIBOT_BACKEND_CA_FILE', ''))
        except (ValueError, OSError, UnicodeError):
            raise ConfigurationError('CONFIG_SYNC_SETTINGS_INVALID') from None


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        raise ConfigurationError('DOWNLOAD_FAILED')


class BackendClient:
    def __init__(self, settings, opener=None):
        self.settings = settings
        context = ssl.create_default_context(cafile=settings.ca_file or None)
        context.minimum_version = ssl.TLSVersion.TLSv1_2
        self.open = opener or urllib.request.build_opener(urllib.request.ProxyHandler({}),
            urllib.request.HTTPSHandler(context=context), NoRedirect()).open

    def call(self, suffix, body=None, raw=False):
        url = self.settings.base_url.rstrip('/') + '/api/gateway/robots/' + str(self.settings.robot_id) + '/configuration-sync/' + suffix
        data = None if body is None else json.dumps(body, separators=(',', ':'), allow_nan=False).encode()
        req = urllib.request.Request(url, data=data, method='GET' if body is None else 'POST', headers={
            'X-Robot-Gateway-Key': self.settings.key, 'Accept': 'application/json', 'Content-Type': 'application/json'})
        try:
            with self.open(req, timeout=5.0) as response:
                if response.status != 200:
                    raise ConfigurationError('DOWNLOAD_FAILED')
                deadline = time.monotonic() + 20.0
                chunks, length = [], 0
                while True:
                    if time.monotonic() >= deadline:
                        raise ConfigurationError('DOWNLOAD_FAILED')
                    chunk = response.read1(min(65536, MAX_BYTES + 1 - length))
                    if not chunk:
                        break
                    length += len(chunk)
                    if length > MAX_BYTES:
                        raise ConfigurationError('CONFIG_INVALID')
                    chunks.append(chunk)
                value = b''.join(chunks)
            if raw:
                return value
            wrapped = decode(value)
            keys(wrapped, 'data')
            return wrapped['data']
        except urllib.error.HTTPError as error:
            raise ConfigurationError('AUTH_FAILED' if error.code in (401, 403) else 'DOWNLOAD_FAILED') from None
        except (OSError, urllib.error.URLError, TimeoutError):
            raise ConfigurationError('DOWNLOAD_FAILED') from None

    def recover(self):
        value = self.call('pending')
        return None if value is None else pending(value, self.settings.robot_id)

    def claim(self, request):
        return pending(self.call('requests/' + request['requestId'] + '/claim', {}), self.settings.robot_id)

    def snapshot(self, request):
        return self.call('requests/' + request['requestId'] + '/snapshot', raw=True)

    def acknowledge(self, body):
        receipt = self.call('requests/' + body['requestId'] + '/ack', body)
        keys(receipt, 'requestId status appliedVersion')
        if receipt['requestId'] != body['requestId'] or receipt['status'] != body['status'] or receipt['appliedVersion'] != body['appliedVersion']:
            raise ConfigurationError('ACK_FAILED')


class RuntimeConfiguration:
    """One atomic WorldModelStore pointer shared with the actual navigation consumer.

    SQLite commits the active snapshot, LKG and ACK outbox together. Restart
    loads/validates the active consumer before retrying any APPLIED receipt.
    """
    def __init__(self, state_dir, local_map=None):
        self.gate = threading.RLock()
        self.syncing = False
        self.active = None
        self.activation_count = 0
        self.local_map = local_map
        self.startup_error = None
        parent = Path(state_dir)
        root = parent / 'configuration'
        if not parent.is_dir() or parent.resolve() != parent or parent.is_symlink():
            raise ConfigurationError('LOCAL_STORAGE_ERROR')
        root.mkdir(mode=0o700, exist_ok=True)
        info = root.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise ConfigurationError('LOCAL_STORAGE_ERROR')
        path = root / 'state.sqlite3'
        if path.exists() or path.is_symlink():
            info = path.lstat()
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
                raise ConfigurationError('LOCAL_STORAGE_ERROR')
        self.db = sqlite3.connect(str(path), check_same_thread=False, timeout=2)
        path.chmod(0o600)
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.execute('PRAGMA synchronous=FULL')
        self.db.executescript('''
            CREATE TABLE IF NOT EXISTS snapshots(slot TEXT PRIMARY KEY, raw BLOB NOT NULL, manifest TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS receipts(request_id TEXT PRIMARY KEY, body TEXT NOT NULL, pending INTEGER NOT NULL);
        ''')
        row = self.db.execute("SELECT raw,manifest FROM snapshots WHERE slot='active'").fetchone()
        if row:
            try:
                self.active = AppliedConfiguration(bytes(row[0]), json.loads(row[1]), self.map())
                self.activation_count += 1
            except Exception:
                # Keep disk evidence/LKG, fence navigation, and do not send a false APPLIED ACK.
                self.startup_error = 'MAP_MISMATCH'

    def map(self):
        if self.local_map is None:
            self.local_map = LocalMap()
        return self.local_map

    @property
    def applied_version(self):
        return None if self.active is None else self.active.document['configVersion']

    @property
    def world_model(self):
        return None if self.active is None else self.active.world_model

    def navigation_permitted(self, params):
        # Sync Now is not required: the target only has to be FREE on the official map. Never during an apply.
        if self.syncing:
            return False
        try:
            return target_permitted(self.map(), params)
        except ConfigurationError:
            return False

    def receipt(self, request, status, code=None):
        return dict(robotId=request['robotId'], requestId=request['requestId'], configVersion=request['configVersion'],
                    appliedVersion=request['configVersion'] if status == 'APPLIED' else self.applied_version,
                    status=status, snapshotSha256=request['snapshotSha256'], errorCode=code)

    def queue_receipt(self, body):
        with self.gate, self.db:
            self.db.execute('INSERT OR REPLACE INTO receipts VALUES(?,?,1)', (body['requestId'], json.dumps(body)))

    def cached(self, request):
        with self.gate:
            row = self.db.execute('SELECT body FROM receipts WHERE request_id=?', (request['requestId'],)).fetchone()
            return None if row is None else json.loads(row[0])

    def apply(self, prepared, idle):
        with self.gate:
            if not idle():
                return self.receipt(prepared.request, 'DEFERRED')
            old = self.active
            if old is not None and (prepared.document['configVersion'] < old.document['configVersion'] or
                    prepared.document['configVersion'] == old.document['configVersion'] and
                    prepared.document['configurationHash'] != old.document['configurationHash']):
                raise ConfigurationError('VERSION_CONFLICT')
            body = self.receipt(prepared.request, 'APPLIED')
            duplicate_version = old is not None and prepared.document['configVersion'] == old.document['configVersion']
            with self.db:
                if not duplicate_version:
                    self.db.execute("INSERT OR REPLACE INTO snapshots SELECT 'previous',raw,manifest FROM snapshots WHERE slot='active'")
                    self.db.execute('INSERT OR REPLACE INTO snapshots VALUES(?,?,?)',
                                    ('active', prepared.raw, json.dumps(prepared.request)))
                self.db.execute('INSERT OR REPLACE INTO receipts VALUES(?,?,1)', (body['requestId'], json.dumps(body)))
            # All consumers resolve through this pointer; building it already succeeded before the commit.
            if not duplicate_version:
                self.active = prepared
                self.activation_count += 1
            self.startup_error = None
            self.syncing = False  # Model is live before ACK can let Backend admit another Mission.
            return body

    def outbox(self):
        with self.gate:
            return [json.loads(row[0]) for row in self.db.execute('SELECT body FROM receipts WHERE pending=1 ORDER BY rowid')]

    def delivered(self, request_id):
        with self.gate, self.db:
            self.db.execute('UPDATE receipts SET pending=0 WHERE request_id=?', (request_id,))

    def close(self):
        with self.gate:
            self.db.close()


class UnconfiguredRuntime:
    """No Backend config-sync settings: navigation still checks the official map; effects stay available."""
    def __init__(self, local_map=None):
        self.gate = threading.RLock()
        self.syncing = False
        self.local_map = local_map
    def navigation_permitted(self, params):
        try:
            if self.local_map is None:
                self.local_map = LocalMap()
            return target_permitted(self.local_map, params)
        except ConfigurationError:
            return False
    @property
    def applied_version(self):
        return None
    @property
    def world_model(self):
        return None


class SyncCoordinator:
    def __init__(self, runtime, client, idle, transport, clock=time.monotonic):
        self.runtime, self.client, self.idle, self.transport, self.clock = runtime, client, idle, transport, clock
        self.epoch = None
        self.thread = None
        self.wake = False
        self.retry_at = 0.0
        self.last_error = None
        self.stopped = False

    def tick(self):
        if self.stopped or self.client is None:
            return
        if self.transport.ready and self.epoch != self.transport.epoch:
            self.epoch = self.transport.epoch
            self.wake = True  # Recover only an existing manually-created request, never latest config.
        while True:
            raw = self.transport.pop_config()
            if raw is None:
                break
            try:
                notification(raw, self.client.settings.robot_id)
                self.wake = True
            except ConfigurationError:
                self.last_error = 'CONFIG_INVALID'
        if self.thread is not None and self.thread.is_alive():
            return
        if self.wake and self.clock() >= self.retry_at:
            self.wake = False
            self.thread = threading.Thread(target=self.work, name='manual-config-sync', daemon=True)
            self.thread.start()

    def flush(self):
        for body in self.runtime.outbox():
            if body['status'] == 'APPLIED' and self.runtime.applied_version is None:
                raise ConfigurationError(self.runtime.startup_error or 'APPLY_FAILED')
            self.client.acknowledge(body)
            self.runtime.delivered(body['requestId'])

    def work(self):
        request = None
        try:
            self.flush()
            request = self.client.recover()
            if request is None or self.stopped:
                self.last_error = None
                return
            cached = self.runtime.cached(request)
            if cached is not None:
                if cached['snapshotSha256'] != request['snapshotSha256'] or cached['configVersion'] != request['configVersion']:
                    raise ConfigurationError('VERSION_CONFLICT')
                self.runtime.queue_receipt(cached)
                self.flush()
                return
            claim = self.client.claim(request)
            if any(claim[k] != request[k] for k in ('requestId', 'robotId', 'configVersion', 'snapshotSha256')):
                raise ConfigurationError('CONFIG_INVALID')
            if claim['status'] == 'DEFERRED':
                self.wake = True
                return  # No local fence, cancellation, download or model update during an active Mission.
            if claim['status'] != 'SYNCING':
                return
            with self.runtime.gate:
                local_idle = self.idle()
                if local_idle:
                    self.runtime.syncing = True
            if not local_idle:
                self.client.acknowledge(self.runtime.receipt(request, 'DEFERRED'))
                self.wake = True
                return
            raw = self.client.snapshot(request)
            prepared = AppliedConfiguration(raw, request, self.runtime.map())
            if self.stopped:
                return
            body = self.runtime.apply(prepared, self.idle)
            if body['status'] == 'DEFERRED':
                self.client.acknowledge(body)
                self.wake = True
            else:
                self.flush()
            self.last_error = None
        except ConfigurationError as error:
            self.last_error = error.code
            if request is not None and self.runtime.cached(request) is None:
                status = 'MAP_MISMATCH' if error.code == 'MAP_MISMATCH' else 'SYNC_FAILED'
                try:
                    self.runtime.queue_receipt(self.runtime.receipt(request, status, error.code))
                    self.flush()
                except Exception:
                    self.wake = True
            else:
                self.wake = True
        except Exception:
            self.last_error = 'APPLY_FAILED'
            self.wake = True
            if request is not None:
                try:
                    if self.runtime.cached(request) is None:
                        self.client.acknowledge(self.runtime.receipt(request, 'SYNC_FAILED', 'LOCAL_STORAGE_ERROR'))
                except Exception:
                    pass  # Keep the explicit Backend request fenced/recoverable; never invent APPLIED.
        finally:
            with self.runtime.gate:
                self.runtime.syncing = False
            self.retry_at = self.clock() + 2.0

    def close(self):
        self.stopped = True
        if self.thread is not None:
            self.thread.join(timeout=6.0)
        # An unfinished worker owns the SQLite handle until process exit; never close it under that worker.
        if self.thread is None or not self.thread.is_alive():
            self.runtime.close()
