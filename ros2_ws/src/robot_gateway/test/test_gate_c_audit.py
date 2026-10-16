"""Regression cases found during the Gate C code audit."""

from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
import sqlite3
import threading
import time

import pytest

from robot_gateway.events import parse_result
from robot_gateway.service import Ingestor
from robot_gateway.store import QueueError, Store
from robot_gateway.upload_client import HttpsUploader, UploadError
from robot_gateway.worker import Worker
from conftest import MockTransport


@pytest.mark.parametrize('field', ['width', 'size_bytes'])
def test_huge_integer_is_rejected_without_callback_failure(config, store, capture, field):
    raw = json.dumps(capture(**{field: 10 ** 400}))
    assert Ingestor(config, store).accept(raw) == 'REJECTED'


@pytest.mark.parametrize('field', ['workflow_id', 'file_path', 'topic'])
def test_surrogate_input_is_rejected(config, store, capture, field):
    payload = capture()
    if field == 'workflow_id':
        payload[field] = '\ud800'
    else:
        payload['output'][field] = '/prefix/\ud800'
    assert Ingestor(config, store).accept(json.dumps(payload)) == 'REJECTED'


def test_stream_is_not_an_upload_job(config, store, capture):
    event = parse_result(json.dumps(capture('STREAM')), config)
    assert store.ingest(event)
    assert store.db.execute('SELECT count(*) FROM jobs').fetchone()[0] == 0
    assert store.summary()['DEFERRED'] == 1


class SlowCapacityStore(Store):
    def _capacity(self, adding=False):
        super()._capacity(adding)
        time.sleep(0.03)


def _concurrent(queues, function):
    barrier = threading.Barrier(2)

    def call(queue):
        barrier.wait(timeout=2)
        return function(queue)

    with ThreadPoolExecutor(max_workers=2) as pool:
        futures = [pool.submit(call, q) for q in queues]
        return [f.result(timeout=5) for f in futures]


def test_duplicate_ingestion_across_connections(config, event):
    queues = [SlowCapacityStore(config), SlowCapacityStore(config)]
    try:
        assert sorted(_concurrent(queues, lambda q: q.ingest(event))) == [False, True]
    finally:
        for q in queues:
            q.close()


def test_capacity_is_atomic_across_connections(config, event):
    cfg = replace(config, max_jobs=1)
    queues = [SlowCapacityStore(cfg), SlowCapacityStore(cfg)]
    other = deepcopy(event)
    other['idempotency_key'] = 'different'
    events = {id(queues[0]): event, id(queues[1]): other}

    def ingest(queue):
        try:
            return queue.ingest(events[id(queue)])
        except QueueError:
            return False

    try:
        assert sorted(_concurrent(queues, ingest)) == [False, True]
        assert queues[0].db.execute('SELECT count(*) FROM jobs').fetchone()[0] == 1
    finally:
        for q in queues:
            q.close()


def test_claim_is_atomic_across_connections(config, event):
    def clock():
        time.sleep(0.03)
        return 100.0

    queues = [Store(config, clock), Store(config, clock)]
    try:
        queues[0].ingest(event)
        results = _concurrent(queues, lambda q: q.claim())
        assert sum(row is not None for row in results) == 1
        assert queues[0].get(event['idempotency_key'])['attempts'] == 1
    finally:
        for q in queues:
            q.close()


def test_stream_never_uploads_even_when_enabled(enabled, store, capture):
    store.ingest(parse_result(json.dumps(capture('STREAM')), enabled))
    transport = MockTransport()
    assert not Worker(enabled, store, transport).tick()
    assert not transport.calls
    assert store.db.execute('SELECT count(*) FROM jobs').fetchone()[0] == 0


@pytest.mark.parametrize('status', ['FAILED', 'CANCELED', 'RUNNING', 'PENDING'])
def test_only_successful_nested_capture_creates_jobs(config, store, capture, status):
    payload = capture()
    payload['status'] = status
    assert Ingestor(config, store).accept(json.dumps(payload)) == 'IGNORED'
    assert store.db.execute('SELECT count(*) FROM jobs').fetchone()[0] == 0


def test_top_level_action_and_request_fields_do_not_trigger_upload(config, store, capture):
    payload = capture()
    payload['action'] = 'CAPTURE_MEDIA'
    payload['mode'] = 'SNAPSHOT'
    payload['type'] = 'EXECUTE_ACTION'
    payload['output']['action'] = 'PLAY_AUDIO'
    assert Ingestor(config, store).accept(json.dumps(payload)) == 'IGNORED'
    assert store.summary() == {'ORPHANS': 0}


@pytest.mark.parametrize('raw', ['\ud800', '{"status":"FAILED","status":"SUCCEEDED"}'])
def test_encoding_and_duplicate_keys_fail_closed(config, store, raw):
    assert Ingestor(config, store).accept(raw) == 'REJECTED'


@pytest.mark.parametrize('change', [
    {'token_file': 12}, {'ca_file': None}, {'upload_url': 42},
    {'token_file': 'relative'}, {'upload_url': 'https://host/path\r\n'},
    {'upload_url': 'https://host/páth'}, {'robot_id': '\ud800'},
])
def test_invalid_configuration_is_rejected(config, change):
    with pytest.raises(ValueError):
        replace(config, **change)


def test_default_upload_never_opens_connection(config, event, monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail('default configuration attempted a network connection')
    monkeypatch.setattr('http.client.HTTPSConnection', forbidden)
    with pytest.raises(UploadError, match='upload_disabled'):
        HttpsUploader(config).upload(event, None, 'unused')


def test_upload_network_does_not_hold_ingestion_lock(enabled, store, event):
    entered, release = threading.Event(), threading.Event()

    class BlockingTransport(MockTransport):
        def upload(self, event, stream, checksum):
            entered.set()
            assert release.wait(3)
            return super().upload(event, stream, checksum)

    store.ingest(event)
    worker = Worker(enabled, store, BlockingTransport())
    thread = threading.Thread(target=worker.tick)
    thread.start()
    try:
        assert entered.wait(3)
        other = deepcopy(event)
        other['idempotency_key'] = 'other-event'
        with ThreadPoolExecutor(max_workers=1) as pool:
            result = pool.submit(store.ingest, other)
            try:
                assert result.result(timeout=1)
            finally:
                release.set()
    finally:
        release.set()
        thread.join(timeout=3)
    assert not thread.is_alive()


def test_state_symlink_parent_does_not_create_external_directory(config, tmp_path):
    target = tmp_path / 'outside'
    target.mkdir()
    link = tmp_path / 'link'
    link.symlink_to(target)
    cfg = replace(config, state_dir=str(link / 'state'))
    with pytest.raises(OSError):
        Store(cfg)
    assert not (target / 'state').exists()


def test_existing_journal_migrates_without_losing_events(config, event, capture):
    directory = Path(config.state_dir)
    directory.mkdir(mode=0o700)
    path = directory / 'queue.sqlite3'
    stream = parse_result(json.dumps(capture('STREAM')), config)
    legacy = sqlite3.connect(str(path))
    legacy.execute('''CREATE TABLE jobs (
        key TEXT PRIMARY KEY,event TEXT NOT NULL,status TEXT NOT NULL,
        attempts INTEGER NOT NULL DEFAULT 0,next_at REAL NOT NULL DEFAULT 0,
        checksum TEXT,receipt TEXT,error TEXT,created_at REAL NOT NULL,
        updated_at REAL NOT NULL)''')
    for data, status, attempts in [(event, 'UPLOADING', 1), (stream, 'DEFERRED', 0)]:
        legacy.execute('''INSERT INTO jobs
            (key,event,status,attempts,created_at,updated_at) VALUES(?,?,?,?,1,1)''',
                       (data['idempotency_key'], json.dumps(data, sort_keys=True,
                        separators=(',', ':')), status, attempts))
    legacy.commit()
    legacy.close()
    path.chmod(0o600)
    queue = Store(config)
    try:
        assert queue.db.execute('SELECT count(*) FROM jobs').fetchone()[0] == 1
        assert queue.db.execute('SELECT count(*) FROM announcements').fetchone()[0] == 1
        assert queue.get(event['idempotency_key'])['source_path'] == event['capture']['file_path']
        queue.recover()
        assert queue.get(event['idempotency_key'])['status'] == 'RETRY_WAIT'
        assert queue.get(event['idempotency_key'])['attempts'] == 1
        assert not queue.ingest(stream)
    finally:
        queue.close()


def test_event_and_orphan_update_roll_back_together(store, event):
    store.discover()
    store.db.execute('''CREATE TRIGGER fail_orphan_delete BEFORE DELETE ON orphans
        BEGIN SELECT RAISE(ABORT, 'test failure'); END''')
    with pytest.raises(sqlite3.IntegrityError):
        store.ingest(event)
    assert store.summary() == {'ORPHANS': 1}
    assert not store.db.in_transaction


def test_checksum_pin_is_atomic_across_connections(config, event):
    class SlowGetStore(Store):
        def get(self, key):
            result = super().get(key)
            time.sleep(0.03)
            return result

    queues = [SlowGetStore(config), SlowGetStore(config)]
    checksums = {id(queues[0]): 'a' * 64, id(queues[1]): 'b' * 64}
    try:
        queues[0].ingest(event)
        results = _concurrent(queues, lambda q: q.pin_checksum(
            event['idempotency_key'], checksums[id(q)]))
        assert sorted(results) == [False, True]
    finally:
        for queue in queues:
            queue.close()
