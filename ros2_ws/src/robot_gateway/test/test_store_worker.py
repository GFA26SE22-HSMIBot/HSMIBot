from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path

import pytest

from conftest import MockTransport
from robot_gateway.events import parse_result
from robot_gateway.store import QueueError, Store
from robot_gateway.upload_client import UploadError
from robot_gateway.worker import Worker


@pytest.mark.parametrize('mode', ['SNAPSHOT', 'VIDEO'])
def test_upload_pipeline(enabled, store, capture, mode):
    event = parse_result(json.dumps(capture(mode)), enabled)
    store.ingest(event)
    transport = MockTransport()
    worker = Worker(enabled, store, transport)
    assert worker.tick()
    assert store.get(event['idempotency_key'])['status'] == 'UPLOADED'
    assert not store.ingest(event)
    assert not worker.tick()
    assert len(transport.assets) == 1


def test_conflicting_duplicate(store, event):
    store.ingest(event)
    altered = deepcopy(event)
    altered['capture']['width'] += 1
    with pytest.raises(QueueError, match='conflicting_duplicate'):
        store.ingest(altered)


def test_retry_and_ambiguous_commit(enabled, store, event):
    now = [100.0]
    store.clock = lambda: now[0]
    store.ingest(event)
    transport = MockTransport([UploadError('network_error', retryable=True)])
    worker = Worker(enabled, store, transport, rng=lambda a, b: b)
    assert worker.tick()
    assert store.get(event['idempotency_key'])['status'] == 'RETRY_WAIT'
    assert not worker.tick()
    now[0] += 10
    assert worker.tick()
    assert store.get(event['idempotency_key'])['status'] == 'UPLOADED'
    assert len(transport.assets) == 1
    assert len(transport.calls) == 2


def test_retry_budget(enabled, store, event):
    cfg = replace(enabled, max_attempts=2)
    store.config = cfg
    store.clock = lambda: 100.0
    store.ingest(event)
    transport = MockTransport([UploadError('http_503', True)] * 3)
    worker = Worker(cfg, store, transport)
    worker.tick()
    store.clock = lambda: 1000.0
    worker.tick()
    assert store.get(event['idempotency_key'])['status'] == 'FAILED'
    assert not worker.tick()
    assert len(transport.calls) == 2


@pytest.mark.parametrize('code', ['http_400', 'http_401', 'http_403', 'http_409', 'http_413'])
def test_permanent_failure(enabled, store, event, code):
    store.ingest(event)
    Worker(enabled, store, MockTransport([UploadError(code)])).tick()
    assert store.get(event['idempotency_key'])['status'] == 'FAILED'


def test_restart_recovers_claim(config, event):
    first = Store(config)
    first.ingest(event)
    first.claim()
    first.close()
    second = Store(config)
    try:
        second.recover()
        job = second.get(event['idempotency_key'])
        assert job['status'] == 'RETRY_WAIT'
        assert job['attempts'] == 1
        assert not second.ingest(event)
    finally:
        second.close()


def test_restart_budget_exhaustion(config, event):
    cfg = replace(config, max_attempts=1)
    queue = Store(cfg)
    try:
        queue.ingest(event)
        queue.claim()
        queue.recover()
        assert queue.get(event['idempotency_key'])['status'] == 'FAILED'
    finally:
        queue.close()


def test_restart_after_backend_commit(enabled, event):
    transport = MockTransport([UploadError('network_error', retryable=True)])
    first = Store(enabled)
    first.ingest(event)
    first.clock = lambda: 100.0
    Worker(enabled, first, transport).tick()
    first.close()
    second = Store(enabled)
    try:
        second.recover()
        Worker(enabled, second, transport).tick()
        result = second.get(event['idempotency_key'])
        assert result['status'] == 'UPLOADED'
        assert result['attempts'] == 2
        assert len(transport.assets) == 1
    finally:
        second.close()


def test_media_failure_needs_reconciliation(enabled, store, event):
    store.ingest(event)
    (Path(enabled.media_root) / 'sample.jpg').unlink()
    transport = MockTransport()
    Worker(enabled, store, transport).tick()
    assert store.get(event['idempotency_key'])['status'] == 'RECONCILIATION_REQUIRED'
    assert not transport.calls


def test_changed_checksum_not_reuploaded(enabled, store, event):
    store.ingest(event)
    store.pin_checksum(event['idempotency_key'], 'wrong')
    transport = MockTransport()
    Worker(enabled, store, transport).tick()
    assert store.get(event['idempotency_key'])['status'] == 'RECONCILIATION_REQUIRED'
    assert not transport.calls


def test_disabled_upload_and_stream(config, store, capture):
    stream = parse_result(json.dumps(capture('STREAM')), config)
    store.ingest(stream)
    transport = MockTransport()
    assert not Worker(config, store, transport).tick()
    assert store.summary()['DEFERRED'] == 1
    assert not transport.calls


def test_queue_and_disk_limits(config, event):
    queue = Store(replace(config, max_jobs=1))
    try:
        queue.ingest(event)
        assert not queue.ingest(event)  # Dedup works even at capacity.
        other = deepcopy(event)
        other['idempotency_key'] = 'another'
        with pytest.raises(QueueError, match='queue_capacity'):
            queue.ingest(other)
        queue.config = replace(config, min_free_bytes=10**30)
        with pytest.raises(QueueError, match='disk_space_limit'):
            queue.claim()
        queue.config = replace(config, max_state_bytes=1)
        with pytest.raises(QueueError, match='state_size_limit'):
            queue.claim()
    finally:
        queue.close()


def test_discovery_never_guesses_metadata(config, store, capture):
    capture()
    assert store.discover() == 1
    assert store.discover() == 0
    assert store.summary() == {'ORPHANS': 1}
    assert store.claim() is None


def test_discovery_ignores_known_and_symlink(config, store, event):
    store.ingest(event)
    (Path(config.media_root) / 'link.jpg').symlink_to('/etc/passwd')
    assert store.discover() == 0


def test_single_worker_and_graceful_shutdown(config, store):
    worker = Worker(config, store, MockTransport())
    worker.start()
    other = Worker(config, store, MockTransport())
    try:
        with pytest.raises(BlockingIOError):
            other.start()
    finally:
        worker.close()
    assert worker.thread is None


def test_genuine_event_resolves_orphan_at_capacity(config, event):
    queue = Store(replace(config, max_jobs=1))
    try:
        assert queue.discover() == 1
        assert queue.ingest(event)
        assert queue.summary() == {'PENDING': 1, 'ORPHANS': 0}
    finally:
        queue.close()


def test_operator_retry_preserves_budget(store, event):
    store.ingest(event)
    job = store.claim()
    store.update(job['key'], 'RECONCILIATION_REQUIRED', error='file_unavailable')
    store.retry(job['key'])
    assert store.get(job['key'])['status'] == 'RETRY_WAIT'
    assert store.get(job['key'])['attempts'] == 1
    with pytest.raises(QueueError):
        store.retry(job['key'])


def test_insecure_state_directory(config):
    directory = Path(config.state_dir)
    directory.mkdir(mode=0o755)
    with pytest.raises(QueueError, match='state_directory'):
        Store(config)


def test_symlink_database_rejected(config, tmp_path):
    directory = Path(config.state_dir)
    directory.mkdir(mode=0o700)
    target = tmp_path / 'target'
    target.write_text('must not change')
    (directory / 'queue.sqlite3').symlink_to(target)
    with pytest.raises(QueueError, match='unsafe_state_file'):
        Store(config)
    assert target.read_text() == 'must not change'
