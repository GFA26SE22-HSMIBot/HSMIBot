from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
import sqlite3
import threading
import time

import pytest

from robot_gateway.realtime_protocol import utc_timestamp, canonical
from robot_gateway.realtime_store import RealtimeError, RealtimeStore
from realtime_helpers import command, result, rt_config


@pytest.fixture
def rt(config, tmp_path):
    cfg = rt_config(config, tmp_path)
    store = RealtimeStore(cfg)
    yield cfg, store
    store.close()


def test_durable_identity_and_dedup(rt):
    cfg, store = rt
    msg = command(cfg)
    first, fresh = store.receive(msg)
    assert fresh and first['state'] == 'RECEIVED'
    assert store.receive(msg)[1] is False
    changed = deepcopy(msg)
    changed['payload']['params']['duration_seconds'] = 2
    with pytest.raises(RealtimeError, match='ID_CONFLICT'):
        store.receive(changed)
    assert store.begin_publish(first['id'], 'session-1')['state'] == 'PUBLISH_INTENT'
    store.published(first['id'])
    assert store.begin_publish(first['id'], 'session-1') is None
    assert store.receive(command(cfg, ident='new-id'))[0]['state'] == 'REJECTED'
    assert store.receive(command(cfg, ident='other-step', step='step-2'))[0]['error'] == 'STEP_UNRESOLVED'


@pytest.mark.parametrize('stage,expected', [('RECEIVED','NOT_PUBLISHED'),
    ('PUBLISH_INTENT','DELIVERY_UNCERTAIN'), ('PUBLISHED','DELIVERY_UNCERTAIN')])
def test_crash_recovery_never_replays(config, tmp_path, stage, expected):
    cfg = rt_config(config, tmp_path)
    msg = command(cfg)
    first = RealtimeStore(cfg)
    first.receive(msg)
    if stage != 'RECEIVED': first.begin_publish(msg['message_id'], 'session-1')
    if stage == 'PUBLISHED': first.published(msg['message_id'])
    stream = first.stream_id
    first.close()
    second = RealtimeStore(cfg)
    try:
        second.disconnect()
        assert second.stream_id == stream
        assert second.get_command(msg['message_id'])['state'] == expected
        assert second.begin_publish(msg['message_id'], 'new-session') is None
        duplicate = deepcopy(msg)
        duplicate['session_id'] = 'new-session'
        assert second.receive(duplicate)[1] is False
        assert second.get_command(msg['message_id'])['state'] == expected
    finally:
        second.close()


@pytest.mark.parametrize('change,code', [
    ({'type':'NOTIFY','action':'LOG_EVENT'}, 'BACKEND_OWNED_ACTION'),
    ({'type':'NOTIFY','action':'PUSH_ALERT'}, 'BACKEND_OWNED_ACTION'),
    ({'type':'NAVIGATE','action':'PUSH_ALERT'}, 'BACKEND_OWNED_ACTION'),
    ({'action':'UNKNOWN'}, 'UNSUPPORTED_ROBOT_ACTION'),
])
def test_backend_owned_and_unknown_rejected(rt, change, code):
    cfg, store = rt
    row, _ = store.receive(command(cfg, **change))
    assert row['state'] == 'REJECTED' and row['error'] == code
    assert store.begin_publish(row['id'], 'session-1') is None
    assert store.next_event(0)['kind'] == 'command.status'


def test_expiry_and_not_armed(rt):
    cfg, store = rt
    expired = command(cfg, now=time.time()-40)
    assert store.receive(expired)[0]['error'] == 'COMMAND_EXPIRED'
    assert store.receive(command(cfg, ident='future', now=time.time()+100))[0]['error'] == 'INVALID_COMMAND_DEADLINE'
    assert store.receive(command(cfg, ident='not-armed'), False)[0]['error'] == 'SESSION_NOT_ARMED'


def test_deadline_rechecked_at_intent(rt):
    cfg, store = rt
    msg = command(cfg)
    store.receive(msg)
    store.clock = lambda: time.time()+100
    assert store.begin_publish(msg['message_id'], 'session-1') is None
    assert store.get_command(msg['message_id'])['state'] == 'NOT_PUBLISHED'


def test_late_publish_does_not_downgrade_result(rt):
    cfg, store = rt
    msg = command(cfg)
    store.receive(msg)
    store.begin_publish(msg['message_id'], 'session-1')
    raw = canonical(result())
    ident = store.ingest_ros('step.result', raw)
    store.published(msg['message_id'])
    assert store.get_command(msg['message_id'])['state'] == 'RESULT_OBSERVED'
    assert store.ingest_ros('step.result', raw) == ident
    assert store.db.execute("SELECT count(*) FROM outbox WHERE kind='step.result'").fetchone()[0] == 1


def test_cancel_ack_does_not_terminate_step(rt):
    cfg, store = rt
    step = command(cfg)
    store.receive(step)
    store.begin_publish(step['message_id'], 'session-1')
    store.published(step['message_id'])
    cancel = command(cfg, ident='cancel-1', kind='step.cancel', parent=step['message_id'])
    assert store.receive(cancel)[0]['state'] == 'RECEIVED'
    store.begin_publish('cancel-1', 'session-1')
    store.published('cancel-1')
    store.ingest_ros('cancel.result', canonical(dict(workflow_id='run-1',step_id='step-1',
        success=True,message='Cancellation requested',data={})))
    assert store.get_command('cancel-1')['state'] == 'RESULT_OBSERVED'
    assert store.get_command(step['message_id'])['state'] == 'PUBLISHED'
    another = command(cfg, ident='cancel-2', kind='step.cancel', parent=step['message_id'])
    assert store.receive(another)[0]['error'] == 'CANCEL_ALREADY_SUBMITTED'


def test_results_uncorrelated_and_original(rt):
    cfg, store = rt
    for status in ('SUCCEEDED','FAILED','CANCELED'):
        payload = result(status=status)
        store.ingest_ros('step.result', canonical(payload))
    store.ingest_ros('step.result', canonical(result(workflow_id=None,step_id=None)))
    assert all(r[0] is None for r in store.db.execute('SELECT correlation FROM outbox'))
    assert json.loads(store.next_event(0)['payload']) == result()


def test_zone_coalesces_without_reliable_sequence(rt):
    cfg, store = rt
    for x in range(100):
        store.ingest_ros('zone.current', canonical(dict(map_id='map',zone_id=None,
                          zone_name=None,x=x,y=0)))
    assert json.loads(store.latest_zone()['payload'])['x'] == 99
    assert int(store.meta('seq')) == 0
    assert store.db.execute('SELECT count(*) FROM telemetry').fetchone()[0] == 1


def test_ack_resume_and_retention(rt):
    cfg, store = rt
    store.ingest_ros('step.result', canonical(result()))
    store.ingest_ros('step.result', canonical(result(step='other')))
    first, second = store.next_event(0), store.next_event(1)
    with pytest.raises(RealtimeError): store.acknowledge(2, second['id'])
    store.acknowledge(1, first['id'])
    assert store.next_event(0)['id'] == first['id']  # Replay after lost Backend state.
    assert store.resume(store.stream_id, 0) == 0
    store.acknowledge(1, first['id'])
    store.acknowledge(2, second['id'])
    with pytest.raises(RealtimeError): store.resume(store.stream_id, 3)
    assert store.prune() == 0
    store.clock = lambda: time.time()+90000
    assert store.prune() == 2
    with pytest.raises(RealtimeError, match='RESUME_GAP'): store.resume(store.stream_id, 0)


def test_queue_limits_and_rollback(rt):
    cfg, store = rt
    store.config = replace(cfg, realtime_max_records=1)
    store.ingest_ros('step.result', canonical(result()))
    with pytest.raises(RealtimeError, match='QUEUE_FULL'):
        store.ingest_ros('step.result', canonical(result(step='next')))
    assert int(store.meta('seq')) == 1
    store.config = replace(cfg, min_free_bytes=10**30)
    with pytest.raises(RealtimeError): store.receive(command(cfg))
    assert not store.db.in_transaction


def test_concurrent_duplicate_and_claim(config, tmp_path):
    cfg = rt_config(config, tmp_path)
    stores = [RealtimeStore(cfg), RealtimeStore(cfg)]
    barrier = threading.Barrier(2)
    msg = command(cfg)
    def receive(store):
        barrier.wait()
        return store.receive(msg)[1]
    try:
        with ThreadPoolExecutor(2) as pool:
            assert sorted(pool.map(receive, stores)) == [False, True]
        def claim(store):
            barrier.wait()
            return store.begin_publish(msg['message_id'], 'session-1')
        with ThreadPoolExecutor(2) as pool:
            assert sum(x is not None for x in pool.map(claim, stores)) == 1
    finally:
        for store in stores: store.close()


def test_process_lock_and_state_permissions(config, tmp_path):
    cfg = rt_config(config, tmp_path)
    first, second = RealtimeStore(cfg), RealtimeStore(cfg)
    try:
        first.acquire()
        with pytest.raises(BlockingIOError): second.acquire()
    finally:
        first.close(); second.close()


def test_failed_intent_transaction_does_not_authorize_publication(rt):
    cfg,store=rt
    msg=command(cfg)
    store.receive(msg)
    store.db.execute('''CREATE TRIGGER synthetic_full BEFORE INSERT ON outbox
        BEGIN SELECT RAISE(ABORT,'synthetic disk failure'); END''')
    with pytest.raises(sqlite3.Error):store.begin_publish(msg['message_id'],'session-1')
    assert store.get_command(msg['message_id'])['state']=='RECEIVED'
    assert int(store.meta('seq'))==0
    assert not store.db.in_transaction


def test_state_identity_and_private_file_protection(config,tmp_path):
    cfg=rt_config(config,tmp_path)
    first=RealtimeStore(cfg)
    first.close()
    with pytest.raises(RealtimeError,match='STATE_IDENTITY_MISMATCH'):
        RealtimeStore(replace(cfg,robot_id='different'))
    path=Path(cfg.state_dir)/'realtime.sqlite3'
    path.chmod(0o644)
    with pytest.raises(RealtimeError,match='UNSAFE_STATE_FILE'):RealtimeStore(cfg)


def test_realtime_symlink_file_never_overwrites_target(config,tmp_path):
    cfg=rt_config(config,tmp_path)
    root=Path(cfg.state_dir)
    root.mkdir(mode=0o700)
    target=tmp_path/'synthetic-private-file'
    target.write_text('unchanged')
    (root/'realtime.sqlite3').symlink_to(target)
    with pytest.raises(RealtimeError,match='UNSAFE_STATE_FILE'):RealtimeStore(cfg)
    assert target.read_text()=='unchanged'


def test_late_conflicting_result_never_downgrades_command(rt):
    cfg,store=rt
    msg=command(cfg)
    store.receive(msg)
    store.begin_publish(msg['message_id'],'session-1')
    store.ingest_ros('step.result',canonical(result()))
    store.ingest_ros('step.result',canonical(result(status='FAILED',error='late conflicting evidence')))
    assert store.get_command(msg['message_id'])['state']=='RESULT_OBSERVED'
    assert store.db.execute("SELECT count(*) FROM outbox WHERE kind='step.result'").fetchone()[0]==2


def test_cli_prune_requires_exclusive_gateway_lock(rt, monkeypatch):
    from robot_gateway.cli import main
    cfg, store = rt
    store.acquire()
    monkeypatch.setattr('robot_gateway.cli.load_config', lambda _: cfg)
    with pytest.raises(BlockingIOError):
        main(['--config', '/synthetic-config', '--realtime-prune-acked'])
    # Read-only inspection remains usable while the managed Gateway owns the lock.
    assert main(['--config', '/synthetic-config', '--realtime-status']) == 0
