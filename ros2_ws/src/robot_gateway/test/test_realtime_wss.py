from dataclasses import replace
import json
from pathlib import Path
import subprocess
import threading
import time

import pytest

from robot_gateway.realtime_protocol import canonical, envelope
from robot_gateway.realtime_session import RealtimeSession
from robot_gateway.realtime_store import RealtimeStore
from robot_gateway.realtime_journal import JournalWorker
from mock_realtime_backend import MockRealtimeBackend, wait_until
from realtime_helpers import command, result, rt_config


@pytest.fixture(scope='module')
def wss_certificate(tmp_path_factory):
    root = tmp_path_factory.mktemp('m4-tls')
    cert, key = root/'certificate.pem', root/'private-key.pem'
    subprocess.run(['openssl','req','-x509','-newkey','rsa:2048','-nodes',
        '-keyout',str(key),'-out',str(cert),'-days','1','-subj','/CN=localhost',
        '-addext','subjectAltName=DNS:localhost'],check=True,
        stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    return cert, key


@pytest.fixture
def backend(config, tmp_path, wss_certificate):
    cfg = rt_config(config, tmp_path)
    server = MockRealtimeBackend(cfg, *wss_certificate).start()
    cfg = replace(cfg, realtime_url=f'wss://localhost:{server.port}/api/v1/robot/realtime',
                  realtime_ca_file=str(wss_certificate[0]))
    yield cfg, server
    server.close()


class Harness:
    def __init__(self, cfg):
        self.store = RealtimeStore(cfg)
        self.store.acquire()
        self.store.disconnect()
        self.fault = threading.Event()
        self.logs, self.queued = [], []
        self.journal = JournalWorker(cfg.realtime_work_queue, self.fault)
        self.session = RealtimeSession(cfg, self.store, self.journal,
            lambda ident: self.queued.append(ident) is None, self.fault,
            log=lambda **fields: self.logs.append(fields))

    def start(self):
        self.session.start()
        return self

    def close(self):
        self.session.close()
        self.journal.close()
        self.store.close()


@pytest.fixture
def harness(backend):
    cfg, server = backend
    h = Harness(cfg).start()
    yield h
    h.close()


def test_authenticated_session_and_heartbeat(backend, harness):
    cfg, server = backend
    wait_until(lambda: harness.session.ready)
    wait_until(lambda: any(m['type']=='robot.heartbeat' for m in server.messages))
    assert harness.session.state == 'ONLINE'
    assert not server.errors
    assert 'fake-realtime-token' not in json.dumps(harness.logs)


def test_event_ack_loss_replays_same_identity(backend):
    cfg, server = backend
    server.drop_ack_once = True
    h = Harness(cfg)
    h.store.ingest_ros('step.result', canonical(result(status='FAILED',error='synthetic')))
    row = h.store.next_event(0)
    h.start()
    try:
        wait_until(lambda: int(h.store.meta('acked')) == 1)
        assert server.event_receives[row['id']] == 2
        assert len(server.events) == 1
        payload = server.events[row['id']]['payload']
        assert payload['status'] == 'FAILED'
    finally:
        h.close()


def test_commit_before_disconnect_is_resumed(backend):
    cfg, server = backend
    server.close_after_commit = True
    h = Harness(cfg)
    h.store.ingest_ros('step.result', canonical(result()))
    h.start()
    try:
        wait_until(lambda: h.session.connections >= 2)
        wait_until(lambda: int(h.store.meta('acked')) == 1)
        assert len(server.events) == 1
        assert len(server.resumes) >= 2
    finally:
        h.close()


def test_duplicate_command_and_disconnect_never_republishes(backend, harness):
    cfg, server = backend
    h = harness
    wait_until(lambda: h.session.ready)
    msg = command(cfg)
    server.send(msg)
    wait_until(lambda: len(h.queued) == 1)
    h.journal.submit(h.store.begin_publish, msg['message_id'], server.session).result(2)
    h.journal.submit(h.store.published, msg['message_id']).result(2)
    server.send(msg)
    time.sleep(0.1)
    assert len(h.queued) == 1
    server.drop()
    wait_until(lambda: h.session.connections >= 2 and h.session.ready)
    assert h.store.get_command(msg['message_id'])['state'] == 'DELIVERY_UNCERTAIN'
    server.send(msg)
    time.sleep(0.1)
    assert len(h.queued) == 1
    server.send(command(cfg, ident='new-transport-id'))
    wait_until(lambda: h.store.get_command('new-transport-id') is not None)
    assert h.store.get_command('new-transport-id')['state'] == 'REJECTED'


def test_heartbeat_failure_causes_bounded_reconnect(backend):
    cfg, server = backend
    server.ack_heartbeats = False
    h = Harness(cfg).start()
    try:
        wait_until(lambda: h.session.connections >= 2)
        assert any(log.get('code')=='HEARTBEAT_TIMEOUT' for log in h.logs)
    finally:
        h.close()


def test_auth_rejection_waits_for_rotated_credential(backend):
    cfg, server = backend
    server.reject_auth = True
    h = Harness(cfg).start()
    try:
        wait_until(lambda: h.session.state == 'AUTH_BLOCKED')
        count = server.requests
        time.sleep(0.15)
        assert server.requests == count == 1
        server.reject_auth = False
        server.tokens.add('fake-rotated-token')
        Path(cfg.realtime_token_file).write_text('fake-rotated-token')
        wait_until(lambda: h.session.ready)
        assert server.requests == 2
    finally:
        h.close()


def test_rotation_reconnects_without_replaying_received_command(backend, harness):
    cfg, server = backend
    h = harness
    wait_until(lambda: h.session.ready)
    msg = command(cfg)
    server.send(msg)
    wait_until(lambda: len(h.queued) == 1)
    server.tokens.add('fake-rotated-token')
    Path(cfg.realtime_token_file).write_text('fake-rotated-token')
    wait_until(lambda: h.session.connections >= 2 and h.session.ready)
    assert h.store.get_command(msg['message_id'])['state'] == 'NOT_PUBLISHED'
    server.send(msg)
    time.sleep(0.1)
    assert len(h.queued) == 1


@pytest.mark.parametrize('change,code', [
    ({'realtime_ca_file':''}, 'TLS_VERIFICATION_FAILED'),
    ({'hostname':True}, 'TLS_VERIFICATION_FAILED'),
])
def test_tls_trust_and_hostname(backend, change, code):
    cfg, server = backend
    if 'hostname' in change:
        cfg = replace(cfg, realtime_url=cfg.realtime_url.replace('localhost','127.0.0.1'))
    else:
        cfg = replace(cfg, **change)
    h = Harness(cfg).start()
    try:
        wait_until(lambda: h.session.last_error == code)
        assert not h.session.ready
        assert server.requests == 0
    finally:
        h.close()


def test_redirect_is_never_followed(backend, wss_certificate):
    cfg, server = backend
    sink = MockRealtimeBackend(cfg,*wss_certificate).start()
    server.redirect = f'wss://localhost:{sink.port}/api/v1/robot/realtime'
    h = Harness(cfg).start()
    try:
        wait_until(lambda: h.session.last_error == 'REDIRECT_FORBIDDEN')
        assert sink.requests == 0
        assert not h.session.ready
    finally:
        h.close()
        sink.close()


def test_future_resume_cursor_disarms_commands(backend):
    cfg, server = backend
    server.force_cursor = 50
    h = Harness(cfg).start()
    try:
        wait_until(lambda: h.session.last_error == 'RESUME_GAP')
        assert not h.session.ready
        assert not h.queued
    finally:
        h.close()


def test_zone_latest_snapshot_and_shutdown(backend, harness):
    cfg, server = backend
    h = harness
    wait_until(lambda: h.session.ready)
    for x in range(20):
        h.journal.submit(h.store.ingest_ros, 'zone.current', canonical(dict(
            map_id='map',zone_id=None,zone_name=None,x=x,y=0))).result(2)
    wait_until(lambda: any(m['type']=='zone.current' and m['payload']['x']==19 for m in server.messages))
    assert len([m for m in server.messages if m['type']=='zone.current']) <= 2
    h.session.close()
    assert h.session.thread is None


def test_stale_session_and_expired_commands_never_enqueue(backend, harness):
    cfg, server = backend
    h = harness
    wait_until(lambda: h.session.ready)
    msg = command(cfg, session='stale-session')
    server.send(msg, bind_session=False)
    wait_until(lambda: any(m['type']=='error' and m['payload']['code']=='STALE_SESSION' for m in server.messages))
    assert h.store.get_command(msg['message_id']) is None
    expired = command(cfg, ident='expired', now=time.time()-40)
    server.send(expired)
    wait_until(lambda: h.store.get_command('expired') is not None)
    assert h.store.get_command('expired')['error']=='COMMAND_EXPIRED'
    assert not h.queued


def test_conflicting_id_does_not_change_original_command(backend, harness):
    cfg, server = backend
    h = harness
    wait_until(lambda: h.session.ready)
    original = command(cfg)
    server.send(original)
    wait_until(lambda: len(h.queued)==1)
    original_hash = h.store.get_command(original['message_id'])['hash']
    from copy import deepcopy
    changed = deepcopy(original)
    changed['payload']['params']['duration_seconds']=2
    server.send(changed)
    wait_until(lambda: any(m['type']=='error' and m['payload']['code']=='ID_CONFLICT' for m in server.messages))
    assert h.store.get_command(original['message_id'])['hash']==original_hash
    assert len(h.queued)==1 and not h.fault.is_set()


@pytest.mark.parametrize('version,expiry', [(2,3600),(1,-1)])
def test_negotiation_and_expired_auth_disarm(backend, version, expiry):
    cfg, server = backend
    server.protocol_version,server.token_expiry_seconds=version,expiry
    h=Harness(cfg).start()
    try:
        wait_until(lambda: h.session.state in ('AUTH_BLOCKED','DEGRADED'))
        assert not h.session.ready and not h.queued
    finally: h.close()


def test_event_retry_budget_resumes_durable_backend_commit(backend):
    cfg,server=backend
    server.ack_events=False
    h=Harness(cfg)
    h.store.ingest_ros('step.result',canonical(result()))
    row=h.store.next_event(0)
    h.start()
    try:
        wait_until(lambda:h.session.connections>=2)
        wait_until(lambda:int(h.store.meta('acked'))==1)
        assert server.event_receives[row['id']]==cfg.realtime_event_attempts
        assert len(server.events)==1
    finally:h.close()


@pytest.mark.parametrize('retryable', [True,False])
def test_backend_error_retry_policy(backend,harness,retryable):
    cfg,server=backend
    wait_until(lambda:harness.session.ready)
    before=harness.session.connections
    server.send(envelope(cfg,'error',dict(code='BACKEND_UNAVAILABLE',retryable=retryable,ros_published=False)))
    if retryable:
        wait_until(lambda:harness.session.connections>before)
    else:
        wait_until(lambda:harness.session.state=='AUTH_BLOCKED')
        time.sleep(0.1)
        assert harness.session.connections==before


def test_unicode_result_fits_utf8_wire_limit(backend):
    cfg,server=backend
    h=Harness(cfg)
    payload=result(output={'text':'🙂'*7000})
    h.store.ingest_ros('step.result',json.dumps(payload,ensure_ascii=False))
    h.start()
    try:
        wait_until(lambda:int(h.store.meta('acked'))==1)
        assert next(iter(server.events.values()))['payload']==payload
    finally:h.close()
