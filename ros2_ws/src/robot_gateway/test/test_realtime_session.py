import asyncio
from dataclasses import replace
from pathlib import Path
import sqlite3
import threading

import pytest

from robot_gateway.realtime_journal import JournalWorker
from robot_gateway.realtime_protocol import ProtocolError
from robot_gateway.realtime_session import RealtimeSession
from robot_gateway.realtime_store import RealtimeError, RealtimeStore
from realtime_helpers import command, rt_config


def test_disabled_session_does_not_connect(config):
    class ForbiddenTransport:
        def connect(self,*args):
            pytest.fail('disabled realtime attempted network I/O')
    session = RealtimeSession(config,None,None,None,threading.Event(),transport=ForbiddenTransport())
    asyncio.run(session.run())
    assert session.connections==0


def test_bounded_journal_and_shutdown():
    fault, entered, release = threading.Event(), threading.Event(), threading.Event()
    worker = JournalWorker(1,fault)
    def block():
        entered.set()
        assert release.wait(3)
    try:
        active=worker.submit(block)
        assert entered.wait(2)
        queued=worker.submit(lambda:42)
        overflow=worker.submit(lambda:43)
        with pytest.raises(RealtimeError,match='WORK_QUEUE_FULL'): overflow.result()
        assert fault.is_set()
        release.set()
        active.result(2)
        assert queued.result(2)==42
    finally:
        release.set()
        worker.close()
    assert not worker.thread.is_alive()


def test_semantic_error_does_not_disarm_storage():
    fault=threading.Event()
    worker=JournalWorker(2,fault)
    def bad(): raise ProtocolError('INVALID_UNICODE')
    try:
        with pytest.raises(ProtocolError): worker.submit(bad).result(2)
        assert not fault.is_set()
        assert worker.submit(lambda:True).result(2)
    finally: worker.close()


def test_disk_error_disarms_without_killing_worker():
    fault=threading.Event()
    worker=JournalWorker(2,fault)
    def bad(): raise sqlite3.OperationalError('synthetic disk full')
    try:
        with pytest.raises(sqlite3.Error): worker.submit(bad).result(2)
        assert fault.is_set()
        assert worker.submit(lambda:True).result(2)
    finally: worker.close()


def test_fresh_authorization_only_after_proven_no_publication(config,tmp_path):
    cfg=rt_config(config,tmp_path)
    store=RealtimeStore(cfg)
    try:
        first=command(cfg)
        store.receive(first)
        store.disconnect('session-1')
        assert store.get_command(first['message_id'])['state']=='NOT_PUBLISHED'
        second=command(cfg,ident='new-authorization',session='session-2')
        row,fresh=store.receive(second)
        assert fresh and row['state']=='RECEIVED'
        assert store.begin_publish(second['message_id'],'session-2')['state']=='PUBLISH_INTENT'
        store.disconnect('session-2')
        third=command(cfg,ident='unsafe-retry',session='session-3')
        assert store.receive(third)[0]['state']=='REJECTED'
    finally: store.close()


def test_transient_reconnect_backoff_is_bounded(config,tmp_path):
    from contextlib import asynccontextmanager
    from robot_gateway.realtime_transport import TransportError
    cfg=rt_config(config,tmp_path)
    delays=[]
    class FailingTransport:
        attempts=0
        @asynccontextmanager
        async def connect(self,*args):
            self.attempts+=1
            if self.attempts==3: session.stop_requested.set()
            raise TransportError('SYNTHETIC_NETWORK_FAILURE')
            yield
    transport=FailingTransport()
    session=RealtimeSession(cfg,None,None,None,threading.Event(),transport=transport,
        rng=lambda low,high: delays.append((low,high)) or high)
    asyncio.run(session.run())
    assert transport.attempts==3
    assert delays==[(0.01,0.02),(0.02,0.04)]


@pytest.mark.parametrize('version', [None,'15.0.1'])
def test_missing_or_wrong_dependency_is_controlled(config,tmp_path,monkeypatch,version):
    from importlib.metadata import PackageNotFoundError
    from robot_gateway.realtime_transport import TransportError,WssTransport
    cfg=rt_config(config,tmp_path)
    def installed(name):
        if version is None: raise PackageNotFoundError(name)
        return version
    monkeypatch.setattr('importlib.metadata.version',installed)
    async def run():
        with pytest.raises(TransportError) as caught:
            async with WssTransport().connect(cfg,'fake-token'): pass
        assert caught.value.blocked
    asyncio.run(run())


def test_submissions_after_shutdown_fail_without_hanging():
    worker=JournalWorker(1,threading.Event())
    worker.close()
    with pytest.raises(RealtimeError,match='JOURNAL_STOPPED'):
        worker.submit(lambda:True).result(timeout=0.1)
