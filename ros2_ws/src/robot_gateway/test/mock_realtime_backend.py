"""Loopback-only mock of the PROPOSED protocol. No real Backend or business logic."""

import asyncio
from collections import Counter
from http import HTTPStatus
import json
import logging
import ssl
import threading
import time

from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

from robot_gateway.realtime_protocol import SUBPROTOCOL, canonical, envelope, utc_timestamp, validate


def wait_until(predicate, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError('Timed out waiting for synthetic realtime condition')


class MockRealtimeBackend:
    def __init__(self, config, cert, key):
        self.config, self.cert, self.key = config, cert, key
        self.tokens = {'fake-realtime-token'}
        self.ack_heartbeats = self.ack_events = True
        self.drop_ack_once = self.close_after_commit = False
        self.reject_auth = False
        self.redirect = None
        self.force_cursor = None
        self.allow_steps = True
        self.protocol_version = 1
        self.token_expiry_seconds = 3600
        self.requests = self.connections = 0
        self.messages, self.resumes, self.errors = [], [], []
        self.events, self.cursors = {}, {}
        self.event_receives = Counter()
        self.port = None
        self.connection = self.session = None
        self.loop = self.stop_event = None
        self.ready = threading.Event()
        self.thread = None

    def message(self, kind, payload, correlation=None):
        return envelope(self.config, kind, payload, session_id=self.session,
                        correlation_id=correlation)

    async def auth(self, connection, request):
        self.requests += 1
        if self.redirect:
            response = connection.respond(HTTPStatus.FOUND, 'mock redirect')
            response.headers['Location'] = self.redirect
            return response
        if (request.path != '/api/v1/robot/realtime' or self.reject_auth or
                request.headers.get('Authorization') not in {'Bearer ' + t for t in self.tokens}):
            return connection.respond(HTTPStatus.UNAUTHORIZED, 'mock denied')

    async def handler(self, ws):
        self.connections += 1
        session = 'session-' + str(self.connections)
        try:
            hello = validate(json.loads(await ws.recv()))
            assert hello['type'] == 'gateway.hello'
            connected = envelope(self.config, 'connection.established', dict(
                protocol_version=self.protocol_version, authenticated_robot_id=self.config.robot_id,
                heartbeat_interval_seconds=self.config.realtime_heartbeat_interval,
                presence_timeout_seconds=self.config.realtime_heartbeat_interval * 4,
                token_expires_at=utc_timestamp(time.time()+self.token_expiry_seconds), resume_required=True),
                session_id=session, correlation_id=hello['message_id'])
            await ws.send(canonical(connected))
            resume = validate(json.loads(await ws.recv()))
            assert resume['type'] == 'session.resume'
            self.resumes.append(resume)
            stream = resume['payload']['stream_id']
            cursor = self.cursors.get(stream, 0) if self.force_cursor is None else self.force_cursor
            await ws.send(canonical(envelope(self.config, 'resume.accepted', dict(
                stream_id=stream, backend_committed_through_seq=cursor,
                replay_from_seq=cursor+1, allow_new_steps=self.allow_steps),
                session_id=session, correlation_id=resume['message_id'])))
            self.connection, self.session = ws, session
            async for raw in ws:
                msg = validate(json.loads(raw))
                self.messages.append(msg)
                if msg['type'] == 'robot.heartbeat' and self.ack_heartbeats:
                    await ws.send(canonical(envelope(self.config, 'ack', dict(
                        acked_message_id=msg['message_id'], stage='PERSISTED'),
                        session_id=session, correlation_id=msg['message_id'])))
                if msg['seq'] is not None:
                    self.event_receives[msg['message_id']] += 1
                    self.events.setdefault(msg['message_id'], msg)
                    previous = self.cursors.get(stream, 0)
                    assert msg['seq'] <= previous + 1
                    self.cursors[stream] = max(previous, msg['seq'])
                    if self.close_after_commit:
                        self.close_after_commit = False
                        await ws.close()
                        break
                    if self.drop_ack_once:
                        self.drop_ack_once = False
                        continue
                    if self.ack_events:
                        await ws.send(canonical(envelope(self.config, 'ack', dict(
                            acked_message_id=msg['message_id'], stage='PERSISTED',
                            stream_id=stream, seq=msg['seq']), session_id=session,
                            correlation_id=msg['message_id'])))
        except ConnectionClosed:
            pass
        except Exception as exc:
            self.errors.append(type(exc).__name__)
        finally:
            if self.connection is ws:
                self.connection = None

    def start(self):
        def target():
            async def main():
                self.loop = asyncio.get_running_loop()
                self.stop_event = asyncio.Event()
                context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
                context.load_cert_chain(str(self.cert), str(self.key))
                silent = logging.Logger('mock-wss-silent', level=100)
                silent.propagate = False
                async with serve(self.handler, '127.0.0.1', 0, ssl=context,
                    subprotocols=[SUBPROTOCOL], process_request=self.auth,
                    compression=None, max_size=65536, max_queue=16,
                    close_timeout=0.2, logger=silent) as server:
                    self.port = server.sockets[0].getsockname()[1]
                    self.ready.set()
                    await self.stop_event.wait()
            asyncio.run(main())
        self.thread = threading.Thread(target=target, name='mock-wss-backend', daemon=False)
        self.thread.start()
        assert self.ready.wait(5)
        return self

    def send(self, message, bind_session=True):
        assert self.connection is not None
        if bind_session:
            message['session_id'] = self.session
        asyncio.run_coroutine_threadsafe(self.connection.send(canonical(message)), self.loop).result(3)

    def drop(self):
        if self.connection:
            asyncio.run_coroutine_threadsafe(self.connection.close(), self.loop).result(3)

    def close(self):
        self.loop.call_soon_threadsafe(self.stop_event.set)
        self.thread.join(5)
        assert not self.thread.is_alive()
