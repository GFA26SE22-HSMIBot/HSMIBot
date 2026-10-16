"""One outbound session. Reliable events retry; commands never replay here."""

import asyncio
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import random
import threading
import time
import uuid

from robot_gateway.realtime_protocol import canonical, envelope, epoch, parse, ProtocolError, validate
from robot_gateway.realtime_store import RealtimeError
from robot_gateway.realtime_transport import TransportError, WssTransport
from robot_gateway.upload_client import read_token, UploadError


class RealtimeSession:
    def __init__(self, config, store, journal, enqueue, fault, log=lambda **_: None,
                 transport=None, clock=time.time, monotonic=time.monotonic, rng=random.uniform):
        self.config, self.store, self.journal, self.enqueue = config, store, journal, enqueue
        self.fault, self.log = fault, log
        self.transport = transport or WssTransport()
        self.clock, self.monotonic, self.rng = clock, monotonic, rng
        self.gate = threading.RLock()
        self.ready = False
        self.allow_steps = False
        self.session_id = None
        self.state = 'DISABLED'
        self.boot_id = str(uuid.uuid4())
        self.stop_requested = threading.Event()
        self.thread = self.loop = self.task = None
        self.last_error = None
        self.connections = 0
        self.reconnects = 0
        self.extension = None

    def set_state(self, state, code=None):
        with self.gate:
            self.state, self.last_error = state, code
        self.log(event='realtime_state', state=state, code=code)

    async def db(self, method, *args):
        return await asyncio.wrap_future(self.journal.submit(method, *args))

    async def send(self, ws, message):
        if self.extension is not None and message['type'] in self.extension.types:
            self.extension.validate(message)
        else:
            validate(message)
        raw = json.dumps(message, sort_keys=True, ensure_ascii=False,
                         separators=(',', ':'), allow_nan=False)
        if len(raw.encode()) > self.config.realtime_max_message_bytes:
            raise ProtocolError('MESSAGE_SIZE_OR_TYPE')
        await asyncio.wait_for(ws.send(raw), self.config.realtime_ack_timeout)

    async def control(self, ws, kind, payload, correlation=None):
        message = envelope(self.config, kind, payload, session_id=self.session_id,
                           correlation_id=correlation)
        await self.send(ws, message)
        return message

    async def expect(self, ws, kind, correlation, session=None):
        raw = await asyncio.wait_for(ws.recv(), self.config.realtime_connect_timeout)
        message = parse(raw, self.config, session)
        if message['type'] != kind or message['correlation_id'] != correlation:
            raise ProtocolError('NEGOTIATION_REJECTED')
        return message

    def permits(self, kind, session=None):
        # Caller may hold this same lock through the short ROS publish call.
        with self.gate:
            return (self.ready and not self.fault.is_set() and self.config.commands_enabled
                    and (session is None or session == self.session_id)
                    and (kind != 'step.dispatch' or self.allow_steps))

    async def connected(self, ws, digest):
        cfg = self.config
        self.set_state('AUTHENTICATING')
        hello = envelope(cfg, 'gateway.hello', dict(auth_method='bearer_header',
            supported_protocol_versions=[1], boot_id=self.boot_id,
            outbox_stream_id=self.store.stream_id, capabilities=['step','cancel','current_zone']))
        if self.extension is not None:
            hello['payload']['capabilities'].append('map_zone_v1')
        await self.send(ws, hello)
        response = await self.expect(ws, 'connection.established', hello['message_id'])
        payload = response['payload']
        if response['session_id'] is None or payload['authenticated_robot_id'] != cfg.robot_id:
            raise ProtocolError('AUTH_IDENTITY_MISMATCH')
        interval = payload['heartbeat_interval_seconds']
        if (interval < cfg.realtime_heartbeat_interval or
                payload['presence_timeout_seconds'] < interval * 2):
            raise ProtocolError('HEARTBEAT_POLICY_REJECTED')
        expiry = epoch(payload['token_expires_at'])
        if expiry <= self.clock():
            raise TransportError('AUTH_EXPIRED', blocked=True)
        with self.gate:
            self.session_id = response['session_id']
        self.set_state('RESUMING')
        resume = await self.control(ws, 'session.resume', await self.db(self.store.resume_payload))
        response = await self.expect(ws, 'resume.accepted', resume['message_id'], self.session_id)
        payload = response['payload']
        if payload['replay_from_seq'] != payload['backend_committed_through_seq'] + 1:
            raise ProtocolError('RESUME_GAP')
        cursor = await self.db(self.store.resume, payload['stream_id'], payload['backend_committed_through_seq'])
        with self.gate:
            self.allow_steps, self.ready = payload['allow_new_steps'], True
        self.connections += 1
        self.set_state('ONLINE')
        await self.serve(ws, digest, interval, expiry, cursor)

    async def serve(self, ws, digest, interval, expiry, cursor):
        cfg = self.config
        now = self.monotonic()
        next_heartbeat = next_token = next_zone = next_event = now
        heartbeat_ids = {}
        recent_heartbeat_acks = deque(maxlen=16)
        inflight = None
        core_drained = False
        zone_stamp = None
        bad = 0
        while not self.stop_requested.is_set():
            now = self.monotonic()
            if now >= next_token:
                try:
                    current = hashlib.sha256(read_token(cfg.realtime_token_file).encode()).hexdigest()
                except UploadError as exc:
                    raise TransportError('TOKEN_UNAVAILABLE', blocked=True) from exc
                if current != digest:
                    raise TransportError('TOKEN_ROTATED')
                if self.clock() >= expiry - min(30, cfg.realtime_command_ttl):
                    raise TransportError('AUTH_EXPIRED', blocked=True)
                next_token = now + cfg.realtime_token_poll
            overdue = sum(now - sent >= cfg.realtime_ack_timeout for sent in heartbeat_ids.values())
            if overdue >= cfg.realtime_heartbeat_misses:
                raise TransportError('HEARTBEAT_TIMEOUT')
            if now >= next_heartbeat:
                summary = await self.db(self.store.summary)
                heartbeat = await self.control(ws, 'robot.heartbeat', dict(
                    gateway_state='DEGRADED' if self.fault.is_set() else 'ONLINE',
                    commands_ready=self.permits('step.dispatch') and summary['step_unresolved'] == 0,
                    agent_readiness='UNKNOWN', outbox_pending=summary['outbox_pending'],
                    media_upload_enabled=cfg.upload_enabled, storage_fault=self.fault.is_set()))
                heartbeat_ids[heartbeat['message_id']] = now
                if len(heartbeat_ids) > cfg.realtime_heartbeat_misses + 2:
                    raise TransportError('HEARTBEAT_TIMEOUT')
                next_heartbeat = now + interval
            if inflight and now >= inflight['deadline']:
                if inflight['attempts'] >= cfg.realtime_event_attempts:
                    raise TransportError('EVENT_ACK_TIMEOUT')
                await self.send(ws, self.store.event_message(inflight['row'], self.session_id))
                inflight['attempts'] += 1
                inflight['deadline'] = now + cfg.realtime_ack_timeout
            if inflight is None and now >= next_event:
                row = await self.db(self.store.next_event, cursor)
                core_drained = row is None
                if row:
                    await self.send(ws, self.store.event_message(row, self.session_id))
                    inflight = dict(row=row, attempts=1, deadline=now + cfg.realtime_ack_timeout)
                next_event = now + 0.1
            if now >= next_zone:
                zone = await self.db(self.store.latest_zone)
                if zone and zone['stamp'] != zone_stamp:
                    message = envelope(cfg, 'zone.current', json.loads(zone['payload']),
                                       session_id=self.session_id, timestamp=zone['stamp'])
                    await self.send(ws, message)
                    zone_stamp = zone['stamp']
                next_zone = now + 1
            try:
                if self.extension is not None and inflight is None and core_drained:
                    packet = self.extension.poll(self.session_id,now)
                    if packet is not None:
                        await self.send(ws,packet)
                raw = await asyncio.wait_for(ws.recv(), min(0.05, interval / 2,
                    cfg.realtime_ack_timeout / 2, cfg.realtime_token_poll / 2))
            except asyncio.TimeoutError:
                continue
            try:
                if self.extension is not None and self.extension.decode(raw,self.session_id):
                    continue
                message = parse(raw, cfg, self.session_id)
                kind, payload = message['type'], message['payload']
                if kind == 'ack':
                    acked = payload['acked_message_id']
                    if message['correlation_id'] != acked:
                        raise ProtocolError('INVALID_ACK')
                    if acked in heartbeat_ids:
                        del heartbeat_ids[acked]
                        recent_heartbeat_acks.append(acked)
                    elif acked in recent_heartbeat_acks:
                        pass
                    elif (inflight and acked == inflight['row']['id'] and
                          payload.get('stream_id') == self.store.stream_id and
                          payload.get('seq') == inflight['row']['seq']):
                        await self.db(self.store.acknowledge, payload['seq'], acked)
                        cursor, inflight = payload['seq'], None
                    elif (payload.get('stream_id') == self.store.stream_id
                          and type(payload.get('seq')) is int and payload['seq'] <= cursor):
                        pass  # Late duplicate event ACK; never advances the cursor.
                    else:
                        raise ProtocolError('INVALID_ACK')
                elif kind in ('step.dispatch', 'step.cancel'):
                    if not self.ready or self.fault.is_set():
                        raise RealtimeError('GATEWAY_NOT_READY')
                    row, fresh = await self.db(self.store.receive, message, self.allow_steps)
                    await self.control(ws, 'ack', dict(acked_message_id=row['id'],
                        stage='PERSISTED', command_state=row['state']), row['id'])
                    if fresh and row['state'] == 'RECEIVED':
                        if not self.enqueue(row['id']):
                            await self.db(self.store.not_published, row['id'], 'PUBLICATION_QUEUE_FULL')
                    elif row['state'] == 'REJECTED':
                        await self.control(ws, 'error', dict(code=row['error'],
                            retryable=False, ros_published=False), row['id'])
                elif kind == 'error':
                    raise TransportError(payload['code'], blocked=not payload['retryable'])
                else:
                    raise ProtocolError('UNEXPECTED_MESSAGE')
            except (ProtocolError, RealtimeError) as exc:
                bad += 1
                await self.control(ws, 'error', dict(code=exc.code, retryable=False,
                                                     ros_published=False))
                if bad >= 3:
                    raise TransportError('PROTOCOL_REJECTED', blocked=True)

    async def run(self):
        if not self.config.realtime_enabled:
            return
        attempt = 0
        blocked_digest = None
        while not self.stop_requested.is_set():
            digest = None
            began = self.monotonic()
            try:
                try:
                    token = read_token(self.config.realtime_token_file)
                except UploadError as exc:
                    self.set_state('AUTH_BLOCKED', exc.code)
                    await asyncio.sleep(self.config.realtime_token_poll)
                    continue
                digest = hashlib.sha256(token.encode()).hexdigest()
                if digest == blocked_digest:
                    await asyncio.sleep(self.config.realtime_token_poll)
                    continue
                self.set_state('CONNECTING')
                async with self.transport.connect(self.config, token) as ws:
                    try:
                        await self.connected(ws, digest)
                    except (ProtocolError, RealtimeError) as exc:
                        await self.control(ws, 'error', dict(code=exc.code,
                            retryable=False, ros_published=False))
                        raise
            except asyncio.CancelledError:
                break
            except (ProtocolError, RealtimeError) as exc:
                blocked_digest = digest
                self.set_state('DEGRADED', exc.code)
            except TransportError as exc:
                blocked_digest = digest if exc.blocked else None
                self.set_state('AUTH_BLOCKED' if exc.blocked else 'BACKOFF', exc.code)
            except Exception:
                self.set_state('BACKOFF', 'TRANSPORT_FAILURE')
            finally:
                if self.extension is not None:
                    self.extension.disconnect()
                with self.gate:
                    old_session = self.session_id
                    self.ready = self.allow_steps = False
                    self.session_id = None
                try:
                    if old_session:
                        await self.db(self.store.disconnect, old_session)
                except Exception:
                    self.fault.set()
                    self.log(event='realtime_storage_fault', code='DISCONNECT_JOURNAL_FAILED')
            if self.stop_requested.is_set():
                break
            if self.monotonic() - began >= self.config.realtime_stable_seconds:
                attempt = 0
            cap = min(self.config.realtime_backoff_cap,
                      self.config.realtime_backoff_base * 2 ** min(attempt, 20))
            attempt = min(attempt + 1, 20)
            self.reconnects += 1
            await asyncio.sleep(self.rng(cap / 2, cap))
        self.set_state('STOPPING')

    def start(self):
        def target():
            async def main():
                self.loop = asyncio.get_running_loop()
                self.loop.set_default_executor(ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix='gateway-wss-dns'))
                self.task = asyncio.current_task()
                try:
                    await self.run()
                except asyncio.CancelledError:
                    pass
            asyncio.run(main())
        self.thread = threading.Thread(target=target, name='gateway-wss', daemon=False)
        self.thread.start()

    def close(self):
        self.stop_requested.set()
        if self.loop and self.task and not self.loop.is_closed():
            try:
                self.loop.call_soon_threadsafe(self.task.cancel)
            except RuntimeError:
                pass  # The loop completed shutdown between the check and call.
        if self.thread:
            self.thread.join()
            self.thread = None
