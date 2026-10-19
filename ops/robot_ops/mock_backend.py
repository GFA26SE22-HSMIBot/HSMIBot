"""One authorized staging WAIT over the real Gateway WSS contract; no ROS imports.

The network server is entered only by explicit CLI --run. The pure state machine
and local journal can be tested without sockets, Gateway, Agent or databases.
"""

import argparse
import asyncio
import hashlib
import hmac
from http import HTTPStatus
import ipaddress
import json
import logging
import os
from pathlib import Path
import re
import ssl
import stat
import sys
import time
from types import SimpleNamespace
from urllib.parse import urlsplit
import uuid

from robot_gateway.realtime_protocol import (
    SUBPROTOCOL, canonical, command_error, envelope, epoch, loads,
    utc_timestamp, validate,
)
from robot_gateway.upload_client import read_token


FIELDS = {'profile', 'staging_authorized', 'robot_id', 'run_id', 'listen_host',
          'wss_url', 'token_file', 'cert_file', 'key_file', 'evidence_file',
          'expires_at', 'timeout_seconds'}


class Failure(ValueError):
    pass


def require(condition, code):
    if not condition:
        raise Failure(code)


def configuration(data, now):
    require(isinstance(data, dict) and set(data) == FIELDS, 'CONFIG_FIELDS')
    require(data['profile'] == 'SB02C_WAIT_ONLY' and data['staging_authorized'] is True,
            'STAGING_AUTHORIZATION_REQUIRED')
    require(isinstance(data['run_id'], str) and
            re.fullmatch(r'[A-Za-z0-9_-]{1,64}', data['run_id']), 'RUN_ID')
    require(isinstance(data['robot_id'], str) and 0 < len(data['robot_id']) <= 512
            and data['robot_id'] == data['robot_id'].strip(), 'ROBOT_ID')
    for key in ('token_file', 'cert_file', 'key_file', 'evidence_file'):
        p = data[key]
        require(isinstance(p, str) and p.startswith('/') and str(Path(p)) == p
                and '..' not in Path(p).parts and not any(c.isspace() for c in p), 'CONFIG_PATH')
    require(len({data[k] for k in ('token_file', 'cert_file', 'key_file', 'evidence_file')}) == 4,
            'CONFIG_PATH_OVERLAP')
    u = urlsplit(data['wss_url'])
    require(u.scheme == 'wss' and u.hostname and u.port and u.path.startswith('/')
            and not (u.username or u.password or u.query or u.fragment)
            and data['wss_url'].isascii()
            and not any(c.isspace() for c in data['wss_url']), 'WSS_ENDPOINT')
    address = ipaddress.ip_address(data['listen_host'])
    require((address.is_private or address.is_loopback) and not
            (address.is_unspecified or address.is_multicast or address.is_link_local), 'LISTEN_ADDRESS')
    budget = data['timeout_seconds']
    require(type(budget) is int and 15 <= budget <= 120, 'TIMEOUT_POLICY')
    require(budget + 60 < epoch(data['expires_at']) - now <= 3600, 'AUTHORIZATION_EXPIRED')
    return SimpleNamespace(**data, port=u.port, path=u.path,
                           workflow_id='sb02c-' + data['run_id'],
                           step_id='wait-' + data['run_id'],
                           commands_enabled=True, realtime_command_ttl=5,
                           realtime_clock_skew=2)


def validate_wait_command(message, config, now):
    validate(message)
    require(message['type'] == 'step.dispatch' and message['robot_id'] == config.robot_id,
            'COMMAND_IDENTITY')
    require(command_error(message, config, now) is None, 'INVALID_OR_EXPIRED_COMMAND')
    expected = dict(workflow_id=config.workflow_id, step_id=config.step_id,
                    type='CONDITION', action='WAIT',
                    params=dict(duration_seconds=1, reason='USER_INSPECTION'))
    # Canonical JSON distinguishes true/1 and 1.0/1; Python equality does not.
    require(canonical(message['payload']) == canonical(expected), 'ONLY_ONE_SECOND_WAIT')


class EvidenceJournal:
    """Exclusive new private JSONL file. fsync every record before ACK.

    No restart/resume reader: a new process refuses an existing evidence file and
    any nonempty Gateway stream. Do not use this as a production Backend store.
    """

    def __init__(self, path):
        target = Path(path)
        require(target.parent.resolve(strict=True) == target.parent, 'EVIDENCE_PARENT')
        self.parent_fd = os.open(str(target.parent), os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        self.stream = None
        self.size = 0
        try:
            info = os.fstat(self.parent_fd)
            require(info.st_uid == os.geteuid() and stat.S_IMODE(info.st_mode) == 0o700,
                    'EVIDENCE_DIRECTORY_PRIVATE')
            fd = os.open(target.name, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW,
                         0o600, dir_fd=self.parent_fd)
            self.stream = os.fdopen(fd, 'wb')
            os.fsync(self.stream.fileno())
            os.fsync(self.parent_fd)
        except BaseException:
            self.close()
            raise

    def append(self, kind, value):
        raw = (canonical(dict(record=kind, value=value)) + '\n').encode('ascii')
        require(self.size + len(raw) <= 2 * 1024 * 1024, 'EVIDENCE_CAPACITY')
        self.stream.write(raw)
        self.stream.flush()
        os.fsync(self.stream.fileno())
        self.size += len(raw)

    def close(self):
        if self.stream is not None:
            self.stream.close()
            self.stream = None
        if self.parent_fd is not None:
            os.close(self.parent_fd)
            self.parent_fd = None


class WaitTrial:
    """Bounded single-connection protocol state. Collaborators perform no ROS IO."""

    def __init__(self, config, journal, clock=None):
        self.config, self.journal, self.clock = config, journal, clock or time.time
        self.session = str(uuid.uuid4())
        self.phase = 'HELLO'
        self.stream = self.command = None
        self.cursor = self.duplicates = self.received = 0
        self.events = {}
        self.command_ack = self.result = self.passed = False
        self.result_message_id = None

    def packet(self, kind, payload, correlation=None):
        message = envelope(self.config, kind, payload, session_id=self.session,
                           correlation_id=correlation)
        validate(message)
        return message

    def ack(self, message, reliable=False):
        payload = dict(acked_message_id=message['message_id'], stage='PERSISTED')
        if reliable:
            payload.update(stream_id=self.stream, seq=message['seq'])
        # Even heartbeat receipts are fsynced: the only wire stage is PERSISTED.
        self.journal.append('persisted_receipt', message)
        return self.packet('ack', payload, message['message_id'])

    def dispatch(self):
        require(self.command is None, 'SECOND_COMMAND_FORBIDDEN')
        now = self.clock()
        self.command = envelope(self.config, 'step.dispatch', dict(
            workflow_id=self.config.workflow_id, step_id=self.config.step_id,
            type='CONDITION', action='WAIT',
            params=dict(duration_seconds=1, reason='USER_INSPECTION')),
            session_id=self.session, timestamp=utc_timestamp(now),
            expires_at=utc_timestamp(now + 5))
        validate_wait_command(self.command, self.config, now)
        self.journal.append('dispatch_intent', self.command)
        return self.command

    def receive(self, raw):
        require(not self.passed, 'TRIAL_ALREADY_COMPLETE')
        require(self.clock() < epoch(self.config.expires_at) - 30, 'AUTHORIZATION_EXPIRED')
        message = validate(loads(raw))
        self.received += 1
        require(self.received <= 256, 'MESSAGE_LIMIT')
        require(message['robot_id'] == self.config.robot_id, 'WRONG_ROBOT')
        kind, payload = message['type'], message['payload']
        require(kind in {'gateway.hello', 'session.resume', 'robot.heartbeat', 'ack',
                         'command.status', 'step.result', 'error'}, 'WRONG_DIRECTION')
        if self.phase == 'HELLO':
            require(kind == 'gateway.hello' and message['session_id'] is None, 'HELLO_REQUIRED')
            require('step' in payload['capabilities'] and 'map_zone_v1' not in payload['capabilities'],
                    'CAPABILITIES_REJECTED')
            self.stream = payload['outbox_stream_id']
            self.journal.append('hello', message)
            self.phase = 'RESUME'
            return [self.packet('connection.established', dict(protocol_version=1,
                authenticated_robot_id=self.config.robot_id,
                heartbeat_interval_seconds=10, presence_timeout_seconds=40,
                token_expires_at=self.config.expires_at, resume_required=True), message['message_id'])]
        require(message['session_id'] == self.session, 'STALE_SESSION')
        if self.phase == 'RESUME':
            require(kind == 'session.resume', 'RESUME_REQUIRED')
            require(payload == dict(stream_id=self.stream, last_backend_acked_seq=0,
                highest_created_seq=0, unresolved_commands=[]), 'FRESH_DEDICATED_STREAM_REQUIRED')
            self.journal.append('resume', message)
            self.phase = 'READY'
            return [self.packet('resume.accepted', dict(stream_id=self.stream,
                backend_committed_through_seq=0, replay_from_seq=1, allow_new_steps=True),
                message['message_id'])]
        if kind == 'error':
            raise Failure('GATEWAY_ERROR')
        if kind == 'robot.heartbeat':
            require(not payload['storage_fault'] and not payload['media_upload_enabled']
                    and payload['gateway_state'] == 'ONLINE', 'GATEWAY_UNSAFE_STATE')
            replies = [self.ack(message)]
            if payload['commands_ready'] and payload['outbox_pending'] == 0:
                if self.phase == 'READY':
                    self.phase = 'RUNNING'
                    replies.append(self.dispatch())
                elif self.command_ack and self.result:
                    self.passed = True  # Result ACK was sent before this later heartbeat.
            return replies
        require(self.phase == 'RUNNING', 'UNEXPECTED_BEFORE_DISPATCH')
        if kind == 'ack':
            require(message['correlation_id'] == self.command['message_id']
                    and payload == dict(acked_message_id=self.command['message_id'],
                                        stage='PERSISTED', command_state='RECEIVED'), 'INVALID_COMMAND_ACK')
            self.journal.append('command_ack', message)
            self.command_ack = True
            return []
        require(kind in {'command.status', 'step.result'}, 'UNEXPECTED_MESSAGE')
        require(message['stream_id'] == self.stream and
                message['correlation_id'] == self.command['message_id'], 'EVENT_CORRELATION')
        digest = hashlib.sha256(canonical(message).encode('ascii')).hexdigest()
        if message['message_id'] in self.events:
            require(self.events[message['message_id']] == (message['seq'], digest), 'DUPLICATE_CONFLICT')
            self.duplicates += 1
            return [self.ack(message, True)]
        require(message['seq'] == self.cursor + 1, 'EVENT_SEQUENCE_GAP')
        if kind == 'command.status':
            require(payload['command_id'] == self.command['message_id'] and
                    payload['state'] in {'PUBLISH_INTENT', 'PUBLISHED', 'RESULT_OBSERVED'}
                    and payload['error'] is None, 'COMMAND_NOT_PUBLISHED')
        else:
            expected = dict(workflow_id=self.config.workflow_id, step_id=self.config.step_id,
                status='SUCCEEDED', error=None,
                output=dict(action='WAIT', duration_seconds=1, reason='USER_INSPECTION'))
            require(canonical(payload) == canonical(expected), 'WAIT_RESULT_MISMATCH')
            require(not self.result, 'SECOND_RESULT_FORBIDDEN')
            self.result, self.result_message_id = True, message['message_id']
        ack = self.ack(message, True)  # Receipt durable before cursor/ACK advance.
        self.events[message['message_id']] = (message['seq'], digest)
        self.cursor = message['seq']
        return [ack]

    def evidence(self, code):
        return dict(status='PASS' if code == 'WAIT_RESULT_AND_OUTBOX_DRAINED' else 'FAIL',
            code=code, scope='STAGING_WAIT_ONLY', production_backend_e2e=False,
            run_id=self.config.run_id, workflow_id=self.config.workflow_id,
            step_id=self.config.step_id, session_id=self.session, stream_id=self.stream,
            command_id=self.command['message_id'] if self.command else None,
            result_message_id=self.result_message_id, command_persisted_ack=self.command_ack,
            result_observed=self.result, committed_through_seq=self.cursor,
            duplicate_events=self.duplicates, ack_durability='local_file_fsync_before_ack',
            restart_resume_supported=False)


def authenticated(request, config, token):
    try:
        values = request.headers.get_all('Authorization')
        return request.path == config.path and len(values) == 1 and hmac.compare_digest(
            values[0], 'Bearer ' + token)
    except (AttributeError, TypeError, ValueError):
        return False


async def serve_trial(config, journal, token):
    # Imported only for explicit future --run. Unit tests never open a socket.
    from websockets.asyncio.server import serve
    trial = WaitTrial(config, journal)
    done = asyncio.Event()
    outcome = {'code': 'CONNECTION_TIMEOUT'}
    claimed = False

    def finish(code):
        if not done.is_set():
            outcome['code'] = code
            done.set()

    async def auth(connection, request):
        nonlocal claimed
        if not authenticated(request, config, token):
            finish('AUTH_OR_PATH_REJECTED')
            return connection.respond(HTTPStatus.UNAUTHORIZED, 'staging denied')
        if claimed or done.is_set():
            finish('SECOND_CONNECTION_FORBIDDEN')
            return connection.respond(HTTPStatus.CONFLICT, 'single trial only')
        claimed = True

    async def handler(ws):
        try:
            require(ws.subprotocol == SUBPROTOCOL, 'SUBPROTOCOL_REJECTED')
            while not trial.passed and not done.is_set():
                raw = await asyncio.wait_for(ws.recv(), 15)
                if done.is_set():
                    return
                for message in trial.receive(raw):
                    if done.is_set():
                        return
                    if message['type'] == 'step.dispatch':
                        validate_wait_command(message, config, time.time())
                    await asyncio.wait_for(ws.send(canonical(message)), 3)
                    journal.append('sent', message)
            if trial.passed:
                finish('WAIT_RESULT_AND_OUTBOX_DRAINED')
        except asyncio.TimeoutError:
            finish('PEER_TIMEOUT')
        except Failure as exc:
            finish(str(exc))
        except Exception:
            finish('PEER_DISCONNECTED_OR_PROTOCOL_FAILURE')
        finally:
            finish('PEER_DISCONNECTED_OR_PROTOCOL_FAILURE')

    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(config.cert_file, config.key_file)
    silent = logging.Logger('sb02c-wss-silent', level=100)
    silent.propagate = False
    async with serve(handler, config.listen_host, config.port, ssl=context,
                     subprotocols=[SUBPROTOCOL], process_request=auth, compression=None,
                     max_size=65536, max_queue=16, close_timeout=2, open_timeout=5,
                     logger=silent):
        try:
            await asyncio.wait_for(done.wait(), config.timeout_seconds)
        except asyncio.TimeoutError:
            finish('TRIAL_TIMEOUT')
        # Closing the server fences admission; no reconnection or resend path.
    evidence = trial.evidence(outcome['code'])
    journal.append('final', evidence)
    return evidence


def main(argv=None):
    parser = argparse.ArgumentParser(description='Explicit staging WSS WAIT trial; no ROS interface')
    parser.add_argument('--run', action='store_true', required=True)
    parser.add_argument('--config', required=True)
    args = parser.parse_args(argv)
    journal = None
    try:
        with open(args.config, 'rb') as stream:
            raw = stream.read(65537)
        require(len(raw) <= 65536, 'CONFIG_SIZE')
        config = configuration(loads(raw.decode('utf-8')), time.time())
        token = read_token(config.token_file)
        info = Path(config.key_file).lstat()
        require(stat.S_ISREG(info.st_mode) and info.st_uid == os.geteuid()
                and not info.st_mode & 0o077 and info.st_nlink == 1, 'TLS_KEY_NOT_PRIVATE')
        journal = EvidenceJournal(config.evidence_file)
        journal.append('trial', dict(run_id=config.run_id, robot_id=config.robot_id,
                                    config_sha256=hashlib.sha256(raw).hexdigest()))
        result = asyncio.run(serve_trial(config, journal, token))
    except KeyboardInterrupt:
        result = dict(status='FAIL', code='OPERATOR_INTERRUPTED', production_backend_e2e=False)
    except Exception:
        # Never emit exceptions, credential values, TLS paths or raw auth headers.
        result = dict(status='FAIL', code='CONFIG_STORAGE_OR_SERVER_FAILURE', production_backend_e2e=False)
    finally:
        if journal is not None:
            try:
                journal.close()
            except OSError:
                result = dict(status='FAIL', code='EVIDENCE_CLOSE_FAILED', production_backend_e2e=False)
    print(json.dumps(result, sort_keys=True))
    return 0 if result['status'] == 'PASS' else 2


if __name__ == '__main__':
    sys.exit(main())
