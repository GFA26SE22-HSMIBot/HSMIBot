#!/usr/bin/env python3
"""C7 one-command MQTT fixture. No ROS, Agent, hardware, or production journal."""

import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
from decimal import Decimal
import fcntl
import json
import os
from pathlib import Path
import re
import signal
import stat
import sys
import time
from types import SimpleNamespace

# Direct Pi execution uses only the ROS-free C5 protocol/config/transport modules.
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_mqtt_gateway'))
from robot_mqtt_gateway.mqtt_transport import MqttTransport
from robot_mqtt_gateway.protocol import (
    COMMON, Rejected, canonical, decode, fingerprint, instant, message, topics, validate,
)

HOST = 'hsmibot-vps.tailefcec3.ts.net'
PREFIX = 'hsmibot/v2'


def in_git_tree(path):
    # A worktree uses a .git file; a regular repository has .git/HEAD.
    return any((parent / '.git').is_file() or (parent / '.git/HEAD').is_file()
               for parent in (path, *path.parents))


class Evidence:
    """Exclusive, durable C7 tombstone plus bounded JSONL evidence outside Git.

    A consumed command ID is never resumed, even if interrupted before receipt.
    This deliberately trades automatic recovery for fail-closed one-shot testing.
    """

    def __init__(self, directory, ids, output=print):
        self.directory = Path(directory).expanduser()
        self.output, self.file, self.lock = output, None, None
        if not self.directory.is_absolute() or self.directory.resolve() != self.directory:
            raise Rejected('ABSOLUTE_NONSYMLINK_STATE_REQUIRED')
        if in_git_tree(self.directory):
            raise Rejected('STATE_MUST_BE_OUTSIDE_GIT')
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        info = self.directory.stat()
        if info.st_uid != os.getuid() or stat.S_IMODE(info.st_mode) != 0o700:
            raise Rejected('PRIVATE_STATE_DIRECTORY_REQUIRED')
        try:
            self.lock = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            # Never initialize in a production journal or arbitrary populated directory.
            if any(not re.fullmatch(r'command-[1-9][0-9]*\.jsonl', item.name)
                   or item.is_symlink() or not item.is_file() for item in self.directory.iterdir()):
                raise Rejected('DEDICATED_C7_STATE_REQUIRED')
            path = self.directory / ('command-' + str(ids[0]) + '.jsonl')
            fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
            self.file = os.fdopen(fd, 'w', encoding='utf-8')
            self.emit('SESSION_CLAIMED', broker=HOST, port=8883, topic_prefix=PREFIX,
                      robotId='hsmibot', commandId=ids[0], missionId=ids[1], missionStepId=ids[2])
            os.fsync(self.lock)
        except FileExistsError:
            self.close()
            raise Rejected('COMMAND_ALREADY_CLAIMED_REVIEW_STATE') from None
        except BlockingIOError:
            self.close()
            raise Rejected('C7_SESSION_ALREADY_RUNNING') from None
        except BaseException:
            self.close()
            raise

    def emit(self, event, **fields):
        line = json.dumps(dict(event=event, at=datetime.now(timezone.utc).isoformat(), **fields),
                          sort_keys=True, allow_nan=False)
        self.file.write(line + '\n')
        self.file.flush()
        os.fsync(self.file.fileno())
        self.output(line)

    def close(self):
        try:
            if self.file is not None:
                self.file.close()
                self.file = None
        finally:
            if self.lock is not None:
                os.close(self.lock)
                self.lock = None


class Session:
    def __init__(self, ids, transport, evidence, timeout=60, clock=time.time, monotonic=time.monotonic):
        if (len(ids) != 3 or any(type(value) is not int or not 1 <= value <= 9223372036854775807
                                 for value in ids) or type(timeout) is not int or not 5 <= timeout <= 120):
            raise Rejected('INVALID_SESSION_BOUND_OR_IDS')
        self.ids, self.transport, self.evidence = tuple(ids), transport, evidence
        self.clock, self.monotonic = clock, monotonic
        self.wall_start, self.start = clock(), monotonic()
        self.deadline = self.start + timeout
        self.topics = topics(PREFIX)
        self.command = self.result = self.receipt = None
        self.wait_start = None
        self.result_sent = False
        self.retry_at = 0
        self.inbound = self.executions = 0
        self.done, self.outcome = False, None

    def finish(self, outcome):
        if not self.done:
            self.done, self.outcome = True, outcome
            self.evidence.emit('SESSION_END', outcome=outcome, wait_executions=self.executions,
                               inbound_messages=self.inbound)

    def live(self):
        if not self.done:
            if self.monotonic() >= self.deadline:
                self.finish('NO_GO_TIMEOUT')
            elif abs((self.clock() - self.wall_start) - (self.monotonic() - self.start)) > 0.5:
                self.finish('NO_GO_CLOCK_DRIFT')
        return not self.done

    def publish(self, payload):
        if self.transport.publish(self.topics[payload['type']], canonical(payload)):
            self.evidence.emit('PUBLISH_QUEUED', payload=payload, qos=1, retain=False)
            return True
        return False

    def receive(self, topic, raw, qos, retained, epoch):
        if not self.live() or not self.transport.active(epoch):
            return
        self.inbound += 1
        if self.inbound > 256:
            self.finish('NO_GO_MESSAGE_LIMIT')
            return
        try:
            if qos != 1 or retained:
                raise Rejected('QOS1_NONRETAINED_REQUIRED')
            kind = next((key for key in ('COMMAND', 'RESULT_ACK') if self.topics[key] == topic), None)
            if kind is None:
                raise Rejected('UNAUTHORIZED_TOPIC')
            value = validate(decode(raw), kind)
            if tuple(value[key] for key in ('commandId', 'missionId', 'missionStepId')) != self.ids:
                raise Rejected('UNEXPECTED_CANONICAL_IDS')
            if kind == 'RESULT_ACK':
                if not self.result_sent or any(value[key] != self.command[key] for key in COMMON):
                    raise Rejected('UNEXPECTED_RESULT_ACK')
                self.evidence.emit('RESULT_ACK_MATCHED', payload=value)
                self.finish('GO_RESULT_ACK_ACCEPTED')
            elif self.command is not None:
                if fingerprint(value) != fingerprint(self.command):
                    raise Rejected('COMMAND_ID_CONFLICT')
                self.evidence.emit('DUPLICATE_COMMAND', commandId=value['commandId'])
                if self.wait_start is not None:
                    self.publish(self.receipt)
                if self.result is not None:
                    self.result_sent = self.publish(self.result) or self.result_sent
            else:
                # Full one-second wait plus one-second result transit margin.
                if instant(value['expiresAt']) - Decimal(str(self.clock())) <= 2:
                    raise Rejected('EXPIRED_OR_INSUFFICIENT_DEADLINE')
                if self.deadline - self.monotonic() <= 2:
                    raise Rejected('INSUFFICIENT_SESSION_TIME')
                self.evidence.emit('COMMAND_ADMITTED', payload=value, fingerprint=fingerprint(value))
                self.command = value
                self.receipt = message(value, 'COMMAND_ACK', status='RECEIVED')
        except Rejected as exc:
            # Never echo untrusted payloads, secrets, or exception text.
            self.evidence.emit('REJECTED', reason=exc.args[0])

    def tick(self):
        if not self.live() or self.command is None:
            return
        if self.result is None and instant(self.command['expiresAt']) <= Decimal(str(self.clock())):
            self.finish('NO_GO_COMMAND_EXPIRED')
            return
        if self.wait_start is None:
            if instant(self.command['expiresAt']) - Decimal(str(self.clock())) <= 2:
                self.finish('NO_GO_INSUFFICIENT_DEADLINE')
                return
            if self.publish(self.receipt):
                self.evidence.emit('WAIT_STARTED', commandId=self.ids[0])
                self.executions += 1
                self.wait_start = self.monotonic()
        elif self.result is None and self.monotonic() - self.wait_start >= 1:
            result = message(self.command, 'STEP_RESULT', status='SUCCEEDED',
                             output={'duration_seconds': 1}, error=None)
            self.evidence.emit('RESULT_CACHED', payload=result,
                               wait_elapsed_seconds=self.monotonic() - self.wait_start)
            self.result = result
        if self.result is not None and self.monotonic() >= self.retry_at:
            self.result_sent = self.publish(self.result) or self.result_sent
            self.retry_at = self.monotonic() + 2


def run(session, transport, stop, sleep=time.sleep):
    ready_epoch = None
    try:
        transport.start()
        while session.live():
            if stop():
                session.finish('NO_GO_INTERRUPTED')
                break
            # C5 sets ready only after successful CONNACK and both QoS 1 grants.
            # Snapshot under its callback lock, before processing any command.
            with transport.gate:
                if transport.connected and transport.ready and transport.epoch != ready_epoch:
                    session.evidence.emit('SUBSCRIPTIONS_READY', broker=HOST, port=8883,
                        robotId='hsmibot', commandId=session.ids[0], missionId=session.ids[1],
                        missionStepId=session.ids[2], connection_epoch=transport.epoch, qos=1,
                        subscriptions=[session.topics['COMMAND'], session.topics['RESULT_ACK']])
                    ready_epoch = transport.epoch
            # Bounded work between deadline and signal checks.
            event = transport.pop()
            if event is not None:
                topic, raw, qos, retained, mid, epoch = event
                session.receive(topic, raw, qos, retained, epoch)
                transport.ack(mid, qos, epoch)
            session.tick()
            sleep(0.02)
        return 0 if session.outcome == 'GO_RESULT_ACK_ACCEPTED' else 1
    finally:
        transport.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--command-id', type=int, required=True)
    parser.add_argument('--mission-id', type=int, required=True)
    parser.add_argument('--mission-step-id', type=int, required=True)
    parser.add_argument('--ca-file', required=True)
    parser.add_argument('--password-file', required=True, help='External owner-only regular file, never a CLI password')
    parser.add_argument('--state-dir', default=str(Path.home() / '.local/state/hsmibot-c7-mock'))
    parser.add_argument('--timeout-seconds', type=int, default=60, choices=range(5, 121), metavar='5..120')
    parser.add_argument('--backend-ready', action='store_true', required=True,
                        help='Operator confirms C4 readiness, canonical DB/IDs, exclusive principals and stopped ROS/Gateway/Agent')
    args = parser.parse_args(argv)
    os.umask(0o077)
    stopped = False

    def stop(_signum, _frame):
        nonlocal stopped
        stopped = True

    try:
        ids = (args.command_id, args.mission_id, args.mission_step_id)
        # Validate before touching state, secret, or network.
        if any(not 1 <= value <= 9223372036854775807 for value in ids):
            raise Rejected('INVALID_CANONICAL_IDS')
        for path in (args.ca_file, args.password_file):
            resolved = Path(path).resolve()
            if not Path(path).is_absolute() or in_git_tree(resolved):
                raise Rejected('EXTERNAL_ABSOLUTE_TLS_SECRET_PATH_REQUIRED')
        config = SimpleNamespace(broker_host=HOST, broker_port=8883, ca_file=args.ca_file,
            password_file=args.password_file, username='hsmibot-robot',
            client_id='hsmibot-c7-mock', topic_prefix=PREFIX)
        with ExitStack() as cleanup:
            evidence = Evidence(args.state_dir, ids, output=lambda line: print(line, flush=True))
            cleanup.callback(evidence.close)
            for sig in (signal.SIGINT, signal.SIGTERM):
                previous = signal.signal(sig, stop)
                cleanup.callback(signal.signal, sig, previous)
            transport = MqttTransport(config)
            session = Session(ids, transport, evidence, args.timeout_seconds)
            return run(session, transport, lambda: stopped)
    except Rejected as exc:
        print(json.dumps(dict(event='STARTUP_BLOCKED', reason=exc.args[0])), flush=True)
        return 2
    except Exception:
        print(json.dumps(dict(event='NO_GO_RUNTIME_FAILURE',
                              reason='REVIEW_C7_STATE_DO_NOT_RERUN_COMMAND')), flush=True)
        return 70


if __name__ == '__main__':
    sys.exit(main())
