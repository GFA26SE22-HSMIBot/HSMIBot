"""Inside the retained ROS container: explicitly launch/observe/stop one WAIT Agent."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import select
import signal
import stat
import subprocess
import sys
import time

LOCK = Path('/tmp/hsmibot-wait-only-agent.lock')


def owner_record(raw):
    def unique(pairs):
        row = {}
        for key, value in pairs:
            if key in row:
                raise ValueError('AMBIGUOUS_OWNER_RECORD')
            row[key] = value
        return row
    row = json.loads(raw, object_pairs_hook=unique)
    if (not isinstance(row, dict) or set(row) != {'pid', 'start'} or
            type(row['pid']) is not int or row['pid'] <= 1 or
            not isinstance(row['start'], str) or not row['start'].isdigit()):
        raise ValueError('INVALID_OWNER_RECORD')
    return row


def owned_pid(lock=LOCK, proc=Path('/proc')):
    if lock.is_symlink():
        raise ValueError('UNSAFE_OWNER_FILE')
    info = lock.stat()
    if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise ValueError('UNSAFE_OWNER_FILE')
    if info.st_size > 4096:
        raise ValueError('INVALID_OWNER_RECORD')
    row = owner_record(lock.read_text())
    pid = row['pid']
    if type(pid) is not int or pid <= 1:
        raise ValueError('INVALID_OWNER_PID')
    process = proc / str(pid)
    start = (process / 'stat').read_text().rsplit(')', 1)[1].split()[19]
    if start != row['start'] or b'robot_agent.wait_only_test_node' not in (process / 'cmdline').read_bytes():
        raise ValueError('STALE_OR_UNRELATED_OWNER')
    return pid


def identity(lock=None, proc=Path('/proc')):
    lock = LOCK if lock is None else Path(lock)
    fd = os.open(lock, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise ValueError('UNSAFE_OWNER_FILE')
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            pass
        else:
            raise ValueError('OWNER_LOCK_NOT_HELD')
        row = owner_record(os.read(fd, 4097))
        pid = owned_pid(lock, proc)
        current = lock.stat()
        if (current.st_ino, current.st_dev) != (info.st_ino, info.st_dev):
            raise ValueError('OWNER_CHANGED')
        fields = (proc / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()
        if fields[0] in ('Z', 'X') or row != dict(pid=pid, start=fields[19]):
            raise ValueError('STALE_OR_UNRELATED_OWNER')
        return pid, fields[19]
    finally:
        os.close(fd)


def observe(action, timeout, expected=None):
    """Keep the validated pidfd until exit. Missing owner is never exit evidence."""
    before = identity()
    if expected is not None and before != expected:
        raise ValueError('OWNER_CHANGED')
    fd = os.pidfd_open(before[0])
    try:
        if identity() != before:
            raise ValueError('OWNER_CHANGED')
        poller = select.poll()
        poller.register(fd, select.POLLIN)
        print(json.dumps(dict(event='OWNED_WAIT_AGENT_OBSERVED', pid=before[0],
                              start=before[1], readiness_verified=False)), flush=True)
        if action == 'down':
            # ESRCH can race a natural exit; only poll readiness proves exit.
            try:
                signal.pidfd_send_signal(fd, signal.SIGTERM)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + timeout
        while True:
            events = poller.poll(max(0, int((deadline - time.monotonic()) * 1000)))
            if any(handle == fd and flags & select.POLLIN for handle, flags in events):
                print(json.dumps(dict(event='OWNED_WAIT_AGENT_EXIT_CONFIRMED',
                                      pid=before[0], start=before[1], exit_code=None)), flush=True)
                return 0
            if events or time.monotonic() >= deadline:
                raise ValueError('OWNED_WAIT_AGENT_EXIT_UNCONFIRMED')
    finally:
        os.close(fd)


def launch():
    """Own one direct child through exec and reap it; never retry startup.

    The existing script execs Python without changing PID/start. This supervisor
    waits in the container, independently of the host launcher's polling loop.
    Unexpected exec/session loss still requires live exit confirmation.
    """
    if os.environ.get('HSMIBOT_C8_LIVE_APPROVED') != 'YES':
        raise ValueError('LIVE_APPROVAL_REQUIRED')
    child = subprocess.Popen(['bash', '/tmp/hsmibot-c8-agent.sh'])
    code, bounded_out = None, False
    try:
        start = (Path('/proc') / str(child.pid) / 'stat').read_text().rsplit(')', 1)[1].split()[19]
        print(json.dumps(dict(event='OWNED_WAIT_AGENT_LAUNCHED', pid=child.pid, start=start)), flush=True)
        try:
            code = child.wait(timeout=90)
        except subprocess.TimeoutExpired:
            bounded_out = True
    finally:
        # Popen retains the unreaped direct child: no PID lookup or broad kill.
        if code is None:
            child.terminate()
            try:
                code = child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                code = child.wait(timeout=2)
    print(json.dumps(dict(event='OWNED_WAIT_AGENT_REAPED', pid=child.pid, start=start,
                          exit_code=code, bounded_out=bounded_out)), flush=True)
    return 124 if bounded_out else (0 if code == 0 else 2)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('status', 'observe', 'down', 'launch'))
    parser.add_argument('--timeout', type=float, default=10.0)
    parser.add_argument('--pid', type=int)
    parser.add_argument('--start')
    args = parser.parse_args(argv)
    if not 0 < args.timeout <= 95:
        parser.error('--timeout must be >0 and <=95 seconds')
    if (args.pid is None) != (args.start is None) or (args.action == 'down' and args.pid is None):
        parser.error('down requires the previously observed --pid and --start')
    try:
        if args.action == 'launch':
            return launch()
        if args.action == 'status':
            if args.pid is None:
                owned_pid()
            elif identity() != (args.pid, args.start):
                raise ValueError('OWNER_CHANGED')
            print('OWNED_WAIT_AGENT_RUNNING; READINESS_UNVERIFIED')
            return 0
        expected = None if args.pid is None else (args.pid, args.start)
        return observe(args.action, args.timeout, expected)
    except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError, OverflowError):
        print('NO_VERIFIED_WAIT_AGENT_OWNER', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
