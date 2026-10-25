"""Run inside existing ROS container: observe/terminate only the recorded WAIT Agent."""

import argparse
import json
import os
from pathlib import Path
import signal
import stat
import sys

LOCK = Path('/tmp/hsmibot-wait-only-agent.lock')


def owned_pid(lock=LOCK, proc=Path('/proc')):
    if lock.is_symlink():
        raise ValueError('UNSAFE_OWNER_FILE')
    info = lock.stat()
    if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise ValueError('UNSAFE_OWNER_FILE')
    row = json.loads(lock.read_text())
    pid = row['pid']
    if type(pid) is not int or pid <= 1:
        raise ValueError('INVALID_OWNER_PID')
    process = proc / str(pid)
    start = (process / 'stat').read_text().rsplit(')', 1)[1].split()[19]
    if start != row['start'] or b'robot_agent.wait_only_test_node' not in (process / 'cmdline').read_bytes():
        raise ValueError('STALE_OR_UNRELATED_OWNER')
    return pid


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('status', 'down'))
    args = parser.parse_args(argv)
    try:
        pid = owned_pid()
        if args.action == 'down':
            # pidfd binds the signal to this process even if its numeric PID exits
            # and is reused between validation and signaling.
            fd = os.pidfd_open(pid)
            try:
                if owned_pid() != pid:
                    raise ValueError('OWNER_CHANGED')
                signal.pidfd_send_signal(fd, signal.SIGTERM)
            finally:
                os.close(fd)
            print('OWNED_WAIT_AGENT_STOP_REQUESTED')
        else:
            print('OWNED_WAIT_AGENT_RUNNING; READINESS_UNVERIFIED')
        return 0
    except (OSError, ValueError, KeyError, IndexError, AttributeError):
        print('NO_VERIFIED_WAIT_AGENT_OWNER', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
