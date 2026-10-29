"""Opt-in, test-only Agent entrypoint. Never selected by normal Agent startup."""

from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import signal
import stat

import rclpy

from robot_agent.isolated_wait import WaitOnlyTestStep, admission_error, decode_request
from robot_agent.registry import StepRegistry
from robot_agent.request_pipeline import AgentRequestPipeline


class WaitOnlyTestAgentNode(AgentRequestPipeline):
    """Real Agent pipeline with only one bounded, non-motion handler registered."""

    def __init__(self):
        super().__init__('robot_agent_wait_only_test')
        registry = StepRegistry()
        registry.register(WaitOnlyTestStep())
        self._initialize_request_pipeline(registry)
        self.get_logger().info('TEST ONLY: CONDITION/WAIT, integer duration 1; no optional adapters')

    def _decode_request(self, raw):
        return decode_request(raw)

    def _admission_error(self, payload, request):
        if set(payload) - {'workflow_id', 'step_id', 'type', 'action', 'params'}:
            return 'ISOLATED_WAIT_PAYLOAD_FIELDS_REJECTED'
        return admission_error(request)

    def close(self):
        self._worker.shutdown(wait=True, cancel_futures=True)


@contextmanager
def instance_lock():
    """All source/console invocations in the existing ROS container share a lock."""
    fd = os.open('/tmp/hsmibot-wait-only-agent.lock',
                 os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise RuntimeError('UNSAFE_WAIT_AGENT_LOCK')
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        start = Path('/proc/self/stat').read_text().rsplit(')', 1)[1].split()[19]
        record = json.dumps(dict(pid=os.getpid(), start=start)).encode()
        os.ftruncate(fd, 0)
        os.write(fd, record)
        os.fsync(fd)
        yield
    finally:
        os.close(fd)


def _run(args):
    terminate = signal.getsignal(signal.SIGTERM)
    rclpy.init(args=args)
    # Preserve our graceful worker drain even if rclpy installed signal handlers.
    signal.signal(signal.SIGTERM, terminate)
    node = None
    try:
        node = WaitOnlyTestAgentNode()
        # Our Python SIGTERM handler replaces rclpy's wakeup handler. Bound
        # idle DDS waits so Python can handle TERM even with no incoming work.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    """Explicit isolated entrypoint; reject duplicate ownership before ROS init."""
    with instance_lock():
        previous = signal.getsignal(signal.SIGTERM)
        def terminate(_signum, _frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, terminate)
        try:
            _run(args)
        finally:
            signal.signal(signal.SIGTERM, previous)
