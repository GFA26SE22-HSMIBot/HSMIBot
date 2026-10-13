"""Cancellation regression tests for the TEXT command adapter and step."""

import json
import threading
import time

from std_msgs.msg import String

from robot_agent.adapters.text_command import TextCommandAdapter
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.communicate import CommunicateStep


class FakeNode:
    """Provide a lightweight ROS-like subscription registration."""

    def create_subscription(self, msg_type, topic, callback, depth):
        """Retain the callback for simulated incoming messages."""
        self.callback = callback
        return object()


def make_adapter():
    """Create an adapter without a live ROS executor."""
    return TextCommandAdapter(FakeNode())


def make_request():
    """Create a valid TEXT receive request."""
    return StepRequest('s1', 'COMMUNICATE', 'RECEIVE_COMMAND', {
        'input_type': 'TEXT', 'timeout_seconds': 3,
    })


def test_cancel_prepared_before_worker_starts():
    """Retain cancellation that arrives before receive starts."""
    adapter = make_adapter()
    adapter.prepare()
    assert adapter.cancel_pending() is True
    result = CommunicateStep(adapter).execute(make_request(), WorkflowContext('w1'))
    assert result.status == StepStatus.CANCELED
    assert adapter.cancel_pending() is False
    adapter.close()


def test_cancel_waiting_receive_returns_canceled():
    """Wake the worker immediately when its pending receive is canceled."""
    adapter = make_adapter()
    adapter.prepare()
    output = []
    worker = threading.Thread(target=lambda: output.append(
        CommunicateStep(adapter).execute(make_request(), WorkflowContext('w1'))
    ))
    worker.start()
    limit = time.monotonic() + 2
    while time.monotonic() < limit:
        with adapter._condition:
            if adapter._waiting:
                break
        time.sleep(0.005)
    else:
        raise AssertionError('Worker never entered receive')
    assert adapter.cancel_pending() is True
    worker.join(timeout=1)
    assert not worker.is_alive()
    assert output[0].status == StepStatus.CANCELED
    adapter.close()


def test_commands_after_cancel_are_ignored():
    """A late command cannot turn a canceled receive into a success."""
    node = FakeNode()
    adapter = TextCommandAdapter(node)
    adapter.prepare()
    assert adapter.cancel_pending()
    msg = String()
    msg.data = json.dumps({
        'command_id': 'one', 'text': 'hello', 'source_type': 'MEMBER',
    })
    node.callback(msg)
    result = CommunicateStep(adapter).execute(make_request(), WorkflowContext('w1'))
    assert result.status == StepStatus.CANCELED
    adapter.close()


def test_next_receive_can_succeed_after_cancel():
    """Cancellation state must not leak into a subsequent workflow."""
    node = FakeNode()
    adapter = TextCommandAdapter(node)
    adapter.prepare()
    assert adapter.cancel_pending()
    first = CommunicateStep(adapter).execute(make_request(), WorkflowContext('w1'))
    assert first.status == StepStatus.CANCELED
    adapter.prepare()
    results = []
    worker = threading.Thread(target=lambda: results.append(
        CommunicateStep(adapter).execute(make_request(), WorkflowContext('w2'))
    ))
    worker.start()
    limit = time.monotonic() + 2
    while time.monotonic() < limit:
        with adapter._condition:
            if adapter._waiting:
                break
        time.sleep(0.005)
    msg = String()
    msg.data = json.dumps({
        'command_id': 'two', 'text': 'proceed', 'source_type': 'MEMBER',
    })
    node.callback(msg)
    worker.join(timeout=1)
    assert not worker.is_alive()
    assert results[0].status == StepStatus.SUCCEEDED
    adapter.close()


def test_finish_pending_clears_abandoned_reservation():
    """Invalid or unsupported requests must not reserve future receives."""
    adapter = make_adapter()
    adapter.prepare()
    adapter.finish_pending()
    assert not adapter.cancel_pending()
    adapter.prepare()
    adapter.close()
