"""Tests for the COMMUNICATE text workflow step and ROS adapter."""

import json
import threading
import time

from std_msgs.msg import String

from robot_agent.adapters.text_command import TextCommandAdapter
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.communicate import CommunicateStep


class FakeNode:
    """Capture a subscription callback without starting ROS."""

    def create_subscription(self, msg_type, topic, callback, qos):
        """Expose the command callback for injection."""
        self.callback = callback
        return object()


def message(text="Go to kitchen", source_type="MEMBER", command_id="cmd-1"):
    """Construct a representative command payload."""
    data = {"text": text, "source_type": source_type,
            "command_id": command_id}
    return String(data=json.dumps(data))


def step(adapter, params):
    """Run COMMUNICATE directly using the real wait adapter."""
    request = StepRequest("s1", "COMMUNICATE", "RECEIVE_COMMAND", params)
    return CommunicateStep(adapter).execute(request, WorkflowContext("wf1"))


def test_receive_matching_command():
    """Receive only an appropriate command after a workflow starts."""
    node = FakeNode()
    adapter = TextCommandAdapter(node)
    results = []
    worker = threading.Thread(target=lambda: results.append(step(adapter, {
        "input_type": "TEXT", "source_type": "MEMBER", "timeout_seconds": 2
    })))
    worker.start()
    time.sleep(0.05)
    node.callback(message(source_type="STRANGER", command_id="wrong"))
    node.callback(message(command_id="match"))
    worker.join(2)
    assert not worker.is_alive()
    assert results[0].status == StepStatus.SUCCEEDED
    assert results[0].output["command_id"] == "match"
    assert results[0].output["text"] == "Go to kitchen"
    adapter.close()


def test_old_command_is_not_reused():
    """Ignore messages received before the workflow wait begins."""
    node = FakeNode()
    adapter = TextCommandAdapter(node)
    node.callback(message(command_id="old"))
    result = step(adapter, {"input_type": "TEXT", "timeout_seconds": 0.05})
    assert result.status == StepStatus.FAILED
    assert "timeout" in result.error
    adapter.close()


def test_invalid_inputs_and_voice_fail():
    """Reject unsupported or invalid workflow parameters."""
    node = FakeNode()
    adapter = TextCommandAdapter(node)
    for params in (
        {"input_type": "VOICE"},
        {"input_type": "TEXT", "timeout_seconds": True},
        {"input_type": "TEXT", "timeout_seconds": 0},
        {"input_type": "TEXT", "source_type": "ADMIN"},
        {"input_type": "TEXT", "unexpected": 1},
    ):
        assert step(adapter, params).status == StepStatus.FAILED
    adapter.close()


def test_invalid_message_is_ignored():
    """Reject malformed JSON and invalid command contents."""
    node = FakeNode()
    adapter = TextCommandAdapter(node)
    node.callback(String(data="not-json"))
    node.callback(message(text=""))
    result = step(adapter, {"input_type": "TEXT", "timeout_seconds": 0.05})
    assert result.status == StepStatus.FAILED
    adapter.close()


def test_shutdown_unblocks_waiter():
    """Release blocked worker when the adapter closes."""
    node = FakeNode()
    adapter = TextCommandAdapter(node)
    results = []
    worker = threading.Thread(target=lambda: results.append(step(adapter, {
        "input_type": "TEXT", "timeout_seconds": 30
    })))
    worker.start()
    time.sleep(0.05)
    adapter.close()
    worker.join(2)
    assert not worker.is_alive()
    assert results[0].status == StepStatus.FAILED
