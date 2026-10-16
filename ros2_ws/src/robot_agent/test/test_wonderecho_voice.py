"""Real VOICE step semantics with simulated WonderEcho data."""

import threading
import time
from collections import deque

from robot_agent.adapters.voice_command import WonderEchoVoiceAdapter
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.communicate import CommunicateStep


class FakeEcho:
    def __init__(self, values=()):
        self.values = deque(values)
        self.lock = threading.Lock()

    def read_command_id(self):
        with self.lock:
            return self.values.popleft() if self.values else 0


class FakeText:
    def receive(self, **_kwargs):
        raise AssertionError("VOICE must not call the text adapter")


def run_voice(adapter, **extra):
    params = {"input_type": "VOICE", "timeout_seconds": 0.3, **extra}
    request = StepRequest("voice-1", "COMMUNICATE", "RECEIVE_COMMAND", params)
    return CommunicateStep(FakeText(), voice_adapter=adapter).execute(
        request, WorkflowContext("wf-voice")
    )


def test_voice_receives_id_1_with_no_claim_about_identity():
    adapter = WonderEchoVoiceAdapter(FakeEcho([0, 1]), poll_interval=0.001)
    result = run_voice(adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["command_id"] == "1"
    assert result.output["text"] == "forward"
    assert result.output["identity_verified"] is False
    assert "source_type" not in result.output


def test_voice_ignores_stale_nonzero_until_idle():
    adapter = WonderEchoVoiceAdapter(FakeEcho([1, 0, 1]), poll_interval=0.001)
    result = run_voice(adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["command_id"] == "1"


def test_voice_timeout():
    adapter = WonderEchoVoiceAdapter(FakeEcho(), poll_interval=0.001)
    result = run_voice(adapter, timeout_seconds=0.035)
    assert result.status == StepStatus.FAILED
    assert "timeout" in result.error


def test_voice_rejects_unverifiable_source_type():
    adapter = WonderEchoVoiceAdapter(FakeEcho([0, 1]))
    result = run_voice(adapter, source_type="MEMBER")
    assert result.status == StepStatus.FAILED
    assert "cannot verify" in result.error


def test_voice_cancel_prepared_before_worker():
    adapter = WonderEchoVoiceAdapter(FakeEcho([0, 1]))
    adapter.prepare()
    assert adapter.cancel_pending() is True
    result = run_voice(adapter)
    assert result.status == StepStatus.CANCELED
    assert adapter.cancel_pending() is False


def test_voice_cancel_during_wait():
    adapter = WonderEchoVoiceAdapter(FakeEcho(), poll_interval=0.01)
    adapter.prepare()
    results = []
    thread = threading.Thread(target=lambda: results.append(
        run_voice(adapter, timeout_seconds=2)))
    thread.start()
    time.sleep(0.06)
    assert adapter.cancel_pending()
    thread.join(timeout=1)
    assert not thread.is_alive()
    assert results[0].status == StepStatus.CANCELED


def test_voice_next_receive_after_cancel():
    echo = FakeEcho([0, 1])
    adapter = WonderEchoVoiceAdapter(echo, poll_interval=0.001)
    adapter.prepare()
    assert adapter.cancel_pending()
    assert run_voice(adapter).status == StepStatus.CANCELED
    adapter.prepare()
    assert run_voice(adapter).status == StepStatus.SUCCEEDED


def test_voice_unconfigured_fails_safely():
    adapter = WonderEchoVoiceAdapter(None)
    assert run_voice(adapter).status == StepStatus.FAILED


def test_voice_command_unknown_id_does_not_invent_phrase():
    adapter = WonderEchoVoiceAdapter(FakeEcho([0, 42]), poll_interval=0.001)
    result = run_voice(adapter)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["command_id"] == "42"
    assert "text" not in result.output
