"""Verify preset-only audio playback and safe failure paths."""

from types import SimpleNamespace

import pytest

from robot_agent.adapters.wonderecho_preset_audio import WonderEchoPresetAudioAdapter
from robot_agent.steps.execute_action import ExecuteActionStep


class FakeEcho:
    """Record outbound I2C playback requests without hardware."""

    def __init__(self, should_fail=False):
        """Choose whether the transport should fail."""
        self.calls = []
        self.should_fail = should_fail

    def request_playback(self, phrase_type, phrase_id):
        """Simulate a playback request, not completed playback."""
        self.calls.append((phrase_type, phrase_id))
        if self.should_fail:
            raise OSError("I2C write failed")
        return {
            "request_sent": True,
            "playback_confirmed": False,
            "phrase_type": phrase_type,
            "phrase_id": phrase_id,
        }


def request(params):
    """Create a minimal PLAY_AUDIO request for step-level tests."""
    return SimpleNamespace(action="PLAY_AUDIO", step_id="audio-test", params=params)


def test_exact_verified_phrase_uses_correct_i2c_id():
    """Dispatch only the verified phrase and preserve uncertainty."""
    echo = FakeEcho()
    step = ExecuteActionStep(object(), WonderEchoPresetAudioAdapter(echo))
    result = step.execute(
        request({"mode": "TTS", "content": "Hazardous waste"}),
        SimpleNamespace(workflow_id="wf-audio-test"),
    )
    assert result.status == "SUCCEEDED"
    assert echo.calls == [(0xFF, 3)]
    assert result.output["backend"] == "WONDERECHO_PRESET"
    assert result.output["text_synthesized"] is False
    assert result.output["request_sent"] is True
    assert result.output["playback_confirmed"] is False


@pytest.mark.parametrize("params", [
    {"mode": "TTS", "content": "Warning, smoke detected"},
    {"mode": "SIREN"},
    {"mode": "TTS", "content": "Moving forward", "volume": 50},
    {"mode": "TTS", "content": "Moving forward", "duration_seconds": 5},
])
def test_unsupported_requests_fail_without_audio(params):
    """Reject fabricated announcements, sirens, volume and duration."""
    echo = FakeEcho()
    step = ExecuteActionStep(object(), WonderEchoPresetAudioAdapter(echo))
    result = step.execute(request(params), SimpleNamespace(workflow_id="wf-test"))
    assert result.status == "FAILED"
    assert echo.calls == []


def test_i2c_failure_does_not_claim_success():
    """Propagate hardware failures into a failed StepResult."""
    echo = FakeEcho(should_fail=True)
    step = ExecuteActionStep(object(), WonderEchoPresetAudioAdapter(echo))
    result = step.execute(
        request({"mode": "TTS", "content": "Moving forward"}),
        SimpleNamespace(workflow_id="wf-test"),
    )
    assert result.status == "FAILED"
    assert "I2C" in result.error


def test_missing_backend_does_not_claim_success():
    """Reject playback gracefully if no hardware adapter is available."""
    step = ExecuteActionStep(object())
    result = step.execute(
        request({"mode": "TTS", "content": "Moving forward"}),
        SimpleNamespace(workflow_id="wf-test"),
    )
    assert result.status == "FAILED"
