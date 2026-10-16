"""Unit tests for offline TTS without requiring a speaker or ALSA."""

from pathlib import Path
from types import SimpleNamespace

import pytest

from robot_agent.adapters.espeak_dynamic_tts import EspeakDynamicTTSAdapter
from robot_agent.adapters.wonderecho_preset_audio import WonderEchoPresetAudioAdapter
from robot_agent.steps.execute_action import ExecuteActionStep


class FakeEcho:
    """Simulate WonderEcho playback without an I2C device."""

    def __init__(self):
        """Keep track of preset requests."""
        self.calls = []

    def request_playback(self, phrase_type, phrase_id):
        """Record a known phrase request."""
        self.calls.append((phrase_type, phrase_id))
        return {"request_sent": True, "playback_confirmed": False,
                "phrase_type": phrase_type, "phrase_id": phrase_id}


class FakeRunner:
    """Generate dummy WAV bytes and simulate successful/failed playback."""

    def __init__(self, fail_command=None):
        """Choose an executable name to make fail."""
        self.commands = []
        self.fail_command = fail_command

    def __call__(self, argv, **kwargs):
        """Record command and produce dummy WAV on eSpeak invocation."""
        self.commands.append(argv)
        if argv[0] == "espeak-ng" and self.fail_command != argv[0]:
            Path(argv[argv.index("-w") + 1]).write_bytes(b"RIFF" + bytes(60))
        return SimpleNamespace(
            returncode=(1 if argv[0] == self.fail_command else 0),
            stdout="", stderr="simulated error",
        )


def make_step(echo, runner):
    """Create a hybrid preset/dynamic audio step with fake subprocesses."""
    dynamic = EspeakDynamicTTSAdapter(device="plughw:0,0", voice="auto", runner=runner)
    audio = WonderEchoPresetAudioAdapter(echo, dynamic_tts=dynamic)
    return ExecuteActionStep(object(), audio)


def call_step(step, text):
    """Invoke PLAY_AUDIO in the same shape as the Robot Agent dispatcher."""
    req = SimpleNamespace(
        action="PLAY_AUDIO", step_id="tts-dynamic-test",
        params={"mode": "TTS", "content": text},
    )
    return step.execute(req, SimpleNamespace(workflow_id="wf-dynamic-tts"))


def test_arbitrary_english_generates_and_plays_wav():
    """Unlisted English text must go through the dynamic TTS engine."""
    echo, runner = FakeEcho(), FakeRunner()
    result = call_step(make_step(echo, runner), "Warning, smoke detected")
    assert result.status == "SUCCEEDED"
    assert echo.calls == []
    assert [cmd[0] for cmd in runner.commands] == ["espeak-ng", "aplay"]
    assert result.output["backend"] == "ESPEAK_NG_ALSA"
    assert result.output["text_synthesized"] is True
    assert result.output["tts_voice"] == "en"
    assert result.output["playback_confirmed"] is False


def test_vietnamese_text_selects_vietnamese_voice():
    """Detect Vietnamese text with diacritics and use its voice."""
    runner = FakeRunner()
    result = call_step(make_step(FakeEcho(), runner), "Cảnh báo phát hiện khói")
    assert result.status == "SUCCEEDED"
    assert result.output["tts_voice"] == "vi"
    assert runner.commands[0][2] == "vi"


def test_verified_preset_stays_on_wonderecho():
    """Do not accidentally reroute verified presets to ALSA."""
    echo, runner = FakeEcho(), FakeRunner()
    result = call_step(make_step(echo, runner), "Hazardous waste")
    assert result.status == "SUCCEEDED"
    assert result.output["backend"] == "WONDERECHO_PRESET"
    assert echo.calls == [(255, 3)]
    assert runner.commands == []


@pytest.mark.parametrize("which", ["espeak-ng", "aplay"])
def test_command_failure_fails_step(which):
    """Synthesis or playback errors must never produce SUCCEEDED."""
    runner = FakeRunner(fail_command=which)
    result = call_step(make_step(FakeEcho(), runner), "Dynamic warning message")
    assert result.status == "FAILED"
    assert "failed" in result.error


def test_content_size_guard_rejects_before_synthesis():
    """Reject huge requests without running external commands."""
    runner = FakeRunner()
    result = call_step(make_step(FakeEcho(), runner), "a" * 501)
    assert result.status == "FAILED"
    assert "500" in result.error
    assert runner.commands == []


def test_original_adapter_still_rejects_unknown_text_without_dynamic_backend():
    """Preserve backward-compatible safe failure if TTS not configured."""
    echo = FakeEcho()
    result = call_step(ExecuteActionStep(object(), WonderEchoPresetAudioAdapter(echo)),
                       "Warning, smoke detected")
    assert result.status == "FAILED"
    assert "unsupported" in result.error.lower()
    assert echo.calls == []
