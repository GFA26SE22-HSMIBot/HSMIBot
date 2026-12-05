"""Synthesize arbitrary alert text using eSpeak NG and play through ALSA."""

from __future__ import annotations

import os
from pathlib import Path
import re
import subprocess
import tempfile


class EspeakDynamicTTSAdapter:
    """Use eSpeak NG offline; never route audio through WonderEcho I2C."""

    MAX_CHARS = 500
    VIETNAMESE_CHARS = re.compile(
        r"[À-ỹĐđĂăÂâÊêÔôƠơƯư]"
    )

    def __init__(self, device=None, voice=None, runner=None):
        """Allow injection of the playback device and subprocess runner."""
        # Pi has HDMI devices before the attached MAX98357A speaker in ALSA order.
        # Pin the default by card name so successful playback is sent to the speaker,
        # not silently to an unconnected HDMI output. Deployments may still override it.
        self._device = device or os.environ.get(
            "HSMIBOT_TTS_ALSA_DEVICE", "plughw:CARD=MAX98357A,DEV=0"
        )
        self._voice = voice or os.environ.get("HSMIBOT_TTS_VOICE", "auto")
        if self._voice not in ("auto", "en", "vi"):
            raise ValueError("HSMIBOT_TTS_VOICE must be auto, en, or vi")
        self._run = runner or subprocess.run

    def speak(self, content):
        """Synthesize a WAV file and synchronously submit it to ALSA."""
        if not isinstance(content, str) or not content.strip():
            raise ValueError("TTS content must be non-empty text")
        text = content.strip()
        if len(text) > self.MAX_CHARS:
            raise ValueError("TTS content exceeds 500 characters")
        if any(ord(character) < 32 and character not in "\t\n" for character in text):
            raise ValueError("TTS content contains unsupported control characters")

        voice = self._voice
        if voice == "auto":
            voice = "vi" if self.VIETNAMESE_CHARS.search(text) else "en"

        with tempfile.TemporaryDirectory(prefix="hsmibot-tts-") as tmp_dir:
            text_file = Path(tmp_dir) / "speech.txt"
            wave_file = Path(tmp_dir) / "speech.wav"
            text_file.write_text(text, encoding="utf-8")

            self._execute(
                ["espeak-ng", "-v", voice, "-b", "1", "-f", str(text_file), "-w", str(wave_file)],
                timeout=30,
                label="TTS synthesis",
            )
            if not wave_file.is_file() or wave_file.stat().st_size <= 44:
                raise RuntimeError("eSpeak NG did not create a valid-sized WAV file")

            self._execute(
                ["aplay", "-q", "-D", self._device, str(wave_file)],
                timeout=60,
                label="ALSA audio playback",
            )

        return {
            "backend": "ESPEAK_NG_ALSA",
            "speech_mode": "DYNAMIC_TTS",
            "content": text,
            "text_synthesized": True,
            "tts_voice": voice,
            "audio_device": self._device,
            "playback_command_succeeded": True,
            "playback_confirmed": False,
        }

    def _execute(self, command, timeout, label):
        """Run a fixed argument vector without invoking a shell."""
        try:
            result = self._run(
                command, capture_output=True, text=True, timeout=timeout, check=False
            )
        except FileNotFoundError as exc:
            raise RuntimeError(
                f"{label}: executable {command[0]!r} not installed"
            ) from exc
        except subprocess.TimeoutExpired as exc:
            raise TimeoutError(f"{label} timed out after {timeout}s") from exc
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or "unknown error").strip()[:400]
            raise RuntimeError(f"{label} failed: {detail}")
