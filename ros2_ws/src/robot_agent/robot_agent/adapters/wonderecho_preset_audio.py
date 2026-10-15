"""Play only verified, exact WonderEcho firmware phrases."""

from __future__ import annotations


class WonderEchoPresetAudioAdapter:
    """Send I2C requests for verified firmware phrases, not arbitrary TTS."""

    # Include only phrases actually heard on this WonderEcho firmware.
    # Extend the allowlist only after verifying the exact spoken phrase and ID.
    PRESETS = {
        "Moving forward": (0x00, 1),
        "Hazardous waste": (0xFF, 3),
    }

    def __init__(self, echo, dynamic_tts=None):
        """Accept WonderEcho and an optional dynamic synthesis backend."""
        self._echo = echo
        self._dynamic_tts = dynamic_tts

    def play(self, mode, content=None):
        """Request playback; never claim audio synthesis or completion."""
        if mode == "SIREN":
            raise RuntimeError(
                "SIREN requires a verified siren sound in WonderEcho firmware"
            )
        if mode != "TTS":
            raise ValueError("mode must be SIREN or TTS")
        if not isinstance(content, str) or not content.strip():
            raise ValueError("content is required for preset playback")

        phrase = content.strip()
        if phrase not in self.PRESETS:
            if self._dynamic_tts is not None:
                return self._dynamic_tts.speak(phrase)
            raise ValueError(
                "Arbitrary TTS is unsupported; phrase is not in verified "
                f"WonderEcho presets: {phrase!r}"
            )
        if self._echo is None:
            raise RuntimeError("WonderEcho I2C backend is not configured")

        phrase_type, phrase_id = self.PRESETS[phrase]
        result = self._echo.request_playback(phrase_type, phrase_id)
        if result.get("request_sent") is not True:
            raise RuntimeError("WonderEcho did not confirm I2C playback request")

        return {
            "backend": "WONDERECHO_PRESET",
            "speech_mode": "PRESET",
            "content": phrase,
            "text_synthesized": False,
            **result,
        }
