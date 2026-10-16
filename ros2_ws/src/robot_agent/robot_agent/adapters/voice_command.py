"""
Receive WonderEcho voice IDs with explicit lifecycle and cancellation.

WonderEcho reports offline-command IDs, NOT speaker identities. Never infer
MEMBER/STRANGER from a recognized phrase.
"""

from __future__ import annotations

import threading
import time


class VoiceCommandCanceled(Exception):
    """Raised when an armed/waiting voice receive is canceled."""


class WonderEchoVoiceAdapter:
    """Poll an injected I2C transport, accepting only a fresh command."""

    # Confirmed on the actual HSMIBot WonderEcho: saying "forward" yielded 1.
    # Add other mappings only after testing the installed firmware.
    KNOWN_PHRASES = {1: "forward"}

    def __init__(self, echo=None, poll_interval=0.05):
        self._echo = echo
        self._poll_interval = poll_interval
        self._lock = threading.Lock()
        self._cancel_event = threading.Event()
        self._closed = False
        self._prepared = False
        self._waiting = False

    def prepare(self):
        """Arm the next receive; a canceled reservation is retained."""
        with self._lock:
            if self._closed:
                raise RuntimeError("VOICE command adapter is closed")
            if self._prepared or self._waiting:
                raise RuntimeError("A VOICE command request is already pending")
            self._cancel_event.clear()
            self._prepared = True

    def cancel_pending(self):
        """Signal an armed or active receive; never block waiting on I2C."""
        with self._lock:
            if self._closed or not (self._prepared or self._waiting):
                return False
            if self._cancel_event.is_set():
                return False
            self._cancel_event.set()
            return True

    def finish_pending(self):
        """Clear abandoned preparations from requests rejected by validation."""
        with self._lock:
            if not self._waiting:
                self._prepared = False
                self._cancel_event.clear()

    def close(self):
        """Unblock a receive during node shutdown."""
        with self._lock:
            self._closed = True
            self._cancel_event.set()

    def receive(self, timeout_seconds, source_type=None):
        """
        Return one fresh ID only after observing an idle (zero) sample.

        The initial nonzero reading can be a stale command from before the
        workflow started, so it is intentionally ignored until idle is seen.
        """
        if isinstance(timeout_seconds, bool) or not isinstance(
                timeout_seconds, (int, float)) or not 0 < timeout_seconds <= 300:
            raise ValueError("timeout_seconds must be > 0 and <= 300")
        if source_type is not None:
            raise ValueError(
                "WonderEcho VOICE cannot verify MEMBER or STRANGER source_type"
            )
        with self._lock:
            if self._closed:
                raise RuntimeError("VOICE command adapter is closed")
            if self._waiting:
                raise RuntimeError("A VOICE command request is already pending")
            self._waiting = True
            self._prepared = False

        try:
            # Keep prepared-before-worker cancellation intact: do not clear it.
            if self._echo is None:
                raise RuntimeError("WonderEcho I2C backend is not configured")
            deadline = time.monotonic() + timeout_seconds
            saw_idle = False
            while True:
                if self._cancel_event.is_set():
                    with self._lock:
                        if self._closed:
                            raise RuntimeError("VOICE command adapter is closed")
                    raise VoiceCommandCanceled("VOICE receive canceled")

                if time.monotonic() >= deadline:
                    raise TimeoutError("No fresh VOICE command before timeout")

                command_id = self._echo.read_command_id()
                if type(command_id) is not int or not 0 <= command_id <= 255:
                    raise OSError("Invalid WonderEcho command ID")

                if command_id == 0:
                    saw_idle = True
                elif saw_idle:
                    output = {
                        "input_type": "VOICE",
                        "command_id": str(command_id),
                        "raw_command_id": command_id,
                        "device": "WonderEcho",
                        "identity_verified": False,
                    }
                    phrase = self.KNOWN_PHRASES.get(command_id)
                    if phrase is not None:
                        output["text"] = phrase
                    return output

                remaining = max(0, deadline - time.monotonic())
                self._cancel_event.wait(min(self._poll_interval, remaining))
        finally:
            with self._lock:
                self._waiting = False
                self._prepared = False
                self._cancel_event.clear()
