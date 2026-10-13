"""Receive validated text commands over a dedicated ROS 2 input topic."""

from __future__ import annotations

import json
import threading
import time

from std_msgs.msg import String


class TextCommandCanceled(Exception):
    """Raised when a pending text receive is explicitly canceled."""


class TextCommandAdapter:
    """Accept fresh text commands only while a workflow step is waiting."""

    def __init__(self, node, topic="/robot_agent/text_command"):
        """Reuse the Robot Agent's executor rather than spinning another node."""
        self._condition = threading.Condition()
        self._closed = False
        self._waiting = False
        self._prepared = False
        self._cancelled = False
        self._expected_source = None
        self._received = None
        self._topic = topic
        self._subscription = node.create_subscription(
            String, topic, self._on_command, 10
        )

    def _on_command(self, message):
        """Ignore malformed, stale, mismatched, and unsolicited commands."""
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                return
            text = payload.get("text")
            source_type = payload.get("source_type")
            command_id = payload.get("command_id")
            if not isinstance(text, str) or not text.strip() or len(text) > 2048:
                return
            if source_type not in ("MEMBER", "STRANGER"):
                return
            if not isinstance(command_id, str) or not command_id.strip():
                return
            source_id = payload.get("source_id")
            if source_id is not None and not isinstance(source_id, str):
                return
        except (ValueError, TypeError):
            return

        with self._condition:
            if (self._closed or self._cancelled or not self._waiting
                    or self._received is not None):
                return
            if (self._expected_source is not None
                    and source_type != self._expected_source):
                return
            self._received = {
                "command_id": command_id.strip(),
                "text": text.strip(),
                "source_type": source_type,
                "source_id": source_id,
                "input_type": "TEXT",
                "topic": self._topic,
            }
            self._condition.notify_all()

    def prepare(self):
        """Arm next receive before the workflow worker is submitted."""
        with self._condition:
            if self._closed:
                raise RuntimeError("Text command adapter is closed")
            if self._waiting or self._prepared:
                raise RuntimeError("A text command request is already pending")
            self._prepared = True
            self._cancelled = False

    def cancel_pending(self):
        """Cancel an armed or waiting receive, waking its worker."""
        with self._condition:
            if self._closed or not (self._prepared or self._waiting):
                return False
            if self._cancelled:
                return False
            self._cancelled = True
            self._received = None
            self._condition.notify_all()
            return True

    def finish_pending(self):
        """Clear abandoned preparation after a step finishes."""
        with self._condition:
            if not self._waiting:
                self._prepared = False
                self._cancelled = False

    def receive(self, timeout_seconds, source_type=None):
        """Wait only for a command published after this receive call begins."""
        if isinstance(timeout_seconds, bool) or not isinstance(
                timeout_seconds, (int, float)) or not 0 < timeout_seconds <= 300:
            raise ValueError("timeout_seconds must be > 0 and <= 300")
        if source_type is not None and source_type not in ("MEMBER", "STRANGER"):
            raise ValueError("source_type must be MEMBER or STRANGER")

        with self._condition:
            if self._closed:
                raise RuntimeError("Text command adapter is closed")
            if self._waiting:
                raise RuntimeError("A text command request is already pending")
            self._waiting = True
            self._prepared = False
            self._received = None
            self._expected_source = source_type
            deadline = time.monotonic() + timeout_seconds
            try:
                while (self._received is None and not self._closed
                       and not self._cancelled):
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError("No matching TEXT command before timeout")
                    self._condition.wait(remaining)
                if self._closed:
                    raise RuntimeError("Text command adapter is closed")
                if self._cancelled:
                    raise TextCommandCanceled("TEXT receive canceled")
                return dict(self._received)
            finally:
                self._waiting = False
                self._prepared = False
                self._cancelled = False
                self._received = None
                self._expected_source = None

    def close(self):
        """Wake any waiting workflow so shutdown does not block for timeout."""
        with self._condition:
            self._closed = True
            self._condition.notify_all()
