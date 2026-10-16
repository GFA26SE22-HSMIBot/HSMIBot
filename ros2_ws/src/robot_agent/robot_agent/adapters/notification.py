"""Backend-independent notification delivery contract."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Any, Dict, Optional


@dataclass(frozen=True)
class DeliveryReceipt:
    """Confirmation produced by a backend notification adapter."""

    acknowledged: bool
    reference_id: Optional[str] = None
    detail: Optional[str] = None


class NotificationAdapter(ABC):
    """Interface for confirmed alert and event delivery."""

    @abstractmethod
    def push_alert(self, payload: Dict[str, Any]) -> DeliveryReceipt:
        """Deliver an alert and return the backend acknowledgement."""
        raise NotImplementedError

    @abstractmethod
    def log_event(self, payload: Dict[str, Any]) -> DeliveryReceipt:
        """Persist an event and return the backend acknowledgement."""
        raise NotImplementedError


class UnconfiguredNotificationAdapter(NotificationAdapter):
    """Fail closed until a real backend delivery adapter is provided."""

    def push_alert(self, payload: Dict[str, Any]) -> DeliveryReceipt:
        """Reject alert delivery without a configured backend."""
        raise RuntimeError("NOTIFY backend is not configured")

    def log_event(self, payload: Dict[str, Any]) -> DeliveryReceipt:
        """Reject event delivery without a configured backend."""
        raise RuntimeError("NOTIFY backend is not configured")
