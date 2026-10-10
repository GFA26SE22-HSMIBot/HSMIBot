from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any, Dict


@dataclass
class NavigationResult:
    """Result returned by a navigation backend."""

    success: bool
    canceled: bool = False
    timed_out: bool = False
    message: str = ""
    data: Dict[str, Any] = field(default_factory=dict)


class NavigationAdapter(ABC):
    """Abstraction used by workflow steps to control robot navigation."""

    @abstractmethod
    def move_to_point(
        self,
        x: float,
        y: float,
        yaw: float,
        frame_id: str = "map",
        timeout_seconds: float | None = None,
        max_speed: float | None = None,
    ) -> NavigationResult:
        """Move the robot to one pose in the requested coordinate frame."""
        raise NotImplementedError
