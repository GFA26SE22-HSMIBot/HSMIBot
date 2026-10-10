from __future__ import annotations

from typing import Dict, List

from robot_agent.steps.base import BaseStep


class StepRegistry:
    """Registry that maps workflow step types to step implementations."""

    def __init__(self) -> None:
        self._steps: Dict[str, BaseStep] = {}

    @staticmethod
    def _normalize_step_type(step_type: str) -> str:
        if not isinstance(step_type, str) or not step_type.strip():
            raise ValueError("step_type must be a non-empty string")

        return step_type.strip().upper()

    def register(self, step: BaseStep) -> None:
        """Register one step implementation."""
        if not isinstance(step, BaseStep):
            raise TypeError("step must be an instance of BaseStep")

        step_type = self._normalize_step_type(step.step_type)

        if step_type in self._steps:
            raise ValueError(
                f"Step type '{step_type}' is already registered"
            )

        self._steps[step_type] = step

    def get(self, step_type: str) -> BaseStep:
        """Return the implementation registered for a step type."""
        normalized = self._normalize_step_type(step_type)

        if normalized not in self._steps:
            raise KeyError(
                f"No handler registered for step type '{normalized}'"
            )

        return self._steps[normalized]

    def contains(self, step_type: str) -> bool:
        """Return True when a step type has been registered."""
        normalized = self._normalize_step_type(step_type)
        return normalized in self._steps

    def supported_step_types(self) -> List[str]:
        """Return all registered step types."""
        return sorted(self._steps.keys())
