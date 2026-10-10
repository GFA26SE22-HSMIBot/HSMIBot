from __future__ import annotations

from abc import ABC, abstractmethod

from robot_agent.models import StepRequest, StepResult, WorkflowContext


class BaseStep(ABC):
    """Base interface implemented by every workflow step type."""

    @property
    @abstractmethod
    def step_type(self) -> str:
        """Return the step type handled by this implementation."""
        raise NotImplementedError

    @abstractmethod
    def execute(
        self,
        request: StepRequest,
        context: WorkflowContext,
    ) -> StepResult:
        """Execute one workflow step."""
        raise NotImplementedError
