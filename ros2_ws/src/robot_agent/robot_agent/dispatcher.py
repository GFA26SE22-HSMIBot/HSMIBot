from __future__ import annotations

from robot_agent.models import StepRequest, StepResult, WorkflowContext
from robot_agent.registry import StepRegistry


class WorkflowDispatcher:
    """Dispatch workflow steps to their registered implementations."""

    def __init__(self, registry: StepRegistry) -> None:
        self._registry = registry

    def dispatch(
        self,
        request: StepRequest,
        context: WorkflowContext,
    ) -> StepResult:
        """Execute one step and record its result in the workflow context."""
        try:
            handler = self._registry.get(request.step_type)

            result = handler.execute(
                request=request,
                context=context,
            )

            if not isinstance(result, StepResult):
                raise TypeError(
                    "Step handler must return a StepResult instance"
                )

        except Exception as exc:
            result = StepResult.failure(
                step_id=request.step_id,
                error=str(exc),
            )

        context.record_result(result)

        return result
