from robot_agent.dispatcher import WorkflowDispatcher
from robot_agent.models import (
    StepRequest,
    StepResult,
    StepStatus,
    WorkflowContext,
)
from robot_agent.registry import StepRegistry
from robot_agent.steps.base import BaseStep


class SuccessfulStep(BaseStep):

    @property
    def step_type(self) -> str:
        return "NAVIGATE"

    def execute(
        self,
        request: StepRequest,
        context: WorkflowContext,
    ) -> StepResult:
        return StepResult.success(
            step_id=request.step_id,
            output={
                "action": request.action,
                "executed": True,
            },
        )


class FailingStep(BaseStep):

    @property
    def step_type(self) -> str:
        return "FAIL_TEST"

    def execute(
        self,
        request: StepRequest,
        context: WorkflowContext,
    ) -> StepResult:
        raise RuntimeError("Simulated step failure")


def test_dispatch_success():
    registry = StepRegistry()
    registry.register(SuccessfulStep())

    dispatcher = WorkflowDispatcher(registry)
    context = WorkflowContext(workflow_id="workflow-001")

    request = StepRequest(
        step_id="step-001",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": 1.0,
            "y": 2.0,
            "yaw": 0.5,
        },
    )

    result = dispatcher.dispatch(request, context)

    assert result.status == StepStatus.SUCCEEDED
    assert result.output["executed"] is True
    assert result.output["action"] == "MOVE_TO_POINT"


def test_dispatch_records_result_in_context():
    registry = StepRegistry()
    registry.register(SuccessfulStep())

    dispatcher = WorkflowDispatcher(registry)
    context = WorkflowContext(workflow_id="workflow-001")

    request = StepRequest(
        step_id="step-001",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
    )

    result = dispatcher.dispatch(request, context)

    assert context.get_result("step-001") is result


def test_unknown_step_type_returns_failure():
    registry = StepRegistry()
    dispatcher = WorkflowDispatcher(registry)

    context = WorkflowContext(workflow_id="workflow-001")

    request = StepRequest(
        step_id="step-002",
        step_type="UNKNOWN",
        action="DO_SOMETHING",
    )

    result = dispatcher.dispatch(request, context)

    assert result.status == StepStatus.FAILED
    assert "No handler registered" in result.error


def test_handler_exception_returns_failure():
    registry = StepRegistry()
    registry.register(FailingStep())

    dispatcher = WorkflowDispatcher(registry)
    context = WorkflowContext(workflow_id="workflow-001")

    request = StepRequest(
        step_id="step-003",
        step_type="FAIL_TEST",
        action="FAIL",
    )

    result = dispatcher.dispatch(request, context)

    assert result.status == StepStatus.FAILED
    assert result.error == "Simulated step failure"


def test_failed_result_is_also_recorded():
    registry = StepRegistry()
    dispatcher = WorkflowDispatcher(registry)

    context = WorkflowContext(workflow_id="workflow-001")

    request = StepRequest(
        step_id="step-004",
        step_type="NOT_REGISTERED",
        action="TEST",
    )

    result = dispatcher.dispatch(request, context)

    assert context.get_result("step-004") is result
    assert result.status == StepStatus.FAILED
