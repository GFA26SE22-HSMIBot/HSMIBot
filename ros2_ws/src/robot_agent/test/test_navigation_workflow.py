from robot_agent.adapters.navigation import (
    NavigationAdapter,
    NavigationResult,
)
from robot_agent.dispatcher import WorkflowDispatcher
from robot_agent.models import (
    StepRequest,
    StepStatus,
    WorkflowContext,
)
from robot_agent.registry import StepRegistry
from robot_agent.steps.navigate import NavigateStep


class FakeNavigationAdapter(NavigationAdapter):
    """Fake navigation backend used for workflow integration tests."""

    def __init__(self) -> None:
        self.last_call = None

    def move_to_point(
        self,
        x: float,
        y: float,
        yaw: float,
        frame_id: str = "map",
        timeout_seconds: float | None = None,
        max_speed: float | None = None,
    ) -> NavigationResult:
        self.last_call = {
            "x": x,
            "y": y,
            "yaw": yaw,
            "frame_id": frame_id,
        }

        return NavigationResult(
            success=True,
            message="Fake robot reached target",
            data={
                "backend": "fake",
                "goal_reached": True,
            },
        )


def test_navigation_workflow_end_to_end():
    payload = {
        "step_id": "step-nav-001",
        "type": "NAVIGATE",
        "action": "MOVE_TO_POINT",
        "params": {
            "x": 1.2,
            "y": 0.7,
            "yaw": 1.57,
        },
    }

    # 1. Backend JSON/dict -> StepRequest
    request = StepRequest.from_dict(payload)

    # 2. Create navigation backend
    navigation = FakeNavigationAdapter()

    # 3. Register NAVIGATE step
    registry = StepRegistry()
    registry.register(
        NavigateStep(navigation)
    )

    # 4. Create dispatcher
    dispatcher = WorkflowDispatcher(registry)

    # 5. Create workflow runtime context
    context = WorkflowContext(
        workflow_id="workflow-001"
    )

    # 6. Dispatch the request
    result = dispatcher.dispatch(
        request=request,
        context=context,
    )

    # 7. Verify final workflow result
    assert result.status == StepStatus.SUCCEEDED
    assert result.step_id == "step-nav-001"

    # 8. Verify NAVIGATE called the adapter correctly
    assert navigation.last_call == {
        "x": 1.2,
        "y": 0.7,
        "yaw": 1.57,
        "frame_id": "map",
    }

    # 9. Verify adapter output reached workflow output
    assert result.output["action"] == "MOVE_TO_POINT"
    assert result.output["navigation"]["backend"] == "fake"
    assert result.output["navigation"]["goal_reached"] is True

    # 10. Verify Dispatcher stored result in WorkflowContext
    assert context.get_result("step-nav-001") is result


def test_navigation_workflow_normalizes_type_and_action():
    payload = {
        "step_id": "step-nav-002",
        "type": "navigate",
        "action": "move_to_point",
        "params": {
            "x": 0,
            "y": 0,
            "yaw": 0,
        },
    }

    request = StepRequest.from_dict(payload)

    navigation = FakeNavigationAdapter()

    registry = StepRegistry()
    registry.register(
        NavigateStep(navigation)
    )

    dispatcher = WorkflowDispatcher(registry)

    context = WorkflowContext(
        workflow_id="workflow-002"
    )

    result = dispatcher.dispatch(
        request=request,
        context=context,
    )

    assert result.status == StepStatus.SUCCEEDED

    assert navigation.last_call == {
        "x": 0.0,
        "y": 0.0,
        "yaw": 0.0,
        "frame_id": "map",
    }
