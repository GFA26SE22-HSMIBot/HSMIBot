from robot_agent.adapters.navigation import (
    NavigationAdapter,
    NavigationResult,
)
from robot_agent.models import StepRequest, StepStatus, WorkflowContext
from robot_agent.steps.navigate import NavigateStep


class FakeNavigationAdapter(NavigationAdapter):

    def __init__(
        self,
        result: NavigationResult | None = None,
    ) -> None:
        self.result = result or NavigationResult(
            success=True,
            message="Goal reached",
        )
        self.last_call = None

    def move_to_point(
        self,
        x: float,
        y: float,
        yaw: float,
        frame_id: str = "map",
    ) -> NavigationResult:
        self.last_call = {
            "x": x,
            "y": y,
            "yaw": yaw,
            "frame_id": frame_id,
        }

        return self.result


def test_move_to_point_success():
    adapter = FakeNavigationAdapter()
    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-001",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": 1.2,
            "y": 0.7,
            "yaw": 1.57,
        },
    )

    context = WorkflowContext(
        workflow_id="workflow-001"
    )

    result = step.execute(request, context)

    assert result.status == StepStatus.SUCCEEDED

    assert adapter.last_call == {
        "x": 1.2,
        "y": 0.7,
        "yaw": 1.57,
        "frame_id": "map",
    }

    assert result.output["target"]["x"] == 1.2
    assert result.output["target"]["y"] == 0.7
    assert result.output["target"]["yaw"] == 1.57
    assert result.output["target"]["frame_id"] == "map"


def test_move_to_point_accepts_custom_frame():
    adapter = FakeNavigationAdapter()
    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-002",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": 0,
            "y": 0,
            "yaw": 0,
            "frame_id": "odom",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(workflow_id="workflow-001"),
    )

    assert result.status == StepStatus.SUCCEEDED
    assert adapter.last_call["frame_id"] == "odom"


def test_missing_parameter_returns_failure():
    adapter = FakeNavigationAdapter()
    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-003",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": 1.0,
            "y": 2.0,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(workflow_id="workflow-001"),
    )

    assert result.status == StepStatus.FAILED
    assert "yaw" in result.error
    assert adapter.last_call is None


def test_invalid_parameter_returns_failure():
    adapter = FakeNavigationAdapter()
    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-004",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": "invalid",
            "y": 2.0,
            "yaw": 0.0,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(workflow_id="workflow-001"),
    )

    assert result.status == StepStatus.FAILED
    assert "'x'" in result.error
    assert adapter.last_call is None


def test_navigation_backend_failure():
    adapter = FakeNavigationAdapter(
        NavigationResult(
            success=False,
            message="Goal rejected",
        )
    )

    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-005",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": 1.0,
            "y": 2.0,
            "yaw": 0.0,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(workflow_id="workflow-001"),
    )

    assert result.status == StepStatus.FAILED
    assert result.error == "Goal rejected"


def test_unknown_navigate_action_returns_failure():
    adapter = FakeNavigationAdapter()
    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-006",
        step_type="NAVIGATE",
        action="FLY_TO_POINT",
    )

    result = step.execute(
        request,
        WorkflowContext(workflow_id="workflow-001"),
    )

    assert result.status == StepStatus.FAILED
    assert "Unsupported NAVIGATE action" in result.error
    assert adapter.last_call is None


def test_navigation_canceled_returns_canceled_status():
    adapter = FakeNavigationAdapter(
        NavigationResult(
            success=False,
            canceled=True,
            message="Nav2 navigation canceled",
            data={
                "backend": "nav2",
                "status": 5,
            },
        )
    )

    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-canceled-001",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": 1.0,
            "y": 2.0,
            "yaw": 0.0,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(workflow_id="workflow-canceled-001"),
    )

    assert result.status == StepStatus.CANCELED
    assert result.error == "Nav2 navigation canceled"
    assert result.output["navigation"]["backend"] == "nav2"
    assert result.output["navigation"]["status"] == 5


def test_move_to_point_resolves_endpoint():
    from robot_agent.resolvers.endpoint import (
        EndpointPose,
        EndpointResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = EndpointResolver({
        "EP_LIVING_ROOM": EndpointPose(
            x=1.5,
            y=-0.8,
            yaw=1.57,
        ),
    })

    step = NavigateStep(
        adapter,
        endpoint_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-endpoint-001",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "endpoint_id": "EP_LIVING_ROOM",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-endpoint-001"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    assert adapter.last_call == {
        "x": 1.5,
        "y": -0.8,
        "yaw": 1.57,
        "frame_id": "map",
    }

    assert (
        result.output["target"]["endpoint_id"]
        == "EP_LIVING_ROOM"
    )


def test_unknown_endpoint_returns_failure():
    from robot_agent.resolvers.endpoint import EndpointResolver

    adapter = FakeNavigationAdapter()
    resolver = EndpointResolver({})

    step = NavigateStep(
        adapter,
        endpoint_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-endpoint-002",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "endpoint_id": "EP_UNKNOWN",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-endpoint-002"
        ),
    )

    assert result.status == StepStatus.FAILED
    assert "Unknown endpoint_id" in result.error
    assert adapter.last_call is None
