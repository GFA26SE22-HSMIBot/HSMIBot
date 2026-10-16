from robot_agent.adapters.navigation import (
    NavigationAdapter,
    NavigationResult,
)
from robot_agent.models import (
    StepRequest,
    StepStatus,
    WorkflowContext,
)
from robot_agent.steps.navigate import NavigateStep
from robot_agent.world_model import (
    EndpointGroupMember,
    EndpointGroupModel,
    EndpointModel,
    MapModel,
    WorldModelStore,
    ZoneManager,
)


class FakeNavigationAdapter(NavigationAdapter):
    """Return queued results and capture calls."""

    def __init__(self, results=None):
        self.results = list(results or [])
        self.calls = []

    def move_to_point(
        self,
        x,
        y,
        yaw,
        frame_id="map",
        timeout_seconds=None,
        max_speed=None,
    ):
        """Record one call and return next result."""
        self.calls.append({
            "x": x,
            "y": y,
            "yaw": yaw,
            "frame_id": frame_id,
        })

        if self.results:
            return self.results.pop(0)

        return NavigationResult(
            success=True,
            message="Reached endpoint",
        )


def make_store(
    group_type="PATROL",
):
    """Create three ordered patrol endpoints."""
    map_model = MapModel(
        map_id="map_test",
        map_name="Test Map",
        map_version="1",
        frame_id="map",
    )

    endpoints = [
        EndpointModel(
            endpoint_id="EP_1",
            map_id="map_test",
            endpoint_name="Endpoint 1",
            endpoint_type="NAVIGATION",
            position_x=1.0,
            position_y=0.0,
            orientation=0.1,
            tolerance=0.2,
        ),
        EndpointModel(
            endpoint_id="EP_2",
            map_id="map_test",
            endpoint_name="Endpoint 2",
            endpoint_type="NAVIGATION",
            position_x=2.0,
            position_y=0.0,
            orientation=0.2,
            tolerance=0.2,
        ),
        EndpointModel(
            endpoint_id="EP_3",
            map_id="map_test",
            endpoint_name="Endpoint 3",
            endpoint_type="NAVIGATION",
            position_x=3.0,
            position_y=0.0,
            orientation=0.3,
            tolerance=0.2,
        ),
    ]

    group = EndpointGroupModel(
        endpoint_group_id="GROUP_A",
        map_id="map_test",
        group_name="Test Patrol",
        group_type=group_type,
        members=(
            EndpointGroupMember(
                endpoint_id="EP_2",
                sequence_no=2,
                required=False,
            ),
            EndpointGroupMember(
                endpoint_id="EP_3",
                sequence_no=3,
                required=True,
            ),
            EndpointGroupMember(
                endpoint_id="EP_1",
                sequence_no=1,
                required=True,
            ),
        ),
    )

    return WorldModelStore(
        map_model=map_model,
        zones=[],
        endpoints=endpoints,
        endpoint_groups=[group],
    )


def make_step(results=None, group_type="PATROL"):
    """Create semantic group patrol step."""
    navigation = FakeNavigationAdapter(
        results=results
    )
    store = make_store(
        group_type=group_type
    )

    step = NavigateStep(
        navigation,
        world_model_store=store,
        zone_manager=ZoneManager(store),
    )

    return step, navigation


def execute_group(step):
    """Execute GROUP_A patrol."""
    return step.execute(
        StepRequest(
            step_id="step-group",
            step_type="NAVIGATE",
            action="PATROL_ENDPOINT_GROUP",
            params={
                "endpoint_group_id": (
                    "GROUP_A"
                ),
            },
        ),
        WorkflowContext(
            workflow_id="workflow-test"
        ),
    )


def test_group_patrol_uses_sequence_order():
    step, navigation = make_step()

    result = execute_group(step)

    assert result.status == StepStatus.SUCCEEDED

    assert [
        call["x"]
        for call in navigation.calls
    ] == [
        1.0,
        2.0,
        3.0,
    ]

    assert (
        result.output["completed_endpoints"]
        == 3
    )


def test_required_failure_stops_group():
    step, navigation = make_step(
        results=[
            NavigationResult(
                success=False,
                message="Required failed",
            ),
        ]
    )

    result = execute_group(step)

    assert result.status == StepStatus.FAILED
    assert len(navigation.calls) == 1
    assert result.output[
        "failed_endpoint_id"
    ] == "EP_1"


def test_optional_failure_continues():
    step, navigation = make_step(
        results=[
            NavigationResult(
                success=True,
            ),
            NavigationResult(
                success=False,
                message="Optional failed",
            ),
            NavigationResult(
                success=True,
            ),
        ]
    )

    result = execute_group(step)

    assert result.status == StepStatus.SUCCEEDED
    assert len(navigation.calls) == 3

    assert (
        result.output[
            "optional_failure_count"
        ]
        == 1
    )

    assert (
        result.output["completed_endpoints"]
        == 2
    )


def test_cancel_stops_even_optional_member():
    step, navigation = make_step(
        results=[
            NavigationResult(
                success=True,
            ),
            NavigationResult(
                success=False,
                canceled=True,
                message="Canceled",
            ),
        ]
    )

    result = execute_group(step)

    assert result.status == StepStatus.CANCELED
    assert len(navigation.calls) == 2
    assert result.output[
        "failed_endpoint_id"
    ] == "EP_2"


def test_non_patrol_group_is_rejected():
    step, navigation = make_step(
        group_type="ROUTE"
    )

    result = execute_group(step)

    assert result.status == StepStatus.FAILED
    assert "not a PATROL group" in result.error
    assert navigation.calls == []
