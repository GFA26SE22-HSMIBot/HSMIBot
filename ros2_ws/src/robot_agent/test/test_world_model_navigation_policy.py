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
from robot_agent.world_model import EndpointModel
from robot_agent.world_model import MapModel
from robot_agent.world_model import WorldModelStore
from robot_agent.world_model import WorldPoint
from robot_agent.world_model import ZoneManager
from robot_agent.world_model import ZoneModel


class FakeNavigationAdapter(NavigationAdapter):
    """Capture navigation calls for policy tests."""

    def __init__(self):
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
        """Record one navigation request."""
        call = {
            "x": x,
            "y": y,
            "yaw": yaw,
            "frame_id": frame_id,
        }

        if timeout_seconds is not None:
            call["timeout_seconds"] = (
                timeout_seconds
            )

        if max_speed is not None:
            call["max_speed"] = max_speed

        self.calls.append(call)

        return NavigationResult(
            success=True,
            message="Fake goal reached",
        )


def make_store(
    *,
    restricted=False,
    allowed_robot=True,
    speed_limit=None,
    endpoint_id="EP_A",
):
    """Create one simple semantic map."""
    map_model = MapModel(
        map_id="map_test",
        map_name="Test Map",
        map_version="1",
        frame_id="map",
    )

    zone = ZoneModel(
        zone_id="ZONE_A",
        map_id="map_test",
        zone_name="Zone A",
        zone_type="ROOM",
        boundary=(
            WorldPoint(0.0, 0.0),
            WorldPoint(4.0, 0.0),
            WorldPoint(4.0, 4.0),
            WorldPoint(0.0, 4.0),
        ),
        restricted=restricted,
        speed_limit=speed_limit,
        allowed_robot=allowed_robot,
    )

    endpoint = EndpointModel(
        endpoint_id=endpoint_id,
        map_id="map_test",
        endpoint_name="Point A",
        endpoint_type="NAVIGATION",
        position_x=1.0,
        position_y=1.0,
        orientation=1.25,
        tolerance=0.2,
    )

    return WorldModelStore(
        map_model=map_model,
        zones=[zone],
        endpoints=[endpoint],
        endpoint_groups=[],
    )


def make_step(**store_kwargs):
    """Create NavigateStep with semantic policy enabled."""
    navigation = FakeNavigationAdapter()
    store = make_store(**store_kwargs)

    step = NavigateStep(
        navigation,
        world_model_store=store,
        zone_manager=ZoneManager(store),
    )

    return step, navigation


def execute_move(
    step,
    params,
):
    """Execute one semantic MOVE_TO_POINT request."""
    return step.execute(
        StepRequest(
            step_id="step-test",
            step_type="NAVIGATE",
            action="MOVE_TO_POINT",
            params=params,
        ),
        WorkflowContext(
            workflow_id="workflow-test"
        ),
    )


def test_world_model_resolves_endpoint():
    step, navigation = make_step()

    result = execute_move(
        step,
        {
            "endpoint_id": "EP_A",
        },
    )

    assert result.status == StepStatus.SUCCEEDED

    assert navigation.calls == [{
        "x": 1.0,
        "y": 1.0,
        "yaw": 1.25,
        "frame_id": "map",
    }]

    assert (
        result.output["target"]["zone_id"]
        == "ZONE_A"
    )


def test_world_model_accepts_numeric_endpoint_id():
    step, navigation = make_step(
        endpoint_id=25
    )

    result = execute_move(
        step,
        {
            "endpoint_id": 25,
        },
    )

    assert result.status == StepStatus.SUCCEEDED
    assert len(navigation.calls) == 1


def test_restricted_target_zone_is_rejected():
    step, navigation = make_step(
        restricted=True
    )

    result = execute_move(
        step,
        {
            "endpoint_id": "EP_A",
        },
    )

    assert result.status == StepStatus.FAILED
    assert "restricted" in result.error.lower()
    assert navigation.calls == []


def test_disallowed_target_zone_is_rejected():
    step, navigation = make_step(
        allowed_robot=False
    )

    result = execute_move(
        step,
        {
            "endpoint_id": "EP_A",
        },
    )

    assert result.status == StepStatus.FAILED
    assert "allow robot access" in result.error
    assert navigation.calls == []


def test_zone_speed_limit_reduces_requested_speed():
    step, navigation = make_step(
        speed_limit=0.12
    )

    result = execute_move(
        step,
        {
            "endpoint_id": "EP_A",
            "max_speed": 0.18,
        },
    )

    assert result.status == StepStatus.SUCCEEDED
    assert navigation.calls[0]["max_speed"] == 0.12

    assert result.output[
        "requested_max_speed"
    ] == 0.18

    assert result.output[
        "zone_speed_limit"
    ] == 0.12

    assert result.output["max_speed"] == 0.12


def test_request_speed_can_be_lower_than_zone_limit():
    step, navigation = make_step(
        speed_limit=0.15
    )

    result = execute_move(
        step,
        {
            "endpoint_id": "EP_A",
            "max_speed": 0.10,
        },
    )

    assert result.status == StepStatus.SUCCEEDED
    assert navigation.calls[0]["max_speed"] == 0.10


def test_zero_zone_speed_limit_is_rejected():
    step, navigation = make_step(
        speed_limit=0.0
    )

    result = execute_move(
        step,
        {
            "endpoint_id": "EP_A",
        },
    )

    assert result.status == StepStatus.FAILED
    assert "speed_limit" in result.error
    assert navigation.calls == []


def test_direct_map_target_uses_zone_policy():
    step, navigation = make_step(
        restricted=True
    )

    result = execute_move(
        step,
        {
            "x": 1.0,
            "y": 1.0,
            "yaw": 0.0,
        },
    )

    assert result.status == StepStatus.FAILED
    assert "restricted" in result.error.lower()
    assert navigation.calls == []
