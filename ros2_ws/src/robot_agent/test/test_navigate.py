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
        self.calls = []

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

        if timeout_seconds is not None:
            self.last_call["timeout_seconds"] = timeout_seconds

        if max_speed is not None:
            self.last_call["max_speed"] = max_speed

        self.calls.append(
            dict(self.last_call)
        )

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


def test_patrol_zone_zigzag_success():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    zone_resolver = ZoneResolver({
        "TEST_ZONE_RECTANGLE": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=zone_resolver,
    )

    request = StepRequest(
        step_id="step-patrol-001",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_RECTANGLE",
            "path_pattern": "ZIGZAG",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-patrol-001"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    # Rectangle 4x3 m with spacing 0.75 m produces
    # 4 scan lines = 8 navigation waypoints.
    assert len(adapter.calls) == 8

    assert adapter.calls[0] == {
        "x": 0.30,
        "y": 0.375,
        "yaw": 0.0,
        "frame_id": "map",
    }

    assert adapter.calls[1]["x"] == 3.70
    assert adapter.calls[1]["y"] == 0.375
    assert adapter.calls[1]["frame_id"] == "map"

    assert result.output["action"] == "PATROL_ZONE"
    assert (
        result.output["zone_id"]
        == "TEST_ZONE_RECTANGLE"
    )
    assert result.output["path_pattern"] == "ZIGZAG"
    assert result.output["waypoint_count"] == 8
    assert result.output["completed_waypoints"] == 8
    assert result.output["spacing_m"] == 0.75
    assert result.output["boundary_margin_m"] == 0.30
    assert result.output["message"] == "Patrol zone completed"


class SequenceNavigationAdapter(NavigationAdapter):
    def __init__(self, results):
        self.results = list(results)
        self.calls = []

    def move_to_point(
        self,
        x: float,
        y: float,
        yaw: float,
        frame_id: str = "map",
        timeout_seconds: float | None = None,
        max_speed: float | None = None,
    ) -> NavigationResult:
        call = {
            "x": x,
            "y": y,
            "yaw": yaw,
            "frame_id": frame_id,
        }

        if timeout_seconds is not None:
            call["timeout_seconds"] = timeout_seconds

        if max_speed is not None:
            call["max_speed"] = max_speed

        self.calls.append(call)

        return self.results[len(self.calls) - 1]


def test_patrol_zone_stops_on_navigation_failure():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = SequenceNavigationAdapter([
        NavigationResult(
            success=True,
            message="Waypoint 1 reached",
        ),
        NavigationResult(
            success=True,
            message="Waypoint 2 reached",
        ),
        NavigationResult(
            success=False,
            message="Obstacle blocked path",
            data={
                "backend": "fake",
                "status": 6,
            },
        ),
    ])

    zone_resolver = ZoneResolver({
        "TEST_ZONE_RECTANGLE": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=zone_resolver,
    )

    request = StepRequest(
        step_id="step-patrol-failure-001",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_RECTANGLE",
            "path_pattern": "ZIGZAG",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-patrol-failure-001"
        ),
    )

    assert result.status == StepStatus.FAILED
    assert result.error == "Obstacle blocked path"

    # Patrol must stop immediately at waypoint index 2.
    assert len(adapter.calls) == 3
    assert result.output["completed_waypoints"] == 2
    assert result.output["failed_waypoint_index"] == 2

    assert result.output["navigation"] == {
        "backend": "fake",
        "status": 6,
    }


def test_patrol_zone_stops_on_navigation_cancel():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = SequenceNavigationAdapter([
        NavigationResult(
            success=True,
            message="Waypoint 1 reached",
        ),
        NavigationResult(
            success=False,
            canceled=True,
            message="Nav2 navigation canceled",
            data={
                "backend": "fake",
                "status": 5,
            },
        ),
    ])

    zone_resolver = ZoneResolver({
        "TEST_ZONE_RECTANGLE": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=zone_resolver,
    )

    request = StepRequest(
        step_id="step-patrol-cancel-001",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_RECTANGLE",
            "path_pattern": "ZIGZAG",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-patrol-cancel-001"
        ),
    )

    assert result.status == StepStatus.CANCELED
    assert result.error == "Nav2 navigation canceled"

    # Patrol must stop immediately at waypoint index 1.
    assert len(adapter.calls) == 2
    assert result.output["completed_waypoints"] == 1
    assert result.output["failed_waypoint_index"] == 1

    assert result.output["navigation"] == {
        "backend": "fake",
        "status": 5,
    }


def test_dock_resolves_endpoint_and_succeeds():
    from robot_agent.resolvers.endpoint import (
        EndpointPose,
        EndpointResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = EndpointResolver({
        "TEST_EP_DOCK_01": EndpointPose(
            x=-2.0,
            y=-1.5,
            yaw=3.14,
        ),
    })

    step = NavigateStep(
        adapter,
        endpoint_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-dock-001",
        step_type="NAVIGATE",
        action="DOCK",
        params={
            "dock_endpoint_id": "TEST_EP_DOCK_01",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-dock-001"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    assert adapter.last_call == {
        "x": -2.0,
        "y": -1.5,
        "yaw": 3.14,
        "frame_id": "map",
    }

    assert result.output["action"] == "DOCK"
    assert (
        result.output["target"]["dock_endpoint_id"]
        == "TEST_EP_DOCK_01"
    )


def test_dock_unknown_endpoint_returns_failure():
    from robot_agent.resolvers.endpoint import EndpointResolver

    adapter = FakeNavigationAdapter()
    resolver = EndpointResolver({})

    step = NavigateStep(
        adapter,
        endpoint_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-dock-002",
        step_type="NAVIGATE",
        action="DOCK",
        params={
            "dock_endpoint_id": "TEST_EP_DOCK_UNKNOWN",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-dock-002"
        ),
    )

    assert result.status == StepStatus.FAILED
    assert "Unknown endpoint_id" in result.error
    assert adapter.last_call is None


def test_dock_navigation_cancel_returns_canceled():
    from robot_agent.resolvers.endpoint import (
        EndpointPose,
        EndpointResolver,
    )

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

    resolver = EndpointResolver({
        "TEST_EP_DOCK_01": EndpointPose(
            x=-2.0,
            y=-1.5,
            yaw=3.14,
        ),
    })

    step = NavigateStep(
        adapter,
        endpoint_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-dock-003",
        step_type="NAVIGATE",
        action="DOCK",
        params={
            "dock_endpoint_id": "TEST_EP_DOCK_01",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-dock-003"
        ),
    )

    assert result.status == StepStatus.CANCELED
    assert result.error == "Nav2 navigation canceled"
    assert result.output["navigation"]["status"] == 5


def test_move_to_point_forwards_timeout_seconds():
    adapter = FakeNavigationAdapter()
    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-timeout-move-001",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": 1.0,
            "y": 2.0,
            "yaw": 0.5,
            "timeout_seconds": 20,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-timeout-move-001"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED
    assert adapter.last_call["timeout_seconds"] == 20
    assert result.output["timeout_seconds"] == 20


def test_dock_forwards_timeout_seconds():
    from robot_agent.resolvers.endpoint import (
        EndpointPose,
        EndpointResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = EndpointResolver({
        "TEST_EP_DOCK_TIMEOUT": EndpointPose(
            x=-2.0,
            y=-1.0,
            yaw=3.0,
        ),
    })

    step = NavigateStep(
        adapter,
        endpoint_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-timeout-dock-001",
        step_type="NAVIGATE",
        action="DOCK",
        params={
            "dock_endpoint_id": "TEST_EP_DOCK_TIMEOUT",
            "timeout_seconds": 15,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-timeout-dock-001"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED
    assert adapter.last_call["timeout_seconds"] == 15
    assert result.output["timeout_seconds"] == 15


def test_patrol_zone_uses_remaining_total_timeout(monkeypatch):
    import robot_agent.steps.navigate as navigate_module

    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    zone_resolver = ZoneResolver({
        "TEST_ZONE_TIMEOUT": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    # One call establishes patrol_started_at.
    # Then one monotonic() call is made before each of 8 waypoints.
    monotonic_values = iter([
        100.0,
        101.0,
        102.0,
        103.0,
        104.0,
        105.0,
        106.0,
        107.0,
        108.0,
    ])

    monkeypatch.setattr(
        navigate_module.time,
        "monotonic",
        lambda: next(monotonic_values),
    )

    step = NavigateStep(
        adapter,
        zone_resolver=zone_resolver,
    )

    request = StepRequest(
        step_id="step-timeout-patrol-001",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_TIMEOUT",
            "path_pattern": "ZIGZAG",
            "timeout_seconds": 10,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-timeout-patrol-001"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED
    assert len(adapter.calls) == 8

    assert adapter.calls[0]["timeout_seconds"] == 9.0
    assert adapter.calls[1]["timeout_seconds"] == 8.0
    assert adapter.calls[-1]["timeout_seconds"] == 2.0

    assert result.output["timeout_seconds"] == 10
    assert result.output["completed_waypoints"] == 8


def test_move_to_point_rejects_invalid_timeout_seconds():
    invalid_values = [
        0,
        -1,
        1.5,
        True,
        "10",
    ]

    for value in invalid_values:
        adapter = FakeNavigationAdapter()
        step = NavigateStep(adapter)

        request = StepRequest(
            step_id=f"step-invalid-timeout-{value}",
            step_type="NAVIGATE",
            action="MOVE_TO_POINT",
            params={
                "x": 1.0,
                "y": 2.0,
                "yaw": 0.0,
                "timeout_seconds": value,
            },
        )

        result = step.execute(
            request,
            WorkflowContext(
                workflow_id="workflow-invalid-timeout"
            ),
        )

        assert result.status == StepStatus.FAILED
        assert adapter.last_call is None
        assert "timeout_seconds" in result.error


def test_dock_rejects_invalid_timeout_seconds():
    from robot_agent.resolvers.endpoint import (
        EndpointPose,
        EndpointResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = EndpointResolver({
        "TEST_EP_INVALID_TIMEOUT": EndpointPose(
            x=0.0,
            y=0.0,
            yaw=0.0,
        ),
    })

    step = NavigateStep(
        adapter,
        endpoint_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-dock-invalid-timeout",
        step_type="NAVIGATE",
        action="DOCK",
        params={
            "dock_endpoint_id": "TEST_EP_INVALID_TIMEOUT",
            "timeout_seconds": 0,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-dock-invalid-timeout"
        ),
    )

    assert result.status == StepStatus.FAILED
    assert adapter.last_call is None
    assert "timeout_seconds" in result.error


def test_move_to_point_forwards_max_speed():
    adapter = FakeNavigationAdapter()
    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-max-speed-move-001",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": 1.0,
            "y": 2.0,
            "yaw": 0.0,
            "max_speed": 0.10,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-max-speed-move"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED
    assert adapter.last_call["max_speed"] == 0.10
    assert result.output["max_speed"] == 0.10


def test_dock_forwards_max_speed():
    from robot_agent.resolvers.endpoint import (
        EndpointPose,
        EndpointResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = EndpointResolver({
        "TEST_EP_MAX_SPEED_DOCK": EndpointPose(
            x=-2.0,
            y=-1.0,
            yaw=3.0,
        ),
    })

    step = NavigateStep(
        adapter,
        endpoint_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-max-speed-dock-001",
        step_type="NAVIGATE",
        action="DOCK",
        params={
            "dock_endpoint_id": "TEST_EP_MAX_SPEED_DOCK",
            "max_speed": 0.08,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-max-speed-dock"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED
    assert adapter.last_call["max_speed"] == 0.08
    assert result.output["max_speed"] == 0.08


def test_patrol_zone_forwards_same_max_speed_to_all_waypoints():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = ZoneResolver({
        "TEST_ZONE_MAX_SPEED": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-max-speed-patrol-001",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_MAX_SPEED",
            "path_pattern": "ZIGZAG",
            "max_speed": 0.15,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-max-speed-patrol"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED
    assert len(adapter.calls) > 0

    for call in adapter.calls:
        assert call["max_speed"] == 0.15

    assert result.output["max_speed"] == 0.15
    assert (
        result.output["completed_waypoints"]
        == len(adapter.calls)
    )


def test_move_to_point_accepts_max_speed_ceiling():
    adapter = FakeNavigationAdapter()
    step = NavigateStep(adapter)

    request = StepRequest(
        step_id="step-max-speed-ceiling",
        step_type="NAVIGATE",
        action="MOVE_TO_POINT",
        params={
            "x": 1.0,
            "y": 2.0,
            "yaw": 0.0,
            "max_speed": 0.20,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-max-speed-ceiling"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED
    assert adapter.last_call["max_speed"] == 0.20
    assert result.output["max_speed"] == 0.20


def test_move_to_point_rejects_invalid_max_speed():
    invalid_values = [
        0,
        -0.1,
        0.200001,
        True,
        "0.1",
        float("nan"),
        float("inf"),
    ]

    for index, value in enumerate(invalid_values):
        adapter = FakeNavigationAdapter()
        step = NavigateStep(adapter)

        request = StepRequest(
            step_id=f"step-invalid-max-speed-{index}",
            step_type="NAVIGATE",
            action="MOVE_TO_POINT",
            params={
                "x": 1.0,
                "y": 2.0,
                "yaw": 0.0,
                "max_speed": value,
            },
        )

        result = step.execute(
            request,
            WorkflowContext(
                workflow_id="workflow-invalid-max-speed"
            ),
        )

        assert result.status == StepStatus.FAILED
        assert adapter.last_call is None
        assert "max_speed" in result.error


def test_patrol_zone_defaults_to_full_coverage():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = ZoneResolver({
        "TEST_ZONE_COVERAGE_FULL": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-coverage-full",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_COVERAGE_FULL",
            "path_pattern": "ZIGZAG",
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-coverage-full"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    assert result.output["coverage_required"] == 100.0
    assert result.output["full_waypoint_count"] == 8
    assert result.output["waypoint_count"] == 8
    assert result.output["completed_waypoints"] == 8

    assert len(adapter.calls) == 8


def test_patrol_zone_supports_half_coverage():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = ZoneResolver({
        "TEST_ZONE_COVERAGE_HALF": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-coverage-half",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_COVERAGE_HALF",
            "path_pattern": "ZIGZAG",
            "coverage_required": 50,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-coverage-half"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    assert result.output["coverage_required"] == 50.0
    assert result.output["full_waypoint_count"] == 8
    assert result.output["waypoint_count"] == 4
    assert result.output["completed_waypoints"] == 4

    assert len(adapter.calls) == 4


def test_patrol_zone_zero_coverage_does_not_navigate():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = ZoneResolver({
        "TEST_ZONE_COVERAGE_ZERO": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-coverage-zero",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_COVERAGE_ZERO",
            "path_pattern": "ZIGZAG",
            "coverage_required": 0,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-coverage-zero"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    assert result.output["coverage_required"] == 0.0
    assert result.output["full_waypoint_count"] == 8
    assert result.output["waypoint_count"] == 0
    assert result.output["completed_waypoints"] == 0

    assert adapter.calls == []


def test_patrol_zone_rejects_invalid_coverage_required():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    invalid_values = [
        -1,
        101,
        True,
        "50",
        float("nan"),
        float("inf"),
    ]

    resolver = ZoneResolver({
        "TEST_ZONE_COVERAGE_INVALID": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    for index, value in enumerate(invalid_values):
        adapter = FakeNavigationAdapter()

        step = NavigateStep(
            adapter,
            zone_resolver=resolver,
        )

        request = StepRequest(
            step_id=f"step-coverage-invalid-{index}",
            step_type="NAVIGATE",
            action="PATROL_ZONE",
            params={
                "zone_id": "TEST_ZONE_COVERAGE_INVALID",
                "path_pattern": "ZIGZAG",
                "coverage_required": value,
            },
        )

        result = step.execute(
            request,
            WorkflowContext(
                workflow_id="workflow-coverage-invalid"
            ),
        )

        assert result.status == StepStatus.FAILED
        assert "coverage_required" in result.error
        assert adapter.calls == []


def test_patrol_zone_wall_following_full_coverage():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = ZoneResolver({
        "TEST_ZONE_WALL_FULL": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-wall-full",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_WALL_FULL",
            "path_pattern": "WALL_FOLLOWING",
            "coverage_required": 100,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-wall-full"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    assert result.output["path_pattern"] == "WALL_FOLLOWING"
    assert result.output["coverage_required"] == 100.0

    # Four inset polygon vertices + repeated first point.
    assert result.output["full_waypoint_count"] == 5
    assert result.output["waypoint_count"] == 5
    assert result.output["completed_waypoints"] == 5

    # spacing_m belongs only to ZIGZAG.
    assert "spacing_m" not in result.output

    assert len(adapter.calls) == 5


def test_patrol_zone_wall_following_half_coverage():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = ZoneResolver({
        "TEST_ZONE_WALL_HALF": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-wall-half",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_WALL_HALF",
            "path_pattern": "WALL_FOLLOWING",
            "coverage_required": 50,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-wall-half"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    assert result.output["coverage_required"] == 50.0
    assert result.output["full_waypoint_count"] == 5

    # Inset perimeter is 11.6 m.
    # 50% = 5.8 m = first 3.4 m edge + second 2.4 m edge.
    assert result.output["waypoint_count"] == 3
    assert result.output["completed_waypoints"] == 3

    assert len(adapter.calls) == 3


def test_patrol_zone_wall_following_zero_coverage_does_not_navigate():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = ZoneResolver({
        "TEST_ZONE_WALL_ZERO": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-wall-zero",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_WALL_ZERO",
            "path_pattern": "WALL_FOLLOWING",
            "coverage_required": 0,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-wall-zero"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    assert result.output["coverage_required"] == 0.0
    assert result.output["full_waypoint_count"] == 5
    assert result.output["waypoint_count"] == 0
    assert result.output["completed_waypoints"] == 0

    assert adapter.calls == []


def test_patrol_zone_wall_following_forwards_runtime_options():
    from robot_agent.resolvers.zone import (
        PatrolZone,
        ZonePoint,
        ZoneResolver,
    )

    adapter = FakeNavigationAdapter()

    resolver = ZoneResolver({
        "TEST_ZONE_WALL_OPTIONS": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=4.0, y=0.0),
                ZonePoint(x=4.0, y=3.0),
                ZonePoint(x=0.0, y=3.0),
            ),
        ),
    })

    step = NavigateStep(
        adapter,
        zone_resolver=resolver,
    )

    request = StepRequest(
        step_id="step-wall-options",
        step_type="NAVIGATE",
        action="PATROL_ZONE",
        params={
            "zone_id": "TEST_ZONE_WALL_OPTIONS",
            "path_pattern": "WALL_FOLLOWING",
            "coverage_required": 50,
            "max_speed": 0.10,
            "timeout_seconds": 60,
        },
    )

    result = step.execute(
        request,
        WorkflowContext(
            workflow_id="workflow-wall-options"
        ),
    )

    assert result.status == StepStatus.SUCCEEDED

    assert result.output["max_speed"] == 0.10
    assert result.output["timeout_seconds"] == 60

    assert len(adapter.calls) == 3

    for call in adapter.calls:
        assert call["max_speed"] == 0.10

        # PATROL timeout is a total deadline, so each waypoint
        # receives only the remaining time.
        assert 0 < call["timeout_seconds"] <= 60
