from __future__ import annotations

import math
import time
from typing import Any, Dict

from robot_agent.adapters.navigation import NavigationAdapter
from robot_agent.models import StepRequest, StepResult, WorkflowContext
from robot_agent.planners.wall_following import (
    generate_wall_following_path,
    limit_wall_following_path_by_coverage,
)
from robot_agent.planners.zigzag import (
    generate_zigzag_path,
    limit_zigzag_path_by_coverage,
)
from robot_agent.resolvers.endpoint import EndpointResolver
from robot_agent.resolvers.zone import ZoneResolver
from robot_agent.steps.base import BaseStep


class NavigateStep(BaseStep):
    """Workflow step responsible for robot navigation actions."""

    MOVE_TO_POINT = "MOVE_TO_POINT"
    PATROL_ZONE = "PATROL_ZONE"
    DOCK = "DOCK"

    # Internal prototype planner settings.
    # These are not part of the workflow contract.
    PATROL_SPACING_M = 0.75
    PATROL_BOUNDARY_MARGIN_M = 0.30

    # Project safety ceiling. This matches the current
    # DWB FollowPath.max_speed_xy configuration.
    MAX_TRANSLATIONAL_SPEED_MPS = 0.20

    def __init__(
        self,
        navigation: NavigationAdapter,
        endpoint_resolver: EndpointResolver | None = None,
        zone_resolver: ZoneResolver | None = None,
    ) -> None:
        self._navigation = navigation
        self._endpoint_resolver = endpoint_resolver
        self._zone_resolver = zone_resolver

    @property
    def step_type(self) -> str:
        return "NAVIGATE"

    def execute(
        self,
        request: StepRequest,
        context: WorkflowContext,
    ) -> StepResult:
        action = request.action.strip().upper()

        if action == self.MOVE_TO_POINT:
            return self._move_to_point(request)

        if action == self.PATROL_ZONE:
            return self._patrol_zone(request)

        if action == self.DOCK:
            return self._dock(request)

        return StepResult.failure(
            step_id=request.step_id,
            error=f"Unsupported NAVIGATE action '{request.action}'",
        )

    def _dock(self, request: StepRequest) -> StepResult:
        try:
            dock_endpoint_id = self._dock_endpoint_id(
                request.params
            )

            if self._endpoint_resolver is None:
                raise ValueError(
                    "Endpoint resolver is not configured"
                )

            pose = self._endpoint_resolver.resolve(
                dock_endpoint_id
            )

            timeout_seconds = self._timeout_seconds(
                request.params
            )
            max_speed = self._max_speed(
                request.params
            )

        except (ValueError, TypeError) as exc:
            return StepResult.failure(
                step_id=request.step_id,
                error=str(exc),
            )

        navigation_result = self._move_with_options(
            x=float(pose.x),
            y=float(pose.y),
            yaw=float(pose.yaw),
            frame_id=pose.frame_id,
            timeout_seconds=timeout_seconds,
            max_speed=max_speed,
        )

        output = {
            "action": self.DOCK,
            "target": {
                "dock_endpoint_id": dock_endpoint_id,
                "x": float(pose.x),
                "y": float(pose.y),
                "yaw": float(pose.yaw),
                "frame_id": pose.frame_id,
            },
            "navigation": navigation_result.data,
        }

        if timeout_seconds is not None:
            output["timeout_seconds"] = timeout_seconds

        if max_speed is not None:
            output["max_speed"] = max_speed

        if navigation_result.success:
            if navigation_result.message:
                output["message"] = navigation_result.message

            return StepResult.success(
                step_id=request.step_id,
                output=output,
            )

        if navigation_result.canceled:
            return StepResult.canceled(
                step_id=request.step_id,
                error=navigation_result.message,
                output=output,
            )

        return StepResult.failure(
            step_id=request.step_id,
            error=(
                navigation_result.message
                or "Dock navigation failed"
            ),
            output=output,
        )

    def _patrol_zone(self, request: StepRequest) -> StepResult:
        try:
            zone_id = self._zone_id(request.params)
            path_pattern = self._path_pattern(request.params)
            coverage_required = self._coverage_required(
                request.params
            )

            if self._zone_resolver is None:
                raise ValueError(
                    "Zone resolver is not configured"
                )

            if path_pattern not in (
                "ZIGZAG",
                "WALL_FOLLOWING",
            ):
                raise ValueError(
                    f"Unsupported PATROL_ZONE path_pattern "
                    f"'{path_pattern}'"
                )

            zone = self._zone_resolver.resolve(
                zone_id
            )

            if path_pattern == "ZIGZAG":
                full_waypoints = generate_zigzag_path(
                    zone,
                    spacing=self.PATROL_SPACING_M,
                    boundary_margin=self.PATROL_BOUNDARY_MARGIN_M,
                )

                waypoints = limit_zigzag_path_by_coverage(
                    full_waypoints,
                    coverage_required=coverage_required,
                )

            else:
                full_waypoints = generate_wall_following_path(
                    zone,
                    boundary_margin=self.PATROL_BOUNDARY_MARGIN_M,
                )

                waypoints = limit_wall_following_path_by_coverage(
                    full_waypoints,
                    coverage_required=coverage_required,
                )

            timeout_seconds = self._timeout_seconds(
                request.params
            )
            max_speed = self._max_speed(
                request.params
            )

        except (ValueError, TypeError) as exc:
            return StepResult.failure(
                step_id=request.step_id,
                error=str(exc),
            )

        completed_waypoints = 0
        patrol_started_at = time.monotonic()

        output = {
            "action": self.PATROL_ZONE,
            "zone_id": zone_id,
            "path_pattern": path_pattern,
            "frame_id": zone.frame_id,
            "waypoint_count": len(waypoints),
            "full_waypoint_count": len(full_waypoints),
            "completed_waypoints": 0,
            "coverage_required": coverage_required,
            "boundary_margin_m": self.PATROL_BOUNDARY_MARGIN_M,
        }

        if path_pattern == "ZIGZAG":
            output["spacing_m"] = self.PATROL_SPACING_M

        if timeout_seconds is not None:
            output["timeout_seconds"] = timeout_seconds

        if max_speed is not None:
            output["max_speed"] = max_speed

        for index, waypoint in enumerate(waypoints):
            yaw = self._waypoint_yaw(
                waypoints,
                index,
            )

            remaining_timeout = None

            if timeout_seconds is not None:
                elapsed = time.monotonic() - patrol_started_at
                remaining_timeout = timeout_seconds - elapsed

                if remaining_timeout <= 0:
                    output["failed_waypoint_index"] = index

                    return StepResult.failure(
                        step_id=request.step_id,
                        error=(
                            "PATROL_ZONE timed out after "
                            f"{timeout_seconds} seconds"
                        ),
                        output=output,
                    )

            navigation_result = self._move_with_options(
                x=float(waypoint.x),
                y=float(waypoint.y),
                yaw=yaw,
                frame_id=zone.frame_id,
                timeout_seconds=remaining_timeout,
                max_speed=max_speed,
            )

            if navigation_result.success:
                completed_waypoints += 1
                output["completed_waypoints"] = completed_waypoints
                continue

            output["failed_waypoint_index"] = index
            output["navigation"] = navigation_result.data

            if navigation_result.canceled:
                return StepResult.canceled(
                    step_id=request.step_id,
                    error=(
                        navigation_result.message
                        or "Patrol canceled"
                    ),
                    output=output,
                )

            return StepResult.failure(
                step_id=request.step_id,
                error=(
                    navigation_result.message
                    or f"Patrol failed at waypoint {index}"
                ),
                output=output,
            )

        output["message"] = "Patrol zone completed"

        return StepResult.success(
            step_id=request.step_id,
            output=output,
        )

    def _move_to_point(self, request: StepRequest) -> StepResult:
        endpoint_id = None

        try:
            if "endpoint_id" in request.params:
                endpoint_id = self._endpoint_id(request.params)

                if self._endpoint_resolver is None:
                    raise ValueError(
                        "Endpoint resolver is not configured"
                    )

                pose = self._endpoint_resolver.resolve(
                    endpoint_id
                )

                x = float(pose.x)
                y = float(pose.y)
                yaw = float(pose.yaw)
                frame_id = pose.frame_id
            else:
                # Legacy coordinate input kept temporarily while
                # workflow callers migrate to endpoint_id.
                x = self._required_number(request.params, "x")
                y = self._required_number(request.params, "y")
                yaw = self._required_number(request.params, "yaw")
                frame_id = self._frame_id(request.params)

            timeout_seconds = self._timeout_seconds(
                request.params
            )
            max_speed = self._max_speed(
                request.params
            )

        except (ValueError, TypeError) as exc:
            return StepResult.failure(
                step_id=request.step_id,
                error=str(exc),
            )

        target = {
            "x": x,
            "y": y,
            "yaw": yaw,
            "frame_id": frame_id,
        }

        if endpoint_id is not None:
            target["endpoint_id"] = endpoint_id

        navigation_result = self._move_with_options(
            x=x,
            y=y,
            yaw=yaw,
            frame_id=frame_id,
            timeout_seconds=timeout_seconds,
            max_speed=max_speed,
        )

        output = {
            "action": self.MOVE_TO_POINT,
            "target": target,
            "navigation": navigation_result.data,
        }

        if timeout_seconds is not None:
            output["timeout_seconds"] = timeout_seconds

        if max_speed is not None:
            output["max_speed"] = max_speed

        if navigation_result.success:
            if navigation_result.message:
                output["message"] = navigation_result.message

            return StepResult.success(
                step_id=request.step_id,
                output=output,
            )

        if navigation_result.canceled:
            if navigation_result.message:
                output["message"] = navigation_result.message

            return StepResult.canceled(
                step_id=request.step_id,
                error=navigation_result.message,
                output=output,
            )

        return StepResult.failure(
            step_id=request.step_id,
            error=navigation_result.message or "Navigation failed",
            output=output,
        )

    def _move_with_options(
        self,
        x: float,
        y: float,
        yaw: float,
        frame_id: str,
        timeout_seconds: float | None,
        max_speed: float | None,
    ):
        options = {}

        if timeout_seconds is not None:
            options["timeout_seconds"] = timeout_seconds

        if max_speed is not None:
            options["max_speed"] = max_speed

        return self._navigation.move_to_point(
            x=x,
            y=y,
            yaw=yaw,
            frame_id=frame_id,
            **options,
        )

    @classmethod
    def _max_speed(
        cls,
        params: Dict[str, Any],
    ) -> float | None:
        if "max_speed" not in params:
            return None

        value = params["max_speed"]

        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
        ):
            raise ValueError(
                "NAVIGATE parameter 'max_speed' must be a number"
            )

        value = float(value)

        if not math.isfinite(value):
            raise ValueError(
                "NAVIGATE parameter 'max_speed' must be finite"
            )

        if value <= 0:
            raise ValueError(
                "NAVIGATE parameter 'max_speed' "
                "must be greater than 0"
            )

        if value > cls.MAX_TRANSLATIONAL_SPEED_MPS:
            raise ValueError(
                "NAVIGATE parameter 'max_speed' must not exceed "
                f"{cls.MAX_TRANSLATIONAL_SPEED_MPS:g} m/s"
            )

        return value

    @staticmethod
    def _timeout_seconds(
        params: Dict[str, Any],
    ) -> int | None:
        if "timeout_seconds" not in params:
            return None

        value = params["timeout_seconds"]

        if (
            isinstance(value, bool)
            or not isinstance(value, int)
            or value <= 0
        ):
            raise ValueError(
                "NAVIGATE parameter 'timeout_seconds' "
                "must be an integer greater than 0"
            )

        return value

    @staticmethod
    def _dock_endpoint_id(params: Dict[str, Any]) -> str:
        dock_endpoint_id = params.get(
            "dock_endpoint_id"
        )

        if (
            not isinstance(dock_endpoint_id, str)
            or not dock_endpoint_id.strip()
        ):
            raise ValueError(
                "NAVIGATE parameter 'dock_endpoint_id' "
                "must be a non-empty string"
            )

        return dock_endpoint_id.strip()

    @staticmethod
    def _zone_id(params: Dict[str, Any]) -> str:
        zone_id = params.get("zone_id")

        if (
            not isinstance(zone_id, str)
            or not zone_id.strip()
        ):
            raise ValueError(
                "NAVIGATE parameter 'zone_id' "
                "must be a non-empty string"
            )

        return zone_id.strip()

    @staticmethod
    def _coverage_required(
        params: Dict[str, Any],
    ) -> float:
        value = params.get(
            "coverage_required",
            100,
        )

        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
        ):
            raise ValueError(
                "NAVIGATE parameter 'coverage_required' "
                "must be a number"
            )

        value = float(value)

        if not math.isfinite(value):
            raise ValueError(
                "NAVIGATE parameter 'coverage_required' "
                "must be finite"
            )

        if not 0.0 <= value <= 100.0:
            raise ValueError(
                "NAVIGATE parameter 'coverage_required' "
                "must be between 0 and 100"
            )

        return value

    @staticmethod
    def _path_pattern(params: Dict[str, Any]) -> str:
        path_pattern = params.get(
            "path_pattern",
            "ZIGZAG",
        )

        if (
            not isinstance(path_pattern, str)
            or not path_pattern.strip()
        ):
            raise ValueError(
                "NAVIGATE parameter 'path_pattern' "
                "must be a non-empty string"
            )

        return path_pattern.strip().upper()

    @staticmethod
    def _waypoint_yaw(
        waypoints,
        index: int,
    ) -> float:
        current = waypoints[index]

        if index < len(waypoints) - 1:
            target = waypoints[index + 1]
            dx = target.x - current.x
            dy = target.y - current.y
        else:
            previous = waypoints[index - 1]
            dx = current.x - previous.x
            dy = current.y - previous.y

        return math.atan2(dy, dx)

    @staticmethod
    def _endpoint_id(params: Dict[str, Any]) -> str:
        endpoint_id = params.get("endpoint_id")

        if (
            not isinstance(endpoint_id, str)
            or not endpoint_id.strip()
        ):
            raise ValueError(
                "NAVIGATE parameter 'endpoint_id' "
                "must be a non-empty string"
            )

        return endpoint_id.strip()

    @staticmethod
    def _required_number(
        params: Dict[str, Any],
        name: str,
    ) -> float:
        if name not in params:
            raise ValueError(
                f"Missing required NAVIGATE parameter '{name}'"
            )

        value = params[name]

        # bool is a subclass of int in Python, but True/False are not
        # valid navigation coordinates.
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(
                f"NAVIGATE parameter '{name}' must be a number"
            )

        value = float(value)

        if not math.isfinite(value):
            raise ValueError(
                f"NAVIGATE parameter '{name}' must be finite"
            )

        return value

    @staticmethod
    def _frame_id(params: Dict[str, Any]) -> str:
        frame_id = params.get("frame_id", "map")

        if not isinstance(frame_id, str) or not frame_id.strip():
            raise ValueError(
                "NAVIGATE parameter 'frame_id' must be a non-empty string"
            )

        return frame_id.strip()
