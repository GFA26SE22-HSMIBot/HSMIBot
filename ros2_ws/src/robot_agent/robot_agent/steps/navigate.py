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
from robot_agent.resolvers.zone import (
    PatrolZone,
    ZonePoint,
    ZoneResolver,
)
from robot_agent.steps.base import BaseStep
from robot_agent.world_model import EntityId
from robot_agent.world_model import WorldModelStore
from robot_agent.world_model import ZoneManager
from robot_agent.world_model import ZoneModel


class NavigateStep(BaseStep):
    """Workflow step responsible for robot navigation actions."""

    MOVE_TO_POINT = "MOVE_TO_POINT"
    PATROL_ZONE = "PATROL_ZONE"
    PATROL_ENDPOINT_GROUP = "PATROL_ENDPOINT_GROUP"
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
        world_model_store: WorldModelStore | None = None,
        zone_manager: ZoneManager | None = None,
    ) -> None:
        self._navigation = navigation
        self._endpoint_resolver = endpoint_resolver
        self._zone_resolver = zone_resolver
        self._world_model_store = world_model_store
        self._zone_manager = zone_manager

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

        if action == self.PATROL_ENDPOINT_GROUP:
            return self._patrol_endpoint_group(
                request
            )

        if action == self.DOCK:
            return self._dock(request)

        return StepResult.failure(
            step_id=request.step_id,
            error=f"Unsupported NAVIGATE action '{request.action}'",
        )

    def _dock(self, request: StepRequest) -> StepResult:
        try:
            if self._world_model_store is not None:
                dock_endpoint_id = self._world_model_entity_id(
                    request.params,
                    "dock_endpoint_id",
                )
            else:
                dock_endpoint_id = self._dock_endpoint_id(
                    request.params
                )

            x, y, yaw, frame_id = self._resolve_endpoint_target(
                dock_endpoint_id
            )

            target_zone = self._zone_for_target(
                x=x,
                y=y,
                frame_id=frame_id,
            )
            self._validate_zone_access(
                target_zone
            )

            timeout_seconds = self._timeout_seconds(
                request.params
            )
            requested_max_speed = self._max_speed(
                request.params
            )
            max_speed = self._effective_max_speed(
                requested_max_speed,
                target_zone,
            )

        except (ValueError, TypeError) as exc:
            return StepResult.failure(
                step_id=request.step_id,
                error=str(exc),
            )

        navigation_result = self._move_with_options(
            x=x,
            y=y,
            yaw=yaw,
            frame_id=frame_id,
            timeout_seconds=timeout_seconds,
            max_speed=max_speed,
        )

        target = {
            "dock_endpoint_id": dock_endpoint_id,
            "x": x,
            "y": y,
            "yaw": yaw,
            "frame_id": frame_id,
        }

        if target_zone is not None:
            target["zone_id"] = target_zone.zone_id

        output = {
            "action": self.DOCK,
            "target": target,
            "navigation": navigation_result.data,
        }

        if timeout_seconds is not None:
            output["timeout_seconds"] = timeout_seconds

        if requested_max_speed is not None:
            output["requested_max_speed"] = (
                requested_max_speed
            )

        if (
            target_zone is not None
            and target_zone.speed_limit is not None
        ):
            output["zone_speed_limit"] = float(
                target_zone.speed_limit
            )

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

    def _patrol_zone(
        self,
        request: StepRequest,
    ) -> StepResult:
        try:
            if self._world_model_store is not None:
                zone_id = self._world_model_entity_id(
                    request.params,
                    "zone_id",
                )
            else:
                zone_id = self._zone_id(
                    request.params
                )

            path_pattern = self._path_pattern(
                request.params
            )
            coverage_required = self._coverage_required(
                request.params
            )

            if path_pattern not in (
                "ZIGZAG",
                "WALL_FOLLOWING",
            ):
                raise ValueError(
                    "Unsupported PATROL_ZONE path_pattern "
                    f"'{path_pattern}'"
                )

            zone, semantic_zone = (
                self._resolve_patrol_zone(
                    zone_id
                )
            )

            self._validate_zone_access(
                semantic_zone
            )

            if path_pattern == "ZIGZAG":
                full_waypoints = generate_zigzag_path(
                    zone,
                    spacing=self.PATROL_SPACING_M,
                    boundary_margin=(
                        self.PATROL_BOUNDARY_MARGIN_M
                    ),
                )

                waypoints = (
                    limit_zigzag_path_by_coverage(
                        full_waypoints,
                        coverage_required=(
                            coverage_required
                        ),
                    )
                )

            else:
                full_waypoints = (
                    generate_wall_following_path(
                        zone,
                        boundary_margin=(
                            self.PATROL_BOUNDARY_MARGIN_M
                        ),
                    )
                )

                waypoints = (
                    limit_wall_following_path_by_coverage(
                        full_waypoints,
                        coverage_required=(
                            coverage_required
                        ),
                    )
                )

            timeout_seconds = self._timeout_seconds(
                request.params
            )
            requested_max_speed = self._max_speed(
                request.params
            )
            max_speed = self._effective_max_speed(
                requested_max_speed,
                semantic_zone,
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
            "full_waypoint_count": len(
                full_waypoints
            ),
            "completed_waypoints": 0,
            "coverage_required": coverage_required,
            "boundary_margin_m": (
                self.PATROL_BOUNDARY_MARGIN_M
            ),
        }

        if path_pattern == "ZIGZAG":
            output["spacing_m"] = (
                self.PATROL_SPACING_M
            )

        if timeout_seconds is not None:
            output["timeout_seconds"] = timeout_seconds

        if requested_max_speed is not None:
            output["requested_max_speed"] = (
                requested_max_speed
            )

        if (
            semantic_zone is not None
            and semantic_zone.speed_limit is not None
        ):
            output["zone_speed_limit"] = float(
                semantic_zone.speed_limit
            )

        if max_speed is not None:
            output["max_speed"] = max_speed

        for index, waypoint in enumerate(
            waypoints
        ):
            yaw = self._waypoint_yaw(
                waypoints,
                index,
            )

            remaining_timeout = None

            if timeout_seconds is not None:
                elapsed = (
                    time.monotonic()
                    - patrol_started_at
                )
                remaining_timeout = (
                    timeout_seconds - elapsed
                )

                if remaining_timeout <= 0:
                    output[
                        "failed_waypoint_index"
                    ] = index

                    return StepResult.failure(
                        step_id=request.step_id,
                        error=(
                            "PATROL_ZONE timed out after "
                            f"{timeout_seconds} seconds"
                        ),
                        output=output,
                    )

            navigation_result = (
                self._move_with_options(
                    x=float(waypoint.x),
                    y=float(waypoint.y),
                    yaw=yaw,
                    frame_id=zone.frame_id,
                    timeout_seconds=(
                        remaining_timeout
                    ),
                    max_speed=max_speed,
                )
            )

            if navigation_result.success:
                completed_waypoints += 1
                output[
                    "completed_waypoints"
                ] = completed_waypoints
                continue

            output[
                "failed_waypoint_index"
            ] = index
            output["navigation"] = (
                navigation_result.data
            )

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
                    or (
                        "Patrol failed at waypoint "
                        f"{index}"
                    )
                ),
                output=output,
            )

        output["message"] = (
            "Patrol zone completed"
        )

        return StepResult.success(
            step_id=request.step_id,
            output=output,
        )

    def _patrol_endpoint_group(
        self,
        request: StepRequest,
    ) -> StepResult:
        try:
            if self._world_model_store is None:
                raise ValueError(
                    "World model store is not configured"
                )

            endpoint_group_id = (
                self._world_model_entity_id(
                    request.params,
                    "endpoint_group_id",
                )
            )

            group = (
                self._world_model_store
                .get_endpoint_group(
                    endpoint_group_id
                )
            )

            if (
                group.group_type.strip().upper()
                != "PATROL"
            ):
                raise ValueError(
                    "Endpoint group "
                    f"'{endpoint_group_id}' "
                    "is not a PATROL group"
                )

            members = sorted(
                group.members,
                key=lambda member: (
                    member.sequence_no
                ),
            )

            if not members:
                raise ValueError(
                    "Endpoint group "
                    f"'{endpoint_group_id}' "
                    "has no members"
                )

            timeout_seconds = (
                self._timeout_seconds(
                    request.params
                )
            )

            requested_max_speed = (
                self._max_speed(
                    request.params
                )
            )

            targets = []

            for member in members:
                endpoint = (
                    self._world_model_store
                    .get_endpoint(
                        member.endpoint_id
                    )
                )

                x, y, yaw, frame_id = (
                    self._resolve_endpoint_target(
                        endpoint.endpoint_id
                    )
                )

                target_zone = (
                    self._zone_for_target(
                        x=x,
                        y=y,
                        frame_id=frame_id,
                    )
                )

                policy_error = None

                try:
                    self._validate_zone_access(
                        target_zone
                    )
                except (
                    ValueError,
                    TypeError,
                ) as exc:
                    if member.required:
                        raise ValueError(
                            "Required endpoint "
                            f"'{endpoint.endpoint_id}' "
                            "is not navigable: "
                            f"{exc}"
                        ) from exc

                    policy_error = str(exc)

                effective_speed = None

                if policy_error is None:
                    effective_speed = (
                        self._effective_max_speed(
                            requested_max_speed,
                            target_zone,
                        )
                    )

                targets.append({
                    "member": member,
                    "endpoint": endpoint,
                    "x": x,
                    "y": y,
                    "yaw": yaw,
                    "frame_id": frame_id,
                    "zone": target_zone,
                    "max_speed": effective_speed,
                    "policy_error": policy_error,
                })

        except (
            ValueError,
            TypeError,
        ) as exc:
            return StepResult.failure(
                step_id=request.step_id,
                error=str(exc),
            )

        started_at = time.monotonic()

        output = {
            "action": (
                self.PATROL_ENDPOINT_GROUP
            ),
            "endpoint_group_id": (
                endpoint_group_id
            ),
            "group_name": group.group_name,
            "member_count": len(targets),
            "completed_endpoints": 0,
            "optional_failure_count": 0,
            "member_results": [],
        }

        if timeout_seconds is not None:
            output["timeout_seconds"] = (
                timeout_seconds
            )

        if requested_max_speed is not None:
            output["requested_max_speed"] = (
                requested_max_speed
            )

        for target in targets:
            member = target["member"]
            endpoint = target["endpoint"]

            member_result = {
                "endpoint_id": (
                    endpoint.endpoint_id
                ),
                "sequence_no": (
                    member.sequence_no
                ),
                "required": member.required,
            }

            target_zone = target["zone"]

            if target_zone is not None:
                member_result["zone_id"] = (
                    target_zone.zone_id
                )

            if target["policy_error"]:
                member_result["status"] = (
                    "OPTIONAL_SKIPPED"
                )
                member_result["error"] = (
                    target["policy_error"]
                )

                output[
                    "optional_failure_count"
                ] += 1

                output[
                    "member_results"
                ].append(
                    member_result
                )

                continue

            remaining_timeout = None

            if timeout_seconds is not None:
                elapsed = (
                    time.monotonic()
                    - started_at
                )

                remaining_timeout = (
                    timeout_seconds - elapsed
                )

                if remaining_timeout <= 0:
                    member_result["status"] = (
                        "FAILED"
                    )

                    output[
                        "member_results"
                    ].append(
                        member_result
                    )

                    output[
                        "failed_endpoint_id"
                    ] = endpoint.endpoint_id

                    return StepResult.failure(
                        step_id=request.step_id,
                        error=(
                            "PATROL_ENDPOINT_GROUP "
                            "timed out after "
                            f"{timeout_seconds} "
                            "seconds"
                        ),
                        output=output,
                    )

            navigation_result = (
                self._move_with_options(
                    x=target["x"],
                    y=target["y"],
                    yaw=target["yaw"],
                    frame_id=(
                        target["frame_id"]
                    ),
                    timeout_seconds=(
                        remaining_timeout
                    ),
                    max_speed=(
                        target["max_speed"]
                    ),
                )
            )

            member_result["navigation"] = (
                navigation_result.data
            )

            if target["max_speed"] is not None:
                member_result["max_speed"] = (
                    target["max_speed"]
                )

            if navigation_result.success:
                member_result["status"] = (
                    "SUCCEEDED"
                )

                output[
                    "completed_endpoints"
                ] += 1

                output[
                    "member_results"
                ].append(
                    member_result
                )

                continue

            if navigation_result.canceled:
                member_result["status"] = (
                    "CANCELED"
                )

                output[
                    "member_results"
                ].append(
                    member_result
                )

                output[
                    "failed_endpoint_id"
                ] = endpoint.endpoint_id

                return StepResult.canceled(
                    step_id=request.step_id,
                    error=(
                        navigation_result.message
                        or (
                            "Endpoint group "
                            "patrol canceled"
                        )
                    ),
                    output=output,
                )

            member_result["error"] = (
                navigation_result.message
                or "Navigation failed"
            )

            if member.required:
                member_result["status"] = (
                    "FAILED"
                )

                output[
                    "member_results"
                ].append(
                    member_result
                )

                output[
                    "failed_endpoint_id"
                ] = endpoint.endpoint_id

                return StepResult.failure(
                    step_id=request.step_id,
                    error=(
                        "Required endpoint "
                        f"'{endpoint.endpoint_id}' "
                        "failed: "
                        f"{member_result['error']}"
                    ),
                    output=output,
                )

            member_result["status"] = (
                "OPTIONAL_FAILED"
            )

            output[
                "optional_failure_count"
            ] += 1

            output[
                "member_results"
            ].append(
                member_result
            )

        if output[
            "optional_failure_count"
        ]:
            output["message"] = (
                "Endpoint group patrol "
                "completed with optional "
                "endpoint failures"
            )
        else:
            output["message"] = (
                "Endpoint group patrol completed"
            )

        return StepResult.success(
            step_id=request.step_id,
            output=output,
        )

    def _move_to_point(
        self,
        request: StepRequest,
    ) -> StepResult:
        endpoint_id = None

        try:
            if "endpoint_id" in request.params:
                if self._world_model_store is not None:
                    endpoint_id = (
                        self._world_model_entity_id(
                            request.params,
                            "endpoint_id",
                        )
                    )
                else:
                    endpoint_id = self._endpoint_id(
                        request.params
                    )

                x, y, yaw, frame_id = (
                    self._resolve_endpoint_target(
                        endpoint_id
                    )
                )

            else:
                x = self._required_number(
                    request.params,
                    "x",
                )
                y = self._required_number(
                    request.params,
                    "y",
                )
                yaw = self._required_number(
                    request.params,
                    "yaw",
                )
                frame_id = self._frame_id(
                    request.params
                )

            target_zone = self._zone_for_target(
                x=x,
                y=y,
                frame_id=frame_id,
            )
            self._validate_zone_access(
                target_zone
            )

            timeout_seconds = self._timeout_seconds(
                request.params
            )
            requested_max_speed = self._max_speed(
                request.params
            )
            max_speed = self._effective_max_speed(
                requested_max_speed,
                target_zone,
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

        if target_zone is not None:
            target["zone_id"] = target_zone.zone_id

        navigation_result = (
            self._move_with_options(
                x=x,
                y=y,
                yaw=yaw,
                frame_id=frame_id,
                timeout_seconds=timeout_seconds,
                max_speed=max_speed,
            )
        )

        output = {
            "action": self.MOVE_TO_POINT,
            "target": target,
            "navigation": navigation_result.data,
        }

        if timeout_seconds is not None:
            output["timeout_seconds"] = timeout_seconds

        if requested_max_speed is not None:
            output["requested_max_speed"] = (
                requested_max_speed
            )

        if (
            target_zone is not None
            and target_zone.speed_limit is not None
        ):
            output["zone_speed_limit"] = float(
                target_zone.speed_limit
            )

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
                output["message"] = (
                    navigation_result.message
                )

            return StepResult.canceled(
                step_id=request.step_id,
                error=navigation_result.message,
                output=output,
            )

        return StepResult.failure(
            step_id=request.step_id,
            error=(
                navigation_result.message
                or "Navigation failed"
            ),
            output=output,
        )

    def _resolve_endpoint_target(
        self,
        endpoint_id: EntityId,
    ) -> tuple[float, float, float, str]:
        if self._world_model_store is not None:
            endpoint = (
                self._world_model_store.get_endpoint(
                    endpoint_id
                )
            )

            return (
                float(endpoint.position_x),
                float(endpoint.position_y),
                float(endpoint.orientation),
                self._world_model_store.map.frame_id,
            )

        if self._endpoint_resolver is None:
            raise ValueError(
                "Endpoint resolver is not configured"
            )

        pose = self._endpoint_resolver.resolve(
            str(endpoint_id)
        )

        return (
            float(pose.x),
            float(pose.y),
            float(pose.yaw),
            pose.frame_id,
        )

    def _resolve_patrol_zone(
        self,
        zone_id: EntityId,
    ) -> tuple[PatrolZone, ZoneModel | None]:
        if self._world_model_store is not None:
            semantic_zone = (
                self._world_model_store.get_zone(
                    zone_id
                )
            )

            patrol_zone = PatrolZone(
                polygon=tuple(
                    ZonePoint(
                        x=float(point.x),
                        y=float(point.y),
                    )
                    for point
                    in semantic_zone.boundary
                ),
                frame_id=(
                    self._world_model_store
                    .map
                    .frame_id
                ),
            )

            return patrol_zone, semantic_zone

        if self._zone_resolver is None:
            raise ValueError(
                "Zone resolver is not configured"
            )

        return (
            self._zone_resolver.resolve(
                str(zone_id)
            ),
            None,
        )

    def _zone_for_target(
        self,
        x: float,
        y: float,
        frame_id: str,
    ) -> ZoneModel | None:
        if (
            self._world_model_store is None
            or self._zone_manager is None
        ):
            return None

        if (
            frame_id
            != self._world_model_store.map.frame_id
        ):
            return None

        return self._zone_manager.find_zone(
            x=x,
            y=y,
        )

    @classmethod
    def _validate_zone_access(
        cls,
        zone: ZoneModel | None,
    ) -> None:
        if zone is None:
            return

        if zone.restricted:
            raise ValueError(
                f"Zone '{zone.zone_id}' is restricted"
            )

        if not zone.allowed_robot:
            raise ValueError(
                f"Zone '{zone.zone_id}' does not "
                "allow robot access"
            )

        if zone.speed_limit is not None:
            speed_limit = float(
                zone.speed_limit
            )

            if (
                not math.isfinite(speed_limit)
                or speed_limit <= 0
            ):
                raise ValueError(
                    f"Zone '{zone.zone_id}' has invalid "
                    "speed_limit; it must be greater "
                    "than 0"
                )

    @classmethod
    def _effective_max_speed(
        cls,
        requested_max_speed: float | None,
        zone: ZoneModel | None,
    ) -> float | None:
        zone_speed_limit = None

        if (
            zone is not None
            and zone.speed_limit is not None
        ):
            zone_speed_limit = float(
                zone.speed_limit
            )

        if (
            requested_max_speed is None
            and zone_speed_limit is None
        ):
            return None

        limits = [
            cls.MAX_TRANSLATIONAL_SPEED_MPS
        ]

        if requested_max_speed is not None:
            limits.append(
                requested_max_speed
            )

        if zone_speed_limit is not None:
            limits.append(
                zone_speed_limit
            )

        return min(limits)

    @staticmethod
    def _world_model_entity_id(
        params: Dict[str, Any],
        key: str,
    ) -> EntityId:
        value = params.get(key)

        if isinstance(value, bool):
            raise ValueError(
                f"NAVIGATE parameter '{key}' must "
                "be an integer or non-empty string"
            )

        if isinstance(value, int):
            return value

        if isinstance(value, str):
            value = value.strip()

            if value:
                return value

        raise ValueError(
            f"NAVIGATE parameter '{key}' must "
            "be an integer or non-empty string"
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
