"""Rank ACTIVE SAFE endpoints by Nav2 path length; hard-reject KEEP_OUT (fail-closed)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, List, Optional, Sequence, Tuple

from robot_agent.emergency.keep_out import keep_out_zones, path_crosses_keep_out, point_in_keep_out
from robot_agent.world_model.models import EndpointModel
from robot_agent.world_model.store import WorldModelStore, normalize_entity_id

PathPoint = Tuple[float, float]
PlanFn = Callable[[float, float, float, EndpointModel], Optional[Sequence[PathPoint]]]


@dataclass(frozen=True)
class RankedCandidate:
    endpoint_id: str
    path_length_m: Optional[float]
    eligible: bool
    reject_reason: Optional[str]


@dataclass(frozen=True)
class SafeSelectionResult:
    status: str
    selected: Optional[EndpointModel]
    candidates: Tuple[RankedCandidate, ...]
    fallback_endpoint_ids: Tuple[str, ...]

    @staticmethod
    def _wire_id(endpoint_id) -> int:
        key = normalize_entity_id(endpoint_id)
        return int(key) if key.isdigit() else key

    def to_detail(self, session_id: str, mission_id=None) -> dict:
        """MQTT OPERATION_ACK detail for EMERGENCY_SELECT_SAFE."""
        selected_id = None if self.selected is None else self._wire_id(self.selected.endpoint_id)
        detail = {
            "sessionId": session_id,
            "status": self.status,
            "selectedSafeEndpointId": selected_id,
            "fallbackEndpointIds": [self._wire_id(item) for item in self.fallback_endpoint_ids],
            "candidates": [
                dict(
                    endpointId=self._wire_id(c.endpoint_id),
                    pathLengthM=c.path_length_m,
                    eligible=c.eligible,
                    rejectReason=c.reject_reason,
                )
                for c in self.candidates
            ],
        }
        if mission_id is not None:
            detail["missionId"] = mission_id
        return detail


def _path_length_m(path: Sequence[PathPoint]) -> float:
    total = 0.0
    for index in range(len(path) - 1):
        ax, ay = path[index]
        bx, by = path[index + 1]
        total += ((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5
    return total


def _safe_endpoints(store: WorldModelStore) -> List[EndpointModel]:
    return [ep for ep in store.endpoints if ep.endpoint_type == "SAFE" and ep.status == "ACTIVE"]


def select_safe_endpoint(
    store: WorldModelStore,
    start_x: float,
    start_y: float,
    start_yaw: float,
    plan_path: PlanFn,
) -> SafeSelectionResult:
    """Plan to each SAFE point; rank by finite path length then endpoint_id."""
    safe_points = _safe_endpoints(store)
    zones = keep_out_zones(store.zones)
    ranked: List[Tuple[RankedCandidate, EndpointModel]] = []

    for endpoint in safe_points:
        endpoint_id = normalize_entity_id(endpoint.endpoint_id)
        if point_in_keep_out(endpoint.position_x, endpoint.position_y, zones):
            ranked.append(
                (
                    RankedCandidate(endpoint_id, None, False, "GOAL_IN_KEEP_OUT_ZONE"),
                    endpoint,
                )
            )
            continue
        try:
            path = plan_path(start_x, start_y, start_yaw, endpoint)
        except Exception:
            path = None
        if not path:
            ranked.append((RankedCandidate(endpoint_id, None, False, "PLAN_FAILED"), endpoint))
            continue
        points = [(float(x), float(y)) for x, y in path]
        if path_crosses_keep_out(points, zones):
            ranked.append(
                (
                    RankedCandidate(endpoint_id, None, False, "PATH_CROSSES_KEEP_OUT"),
                    endpoint,
                )
            )
            continue
        length = _path_length_m(points)
        if not (length >= 0 and length < 1e6):
            ranked.append((RankedCandidate(endpoint_id, None, False, "PLAN_FAILED"), endpoint))
            continue
        ranked.append((RankedCandidate(endpoint_id, length, True, None), endpoint))

    eligible = [(candidate, endpoint) for candidate, endpoint in ranked if candidate.eligible]
    eligible.sort(key=lambda item: (item[0].path_length_m, item[0].endpoint_id))

    if not eligible:
        fallback = tuple(candidate.endpoint_id for candidate, _ in ranked)
        return SafeSelectionResult("RETREAT_BLOCKED", None, tuple(c for c, _ in ranked), fallback)

    selected = eligible[0][1]
    fallback = tuple(
        candidate.endpoint_id
        for candidate, _ in eligible[1:]
    ) + tuple(
        candidate.endpoint_id
        for candidate, _ in ranked
        if not candidate.eligible
    )
    return SafeSelectionResult(
        "SAFE_SELECTED",
        selected,
        tuple(candidate for candidate, _ in ranked),
        fallback,
    )