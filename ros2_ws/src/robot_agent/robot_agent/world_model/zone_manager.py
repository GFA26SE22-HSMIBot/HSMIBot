"""Semantic zone lookup based on robot map-frame position."""

from typing import Optional

from robot_agent.world_model.models import WorldPoint
from robot_agent.world_model.models import ZoneModel
from robot_agent.world_model.store import WorldModelStore
from robot_agent.world_model.store import normalize_entity_id


class ZoneManager:
    """Resolve the robot semantic zone from a 2D map position."""

    def __init__(
        self,
        store: WorldModelStore,
    ) -> None:
        self._store = store
        self._current_zone: Optional[ZoneModel] = None

    @property
    def current_zone(
        self,
    ) -> Optional[ZoneModel]:
        """Return the most recently resolved zone."""
        return self._current_zone

    def find_zone(
        self,
        x: float,
        y: float,
    ) -> Optional[ZoneModel]:
        """Find the highest-priority zone containing a point."""
        matches = [
            zone
            for zone in self._store.zones
            if _point_in_polygon(
                x=x,
                y=y,
                polygon=zone.boundary,
            )
        ]

        if not matches:
            return None

        return min(
            matches,
            key=lambda zone: (
                -zone.priority,
                normalize_entity_id(
                    zone.zone_id
                ),
            ),
        )

    def update_pose(
        self,
        x: float,
        y: float,
    ) -> Optional[ZoneModel]:
        """Update and return the semantic zone for a robot pose."""
        self._current_zone = self.find_zone(
            x=x,
            y=y,
        )

        return self._current_zone


def _point_in_polygon(
    x: float,
    y: float,
    polygon: tuple[WorldPoint, ...],
) -> bool:
    if len(polygon) < 3:
        return False

    inside = False

    for index, start in enumerate(polygon):
        end = polygon[
            (index + 1) % len(polygon)
        ]

        if _point_on_segment(
            x=x,
            y=y,
            start=start,
            end=end,
        ):
            return True

        crosses_y = (
            (start.y > y)
            != (end.y > y)
        )

        if not crosses_y:
            continue

        intersection_x = (
            start.x
            + (
                (y - start.y)
                * (end.x - start.x)
                / (end.y - start.y)
            )
        )

        if x < intersection_x:
            inside = not inside

    return inside


def _point_on_segment(
    x: float,
    y: float,
    start: WorldPoint,
    end: WorldPoint,
    epsilon: float = 1e-9,
) -> bool:
    dx = end.x - start.x
    dy = end.y - start.y

    cross = (
        (x - start.x) * dy
        - (y - start.y) * dx
    )

    scale = max(
        1.0,
        abs(dx) + abs(dy),
    )

    if abs(cross) > epsilon * scale:
        return False

    return (
        min(start.x, end.x) - epsilon
        <= x
        <= max(start.x, end.x) + epsilon
        and min(start.y, end.y) - epsilon
        <= y
        <= max(start.y, end.y) + epsilon
    )
