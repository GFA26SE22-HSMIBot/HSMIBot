from __future__ import annotations

import math
from typing import List, Tuple

from robot_agent.resolvers.zone import (
    PatrolZone,
    ZonePoint,
)


def generate_zigzag_path(
    zone: PatrolZone,
    spacing: float,
    boundary_margin: float = 0.0,
) -> Tuple[ZonePoint, ...]:
    """Generate a simple horizontal zigzag path inside a patrol zone."""
    if (
        isinstance(spacing, bool)
        or not isinstance(spacing, (int, float))
        or not math.isfinite(float(spacing))
        or spacing <= 0
    ):
        raise ValueError(
            "zigzag spacing must be a positive finite number"
        )

    if (
        isinstance(boundary_margin, bool)
        or not isinstance(boundary_margin, (int, float))
        or not math.isfinite(float(boundary_margin))
        or boundary_margin < 0
    ):
        raise ValueError(
            "boundary_margin must be a non-negative finite number"
        )

    if len(zone.polygon) < 3:
        raise ValueError(
            "zigzag zone must contain at least 3 polygon points"
        )

    spacing = float(spacing)
    boundary_margin = float(boundary_margin)

    min_y = min(point.y for point in zone.polygon)
    max_y = max(point.y for point in zone.polygon)

    # Keep the first scan line away from the lower polygon boundary.
    y = min_y + max(
        spacing / 2.0,
        boundary_margin,
    )

    max_scan_y = max_y - boundary_margin

    waypoints: List[ZonePoint] = []
    reverse = False

    while y < max_scan_y:
        intersections = _scanline_intersections(
            zone.polygon,
            y,
        )

        if len(intersections) >= 2:
            left_x = min(intersections) + boundary_margin
            right_x = max(intersections) - boundary_margin

            # Skip scan lines that become too narrow after applying
            # the requested safety margin.
            if left_x < right_x:
                left = ZonePoint(
                    x=left_x,
                    y=y,
                )
                right = ZonePoint(
                    x=right_x,
                    y=y,
                )

                if reverse:
                    waypoints.extend((right, left))
                else:
                    waypoints.extend((left, right))

                reverse = not reverse

        y += spacing

    if len(waypoints) < 2:
        raise ValueError(
            "zigzag path could not be generated for zone"
        )

    return tuple(waypoints)


def _scanline_intersections(
    polygon: Tuple[ZonePoint, ...],
    y: float,
) -> List[float]:
    """Return X intersections between a polygon and one horizontal line."""
    intersections: List[float] = []

    for index, first in enumerate(polygon):
        second = polygon[
            (index + 1) % len(polygon)
        ]

        y1 = float(first.y)
        y2 = float(second.y)

        # Horizontal edges do not contribute an intersection here.
        if math.isclose(y1, y2):
            continue

        # Half-open interval prevents counting polygon vertices twice.
        intersects = (
            (y1 <= y < y2)
            or (y2 <= y < y1)
        )

        if not intersects:
            continue

        ratio = (y - y1) / (y2 - y1)

        x = float(first.x) + ratio * (
            float(second.x) - float(first.x)
        )

        intersections.append(x)

    return intersections
