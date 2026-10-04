from __future__ import annotations

import math
from typing import List, Tuple

from robot_agent.resolvers.zone import (
    PatrolZone,
    ZonePoint,
)


def generate_wall_following_path(
    zone: PatrolZone,
    boundary_margin: float = 0.30,
) -> Tuple[ZonePoint, ...]:
    """Generate a closed path offset inward from a convex zone boundary."""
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
            "wall-following zone must contain at least 3 points"
        )

    polygon = tuple(zone.polygon)
    boundary_margin = float(boundary_margin)

    area = _signed_area(polygon)

    if math.isclose(area, 0.0, abs_tol=1e-9):
        raise ValueError(
            "wall-following zone polygon has zero area"
        )

    if not _is_convex(polygon):
        raise ValueError(
            "wall-following currently requires a convex zone"
        )

    orientation = 1.0 if area > 0.0 else -1.0

    offset_points: List[ZonePoint] = []

    for index in range(len(polygon)):
        previous = polygon[index - 1]
        current = polygon[index]
        following = polygon[
            (index + 1) % len(polygon)
        ]

        previous_origin, previous_direction = _offset_line(
            previous,
            current,
            boundary_margin,
            orientation,
        )

        current_origin, current_direction = _offset_line(
            current,
            following,
            boundary_margin,
            orientation,
        )

        intersection = _line_intersection(
            previous_origin,
            previous_direction,
            current_origin,
            current_direction,
        )

        if intersection is None:
            raise ValueError(
                "wall-following offset contains parallel edges"
            )

        offset_points.append(intersection)

    _validate_offset_polygon(
        polygon,
        tuple(offset_points),
        boundary_margin,
        orientation,
    )

    # Repeat the first point so 100% coverage closes the perimeter.
    return tuple(
        offset_points + [offset_points[0]]
    )


def _signed_area(
    polygon: Tuple[ZonePoint, ...],
) -> float:
    area = 0.0

    for index, first in enumerate(polygon):
        second = polygon[
            (index + 1) % len(polygon)
        ]

        area += (
            float(first.x) * float(second.y)
            - float(second.x) * float(first.y)
        )

    return area / 2.0


def _is_convex(
    polygon: Tuple[ZonePoint, ...],
) -> bool:
    turn_sign = 0

    for index in range(len(polygon)):
        first = polygon[index]
        second = polygon[
            (index + 1) % len(polygon)
        ]
        third = polygon[
            (index + 2) % len(polygon)
        ]

        cross = _cross(
            float(second.x) - float(first.x),
            float(second.y) - float(first.y),
            float(third.x) - float(second.x),
            float(third.y) - float(second.y),
        )

        if math.isclose(cross, 0.0, abs_tol=1e-9):
            continue

        current_sign = 1 if cross > 0.0 else -1

        if turn_sign == 0:
            turn_sign = current_sign
        elif current_sign != turn_sign:
            return False

    return turn_sign != 0


def _offset_line(
    first: ZonePoint,
    second: ZonePoint,
    margin: float,
    orientation: float,
):
    dx = float(second.x) - float(first.x)
    dy = float(second.y) - float(first.y)

    length = math.hypot(dx, dy)

    if length <= 1e-9:
        raise ValueError(
            "wall-following zone contains duplicate points"
        )

    inward_x = orientation * (-dy / length)
    inward_y = orientation * (dx / length)

    origin = ZonePoint(
        x=float(first.x) + inward_x * margin,
        y=float(first.y) + inward_y * margin,
    )

    return origin, (dx, dy)


def _line_intersection(
    first_origin: ZonePoint,
    first_direction,
    second_origin: ZonePoint,
    second_direction,
) -> ZonePoint | None:
    rx, ry = first_direction
    sx, sy = second_direction

    denominator = _cross(
        rx,
        ry,
        sx,
        sy,
    )

    if math.isclose(
        denominator,
        0.0,
        abs_tol=1e-9,
    ):
        return None

    qpx = (
        float(second_origin.x)
        - float(first_origin.x)
    )
    qpy = (
        float(second_origin.y)
        - float(first_origin.y)
    )

    t = _cross(
        qpx,
        qpy,
        sx,
        sy,
    ) / denominator

    return ZonePoint(
        x=float(first_origin.x) + t * rx,
        y=float(first_origin.y) + t * ry,
    )


def _validate_offset_polygon(
    polygon: Tuple[ZonePoint, ...],
    offset_polygon: Tuple[ZonePoint, ...],
    margin: float,
    orientation: float,
) -> None:
    tolerance = 1e-6

    for point in offset_polygon:
        for index, first in enumerate(polygon):
            second = polygon[
                (index + 1) % len(polygon)
            ]

            dx = float(second.x) - float(first.x)
            dy = float(second.y) - float(first.y)

            length = math.hypot(dx, dy)

            inward_x = orientation * (-dy / length)
            inward_y = orientation * (dx / length)

            clearance = (
                (
                    float(point.x)
                    - float(first.x)
                ) * inward_x
                + (
                    float(point.y)
                    - float(first.y)
                ) * inward_y
            )

            if clearance < margin - tolerance:
                raise ValueError(
                    "boundary_margin is too large for "
                    "the wall-following zone"
                )


def _cross(
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> float:
    return ax * by - ay * bx


def limit_wall_following_path_by_coverage(
    path: Tuple[ZonePoint, ...],
    coverage_required: float,
) -> Tuple[ZonePoint, ...]:
    """Limit a wall-following polyline by traveled perimeter percentage."""
    if (
        isinstance(coverage_required, bool)
        or not isinstance(coverage_required, (int, float))
        or not math.isfinite(float(coverage_required))
    ):
        raise ValueError(
            "coverage_required must be a finite number"
        )

    coverage_required = float(coverage_required)

    if not 0.0 <= coverage_required <= 100.0:
        raise ValueError(
            "coverage_required must be between 0 and 100"
        )

    if coverage_required == 0.0:
        return tuple()

    if len(path) < 2:
        raise ValueError(
            "wall-following path must contain at least 2 points"
        )

    if coverage_required == 100.0:
        return tuple(path)

    segments = []
    total_length = 0.0

    for index in range(len(path) - 1):
        start = path[index]
        end = path[index + 1]

        length = math.hypot(
            float(end.x) - float(start.x),
            float(end.y) - float(start.y),
        )

        if length <= 0.0:
            continue

        segments.append(
            (start, end, length)
        )
        total_length += length

    if total_length <= 0.0:
        raise ValueError(
            "wall-following path has no positive-length segments"
        )

    target_length = (
        total_length
        * coverage_required
        / 100.0
    )

    selected: List[ZonePoint] = [
        path[0]
    ]

    traveled = 0.0

    for start, end, length in segments:
        remaining = target_length - traveled

        if remaining <= 0.0:
            break

        if remaining >= length:
            selected.append(end)
            traveled += length
            continue

        ratio = remaining / length

        partial_end = ZonePoint(
            x=(
                float(start.x)
                + (float(end.x) - float(start.x)) * ratio
            ),
            y=(
                float(start.y)
                + (float(end.y) - float(start.y)) * ratio
            ),
        )

        selected.append(partial_end)
        break

    return tuple(selected)
