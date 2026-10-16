import pytest

from robot_agent.planners.wall_following import (
    generate_wall_following_path,
)
from robot_agent.resolvers.zone import (
    PatrolZone,
    ZonePoint,
    load_zone_resolver,
)


def test_wall_following_offsets_rectangle_inward():
    zone = PatrolZone(
        polygon=(
            ZonePoint(x=0.0, y=0.0),
            ZonePoint(x=4.0, y=0.0),
            ZonePoint(x=4.0, y=3.0),
            ZonePoint(x=0.0, y=3.0),
        ),
    )

    path = generate_wall_following_path(
        zone,
        boundary_margin=0.30,
    )

    assert len(path) == 5

    assert path[0].x == pytest.approx(0.30)
    assert path[0].y == pytest.approx(0.30)

    assert path[1].x == pytest.approx(3.70)
    assert path[1].y == pytest.approx(0.30)

    assert path[2].x == pytest.approx(3.70)
    assert path[2].y == pytest.approx(2.70)

    assert path[3].x == pytest.approx(0.30)
    assert path[3].y == pytest.approx(2.70)

    # Closed perimeter.
    assert path[-1] == path[0]


def test_wall_following_supports_clockwise_polygon():
    zone = PatrolZone(
        polygon=(
            ZonePoint(x=0.0, y=0.0),
            ZonePoint(x=0.0, y=3.0),
            ZonePoint(x=4.0, y=3.0),
            ZonePoint(x=4.0, y=0.0),
        ),
    )

    path = generate_wall_following_path(
        zone,
        boundary_margin=0.30,
    )

    assert len(path) == 5

    tolerance = 1e-9

    for point in path:
        assert 0.30 - tolerance <= point.x <= 3.70 + tolerance
        assert 0.30 - tolerance <= point.y <= 2.70 + tolerance


def test_wall_following_rejects_concave_polygon():
    zone = PatrolZone(
        polygon=(
            ZonePoint(x=0.0, y=0.0),
            ZonePoint(x=4.0, y=0.0),
            ZonePoint(x=2.0, y=1.0),
            ZonePoint(x=4.0, y=3.0),
            ZonePoint(x=0.0, y=3.0),
        ),
    )

    with pytest.raises(
        ValueError,
        match="convex",
    ):
        generate_wall_following_path(zone)


def test_wall_following_rejects_too_large_margin():
    zone = PatrolZone(
        polygon=(
            ZonePoint(x=0.0, y=0.0),
            ZonePoint(x=4.0, y=0.0),
            ZonePoint(x=4.0, y=3.0),
            ZonePoint(x=0.0, y=3.0),
        ),
    )

    with pytest.raises(
        ValueError,
        match="too large",
    ):
        generate_wall_following_path(
            zone,
            boundary_margin=2.0,
        )


def test_wall_following_supports_current_test_zones():
    resolver = load_zone_resolver(
        "config/zones.yaml"
    )

    for zone_id in (
        "TEST_ZONE_CLASSROOM_01",
        "TEST_ZONE_SMOKE_01",
    ):
        zone = resolver.resolve(zone_id)

        path = generate_wall_following_path(
            zone,
            boundary_margin=0.30,
        )

        # Four polygon vertices + repeated first point.
        assert len(path) == 5
        assert path[-1] == path[0]


def test_wall_following_quarter_coverage_ends_mid_edge():
    zone = PatrolZone(
        polygon=(
            ZonePoint(x=0.0, y=0.0),
            ZonePoint(x=4.0, y=0.0),
            ZonePoint(x=4.0, y=3.0),
            ZonePoint(x=0.0, y=3.0),
        ),
    )

    full_path = generate_wall_following_path(
        zone,
        boundary_margin=0.30,
    )

    from robot_agent.planners.wall_following import (
        limit_wall_following_path_by_coverage,
    )

    limited = limit_wall_following_path_by_coverage(
        full_path,
        coverage_required=25,
    )

    # Inset perimeter:
    # 3.4 + 2.4 + 3.4 + 2.4 = 11.6 m
    # 25% = 2.9 m, so it ends partway through first edge.
    assert len(limited) == 2

    assert limited[0].x == pytest.approx(0.30)
    assert limited[0].y == pytest.approx(0.30)

    assert limited[1].x == pytest.approx(3.20)
    assert limited[1].y == pytest.approx(0.30)


def test_wall_following_zero_coverage_returns_empty_path():
    path = (
        ZonePoint(x=0.0, y=0.0),
        ZonePoint(x=1.0, y=0.0),
    )

    from robot_agent.planners.wall_following import (
        limit_wall_following_path_by_coverage,
    )

    assert (
        limit_wall_following_path_by_coverage(
            path,
            coverage_required=0,
        )
        == tuple()
    )


def test_wall_following_full_coverage_keeps_path():
    path = (
        ZonePoint(x=0.0, y=0.0),
        ZonePoint(x=1.0, y=0.0),
        ZonePoint(x=1.0, y=1.0),
    )

    from robot_agent.planners.wall_following import (
        limit_wall_following_path_by_coverage,
    )

    assert (
        limit_wall_following_path_by_coverage(
            path,
            coverage_required=100,
        )
        == path
    )


@pytest.mark.parametrize(
    "coverage_required",
    [
        -1,
        101,
        True,
        float("nan"),
        float("inf"),
    ],
)
def test_wall_following_invalid_coverage_fails(
    coverage_required,
):
    from robot_agent.planners.wall_following import (
        limit_wall_following_path_by_coverage,
    )

    path = (
        ZonePoint(x=0.0, y=0.0),
        ZonePoint(x=1.0, y=0.0),
    )

    with pytest.raises(
        ValueError,
        match="coverage_required",
    ):
        limit_wall_following_path_by_coverage(
            path,
            coverage_required,
        )
