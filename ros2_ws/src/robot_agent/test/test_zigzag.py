import pytest

from robot_agent.planners.zigzag import (
    generate_zigzag_path,
    limit_zigzag_path_by_coverage,
)
from robot_agent.resolvers.zone import (
    PatrolZone,
    ZonePoint,
    load_zone_resolver,
)


def test_generate_zigzag_for_rectangle():
    zone = PatrolZone(
        polygon=(
            ZonePoint(x=0.0, y=0.0),
            ZonePoint(x=4.0, y=0.0),
            ZonePoint(x=4.0, y=3.0),
            ZonePoint(x=0.0, y=3.0),
        ),
    )

    path = generate_zigzag_path(
        zone,
        spacing=1.0,
    )

    assert len(path) == 6

    assert path[0] == ZonePoint(x=0.0, y=0.5)
    assert path[1] == ZonePoint(x=4.0, y=0.5)

    assert path[2] == ZonePoint(x=4.0, y=1.5)
    assert path[3] == ZonePoint(x=0.0, y=1.5)

    assert path[4] == ZonePoint(x=0.0, y=2.5)
    assert path[5] == ZonePoint(x=4.0, y=2.5)


def test_invalid_zigzag_spacing_fails():
    zone = PatrolZone(
        polygon=(
            ZonePoint(x=0.0, y=0.0),
            ZonePoint(x=1.0, y=0.0),
            ZonePoint(x=0.0, y=1.0),
        ),
    )

    with pytest.raises(
        ValueError,
        match="spacing",
    ):
        generate_zigzag_path(
            zone,
            spacing=0.0,
        )


def test_generate_zigzag_for_classroom_test_zone():
    resolver = load_zone_resolver(
        "config/zones.yaml"
    )

    zone = resolver.resolve(
        "TEST_ZONE_CLASSROOM_01"
    )

    path = generate_zigzag_path(
        zone,
        spacing=0.75,
    )

    assert len(path) >= 4

    # Every scan line contributes waypoint pairs.
    assert len(path) % 2 == 0

    # Each pair belongs to the same horizontal scan line.
    for index in range(0, len(path), 2):
        assert path[index].y == pytest.approx(
            path[index + 1].y
        )


def test_generate_zigzag_applies_boundary_margin():
    zone = PatrolZone(
        polygon=(
            ZonePoint(x=0.0, y=0.0),
            ZonePoint(x=4.0, y=0.0),
            ZonePoint(x=4.0, y=3.0),
            ZonePoint(x=0.0, y=3.0),
        ),
    )

    path = generate_zigzag_path(
        zone,
        spacing=1.0,
        boundary_margin=0.30,
    )

    assert path[0] == ZonePoint(
        x=0.30,
        y=0.50,
    )

    assert path[1] == ZonePoint(
        x=3.70,
        y=0.50,
    )

    assert path[-1].x == pytest.approx(3.70)


def test_limit_zigzag_path_to_half_coverage():
    zone = PatrolZone(
        polygon=(
            ZonePoint(x=0.0, y=0.0),
            ZonePoint(x=4.0, y=0.0),
            ZonePoint(x=4.0, y=3.0),
            ZonePoint(x=0.0, y=3.0),
        ),
    )

    path = generate_zigzag_path(
        zone,
        spacing=1.0,
    )

    limited = limit_zigzag_path_by_coverage(
        path,
        coverage_required=50,
    )

    # Total sweep length is 12 m.
    # 50% = 6 m:
    # first 4 m scan + 2 m of the second scan.
    assert len(limited) == 4

    assert limited[0] == ZonePoint(
        x=0.0,
        y=0.5,
    )
    assert limited[1] == ZonePoint(
        x=4.0,
        y=0.5,
    )
    assert limited[2] == ZonePoint(
        x=4.0,
        y=1.5,
    )
    assert limited[3].x == pytest.approx(2.0)
    assert limited[3].y == pytest.approx(1.5)


def test_zero_coverage_returns_empty_path():
    path = (
        ZonePoint(x=0.0, y=0.0),
        ZonePoint(x=4.0, y=0.0),
    )

    limited = limit_zigzag_path_by_coverage(
        path,
        coverage_required=0,
    )

    assert limited == tuple()


def test_full_coverage_keeps_entire_path():
    path = (
        ZonePoint(x=0.0, y=0.0),
        ZonePoint(x=4.0, y=0.0),
        ZonePoint(x=4.0, y=1.0),
        ZonePoint(x=0.0, y=1.0),
    )

    limited = limit_zigzag_path_by_coverage(
        path,
        coverage_required=100,
    )

    assert limited == path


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
def test_invalid_coverage_required_fails(
    coverage_required,
):
    path = (
        ZonePoint(x=0.0, y=0.0),
        ZonePoint(x=4.0, y=0.0),
    )

    with pytest.raises(
        ValueError,
        match="coverage_required",
    ):
        limit_zigzag_path_by_coverage(
            path,
            coverage_required,
        )
