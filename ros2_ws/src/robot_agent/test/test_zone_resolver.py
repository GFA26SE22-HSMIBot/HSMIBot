import pytest

from robot_agent.resolvers.zone import (
    PatrolZone,
    ZonePoint,
    ZoneResolver,
)


def test_resolve_zone():
    resolver = ZoneResolver({
        "ZONE_CLASSROOM": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=2.0, y=0.0),
                ZonePoint(x=2.0, y=1.5),
                ZonePoint(x=0.0, y=1.5),
            ),
        ),
    })

    zone = resolver.resolve("ZONE_CLASSROOM")

    assert len(zone.polygon) == 4
    assert zone.polygon[0] == ZonePoint(x=0.0, y=0.0)
    assert zone.frame_id == "map"


def test_resolve_zone_trims_id():
    resolver = ZoneResolver({
        "ZONE_CLASSROOM": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=1.0, y=0.0),
                ZonePoint(x=0.0, y=1.0),
            ),
        ),
    })

    zone = resolver.resolve("  ZONE_CLASSROOM  ")

    assert len(zone.polygon) == 3


def test_unknown_zone_fails():
    resolver = ZoneResolver({})

    with pytest.raises(
        ValueError,
        match="Unknown zone_id",
    ):
        resolver.resolve("ZONE_UNKNOWN")


def test_empty_zone_id_fails():
    resolver = ZoneResolver({})

    with pytest.raises(
        ValueError,
        match="zone_id must be a non-empty string",
    ):
        resolver.resolve("")


def test_zone_requires_at_least_three_points():
    resolver = ZoneResolver({
        "ZONE_INVALID": PatrolZone(
            polygon=(
                ZonePoint(x=0.0, y=0.0),
                ZonePoint(x=1.0, y=0.0),
            ),
        ),
    })

    with pytest.raises(
        ValueError,
        match="at least 3 polygon points",
    ):
        resolver.resolve("ZONE_INVALID")


def test_load_zone_resolver_from_yaml(tmp_path):
    from robot_agent.resolvers.zone import load_zone_resolver

    config = tmp_path / "zones.yaml"
    config.write_text("""map_id: synthetic_unit_test
zones:
  ZONE_CLASSROOM:
    frame_id: map
    polygon:
      - {x: 0.0, y: 0.0}
      - {x: 2.0, y: 0.0}
      - {x: 2.0, y: 1.5}
      - {x: 0.0, y: 1.5}
""", encoding="utf-8")
    resolver = load_zone_resolver(str(config))

    zone = resolver.resolve(
        "ZONE_CLASSROOM"
    )

    assert len(zone.polygon) == 4
    assert zone.polygon[0].x == 0.0
    assert zone.polygon[0].y == 0.0
    assert zone.polygon[2].x == 2.0
    assert zone.polygon[2].y == 1.5
    assert zone.frame_id == "map"
