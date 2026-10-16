from robot_agent.world_model import MapModel
from robot_agent.world_model import WorldModelStore
from robot_agent.world_model import WorldPoint
from robot_agent.world_model import ZoneManager
from robot_agent.world_model import ZoneModel


def make_zone(
    zone_id,
    priority=0,
    boundary=None,
):
    if boundary is None:
        boundary = (
            WorldPoint(0.0, 0.0),
            WorldPoint(4.0, 0.0),
            WorldPoint(4.0, 4.0),
            WorldPoint(0.0, 4.0),
        )

    return ZoneModel(
        zone_id=zone_id,
        map_id=1,
        zone_name=str(zone_id),
        zone_type="ROOM",
        boundary=boundary,
        priority=priority,
    )


def make_manager(zones):
    store = WorldModelStore(
        map_model=MapModel(
            map_id=1,
            map_name="Test Map",
            map_version="1",
        ),
        zones=zones,
        endpoints=[],
        endpoint_groups=[],
    )

    return ZoneManager(store)


def test_find_zone_inside_and_outside():
    manager = make_manager([
        make_zone("ZONE_A"),
    ])

    inside = manager.find_zone(
        2.0,
        2.0,
    )

    outside = manager.find_zone(
        10.0,
        10.0,
    )

    assert inside.zone_id == "ZONE_A"
    assert outside is None


def test_boundary_and_vertex_are_inside():
    manager = make_manager([
        make_zone("ZONE_A"),
    ])

    boundary = manager.find_zone(
        0.0,
        2.0,
    )

    vertex = manager.find_zone(
        0.0,
        0.0,
    )

    assert boundary.zone_id == "ZONE_A"
    assert vertex.zone_id == "ZONE_A"


def test_update_pose_tracks_current_zone():
    manager = make_manager([
        make_zone("ZONE_A"),
    ])

    current = manager.update_pose(
        2.0,
        2.0,
    )

    assert current.zone_id == "ZONE_A"
    assert manager.current_zone is current

    current = manager.update_pose(
        10.0,
        10.0,
    )

    assert current is None
    assert manager.current_zone is None


def test_overlap_prefers_higher_priority():
    manager = make_manager([
        make_zone(
            "ZONE_LOW",
            priority=1,
        ),
        make_zone(
            "ZONE_HIGH",
            priority=10,
        ),
    ])

    selected = manager.find_zone(
        2.0,
        2.0,
    )

    assert selected.zone_id == "ZONE_HIGH"
    assert selected.priority == 10


def test_equal_priority_uses_deterministic_zone_id():
    manager = make_manager([
        make_zone(
            "ZONE_B",
            priority=5,
        ),
        make_zone(
            "ZONE_A",
            priority=5,
        ),
    ])

    selected = manager.find_zone(
        2.0,
        2.0,
    )

    assert selected.zone_id == "ZONE_A"


def test_concave_polygon_is_supported():
    concave = (
        WorldPoint(0.0, 0.0),
        WorldPoint(4.0, 0.0),
        WorldPoint(4.0, 4.0),
        WorldPoint(2.0, 2.0),
        WorldPoint(0.0, 4.0),
    )

    manager = make_manager([
        make_zone(
            "ZONE_CONCAVE",
            boundary=concave,
        ),
    ])

    inside = manager.find_zone(
        1.0,
        1.0,
    )

    outside_notch = manager.find_zone(
        2.0,
        3.0,
    )

    assert inside.zone_id == "ZONE_CONCAVE"
    assert outside_notch is None
