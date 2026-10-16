import pytest

from robot_agent.world_model import EndpointGroupMember
from robot_agent.world_model import EndpointGroupModel
from robot_agent.world_model import EndpointModel
from robot_agent.world_model import MapModel
from robot_agent.world_model import WorldModelStore
from robot_agent.world_model import load_world_model


def test_load_project_world_model_fixture():
    store = load_world_model(
        "config/world_model.json"
    )

    assert store.map.map_id == "map_classroom_2"
    assert store.map.frame_id == "map"

    assert len(store.zones) == 2
    assert len(store.endpoints) == 2
    assert len(store.endpoint_groups) == 1

    endpoint = store.get_endpoint(
        "EP_CLASSROOM_START"
    )

    assert endpoint.position_x == pytest.approx(
        -2.056
    )
    assert endpoint.position_y == pytest.approx(
        -1.79
    )
    assert endpoint.orientation == pytest.approx(
        2.757
    )

    resolved = store.resolve_endpoint_group(
        "TEST_GROUP_CLASSROOM_01"
    )

    resolved_ids = [
        item.endpoint_id
        for item in resolved
    ]

    assert resolved_ids == [
        "EP_CLASSROOM_START",
        "TEST_EP_DOCK_01",
    ]


def test_numeric_id_supports_int_and_string_lookup():
    endpoint = EndpointModel(
        endpoint_id=25,
        map_id=10,
        endpoint_name="Kitchen Center",
        endpoint_type="NAVIGATION",
        position_x=1.0,
        position_y=2.0,
        orientation=0.0,
        tolerance=0.2,
    )

    store = WorldModelStore(
        map_model=MapModel(
            map_id=10,
            map_name="Floor 1",
            map_version="1",
        ),
        zones=[],
        endpoints=[endpoint],
        endpoint_groups=[],
    )

    assert store.get_endpoint(25) is endpoint
    assert store.get_endpoint("25") is endpoint


def test_broken_endpoint_group_reference_is_rejected():
    group = EndpointGroupModel(
        endpoint_group_id=50,
        map_id=10,
        group_name="Broken Patrol",
        group_type="PATROL",
        members=(
            EndpointGroupMember(
                endpoint_id=999,
                sequence_no=1,
            ),
        ),
    )

    with pytest.raises(
        ValueError,
        match="Unknown endpoint_id '999'",
    ):
        WorldModelStore(
            map_model=MapModel(
                map_id=10,
                map_name="Floor 1",
                map_version="1",
            ),
            zones=[],
            endpoints=[],
            endpoint_groups=[group],
        )
