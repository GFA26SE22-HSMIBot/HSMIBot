import pytest

from robot_agent.resolvers.endpoint import (
    EndpointPose,
    EndpointResolver,
)


def test_resolve_endpoint():
    resolver = EndpointResolver({
        "EP_LIVING_ROOM": EndpointPose(
            x=1.2,
            y=-0.5,
            yaw=1.57,
        ),
    })

    pose = resolver.resolve("EP_LIVING_ROOM")

    assert pose.x == 1.2
    assert pose.y == -0.5
    assert pose.yaw == 1.57
    assert pose.frame_id == "map"


def test_resolve_endpoint_trims_id():
    resolver = EndpointResolver({
        "EP_ROOM": EndpointPose(
            x=0.0,
            y=0.0,
            yaw=0.0,
        ),
    })

    pose = resolver.resolve("  EP_ROOM  ")

    assert pose.x == 0.0


def test_unknown_endpoint_fails():
    resolver = EndpointResolver({})

    with pytest.raises(
        ValueError,
        match="Unknown endpoint_id",
    ):
        resolver.resolve("EP_UNKNOWN")


def test_empty_endpoint_id_fails():
    resolver = EndpointResolver({})

    with pytest.raises(
        ValueError,
        match="endpoint_id must be a non-empty string",
    ):
        resolver.resolve("   ")


def test_load_endpoint_resolver_from_yaml():
    from robot_agent.resolvers.endpoint import (
        load_endpoint_resolver,
    )

    resolver = load_endpoint_resolver(
        "robot_agent/config/endpoints.yaml"
    )

    pose = resolver.resolve(
        "EP_CLASSROOM_START"
    )

    assert pose.x == -2.056
    assert pose.y == -1.790
    assert pose.yaw == 2.757
    assert pose.frame_id == "map"
