import json
from types import SimpleNamespace

import pytest
import rclpy
from tf2_ros import TransformException

import robot_agent.agent_node as agent_node_module


class FakeNavigation:
    """Minimal navigation backend for zone-tracking tests."""

    def close(self):
        """Close the fake backend."""
        return None


class FakePublisher:
    """Capture published ROS messages."""

    def __init__(self):
        self.messages = []

    def publish(self, message):
        """Capture one message."""
        self.messages.append(message)


class FakeTFBuffer:
    """Return one controlled transform or TF error."""

    def __init__(
        self,
        transform=None,
        error=None,
    ):
        self.transform = transform
        self.error = error

    def lookup_transform(
        self,
        *args,
        **kwargs,
    ):
        """Return the configured TF result."""
        if self.error is not None:
            raise self.error

        return self.transform


def make_transform(
    x,
    y,
):
    """Create the transform subset used by RobotAgentNode."""
    return SimpleNamespace(
        transform=SimpleNamespace(
            translation=SimpleNamespace(
                x=x,
                y=y,
            )
        )
    )


@pytest.fixture
def zone_tracking_node(
    monkeypatch,
):
    """Create a RobotAgentNode without a live TF listener."""
    if rclpy.ok():
        rclpy.shutdown()

    rclpy.init(args=None)

    navigation = FakeNavigation()

    monkeypatch.setattr(
        agent_node_module,
        "Nav2NavigationAdapter",
        lambda: navigation,
    )

    monkeypatch.setattr(
        agent_node_module,
        "TransformListener",
        lambda *args, **kwargs: object(),
    )

    node = agent_node_module.RobotAgentNode()
    publisher = FakePublisher()

    node._current_zone_publisher = publisher

    yield node, publisher

    node.close()
    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


def test_zone_tracking_publishes_inside_zone(
    zone_tracking_node,
):
    node, publisher = zone_tracking_node

    x = -2.056
    y = -1.790

    expected_zone = node._zone_manager.find_zone(
        x=x,
        y=y,
    )

    assert expected_zone is not None

    node._tf_buffer = FakeTFBuffer(
        transform=make_transform(
            x=x,
            y=y,
        )
    )

    node._update_current_zone()

    assert (
        node._zone_manager.current_zone
        is expected_zone
    )
    assert len(publisher.messages) == 1

    payload = json.loads(
        publisher.messages[0].data
    )

    assert payload["map_id"] == (
        node._world_model_store.map.map_id
    )
    assert payload["zone_id"] == (
        expected_zone.zone_id
    )
    assert payload["zone_name"] == (
        expected_zone.zone_name
    )
    assert payload["x"] == pytest.approx(x)
    assert payload["y"] == pytest.approx(y)


def test_zone_tracking_publishes_null_outside(
    zone_tracking_node,
):
    node, publisher = zone_tracking_node

    node._tf_buffer = FakeTFBuffer(
        transform=make_transform(
            x=1000.0,
            y=1000.0,
        )
    )

    node._update_current_zone()

    assert node._zone_manager.current_zone is None

    payload = json.loads(
        publisher.messages[0].data
    )

    assert payload["zone_id"] is None
    assert payload["zone_name"] is None


def test_zone_tracking_ignores_unavailable_tf(
    zone_tracking_node,
):
    node, publisher = zone_tracking_node

    node._tf_buffer = FakeTFBuffer(
        error=TransformException(
            "transform unavailable"
        )
    )

    node._update_current_zone()

    assert publisher.messages == []
    assert node._zone_manager.current_zone is None
