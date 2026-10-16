import json

import pytest
import rclpy
from std_msgs.msg import String

import robot_agent.agent_node as agent_node_module
from robot_agent.adapters.navigation import NavigationResult
from robot_agent.models import StepStatus


class FakeNavigation:
    """Fake navigation backend for RobotAgentNode tests."""

    def __init__(self):
        self.move_calls = 0
        self.cancel_calls = 0
        self.closed = False

    def move_to_point(
        self,
        x,
        y,
        yaw,
        frame_id="map",
    ):
        self.move_calls += 1

        return NavigationResult(
            success=True,
            message="Fake navigation completed",
            data={"backend": "fake"},
        )

    def cancel_current_goal(self):
        self.cancel_calls += 1

        return NavigationResult(
            success=True,
            message="Fake cancel accepted",
            data={"backend": "fake"},
        )

    def close(self):
        self.closed = True


def make_message(payload):
    message = String()
    message.data = json.dumps(payload)
    return message


@pytest.fixture
def robot_agent_node(monkeypatch):
    if rclpy.ok():
        rclpy.shutdown()

    rclpy.init(args=None)

    navigation = FakeNavigation()

    monkeypatch.setattr(
        agent_node_module,
        "Nav2NavigationAdapter",
        lambda: navigation,
    )

    node = agent_node_module.RobotAgentNode()

    yield node, navigation

    node.close()
    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


def test_busy_step_is_rejected(
    robot_agent_node,
    monkeypatch,
):
    node, navigation = robot_agent_node
    published = []

    monkeypatch.setattr(
        node,
        "_publish_result",
        lambda workflow_id, result: published.append(
            (workflow_id, result)
        ),
    )

    with node._state_lock:
        node._active_workflow_id = "workflow-active"
        node._active_step_id = "active-001"

    node._request_callback(
        make_message({
            "workflow_id": "workflow-new",
            "step_id": "new-001",
            "type": "NAVIGATE",
            "action": "MOVE_TO_POINT",
            "params": {
                "x": 1.0,
                "y": 2.0,
                "yaw": 0.0,
            },
        })
    )

    assert len(published) == 1

    workflow_id, result = published[0]

    assert workflow_id == "workflow-new"
    assert result.status == StepStatus.FAILED
    assert "busy executing step 'active-001'" in result.error
    assert navigation.move_calls == 0


def test_duplicate_step_is_rejected(
    robot_agent_node,
    monkeypatch,
):
    node, navigation = robot_agent_node
    published = []

    monkeypatch.setattr(
        node,
        "_publish_result",
        lambda workflow_id, result: published.append(
            (workflow_id, result)
        ),
    )

    with node._state_lock:
        node._completed_steps["workflow-001"] = {
            "step-001"
        }

    node._request_callback(
        make_message({
            "workflow_id": "workflow-001",
            "step_id": "step-001",
            "type": "NAVIGATE",
            "action": "MOVE_TO_POINT",
            "params": {
                "x": 1.0,
                "y": 2.0,
                "yaw": 0.0,
            },
        })
    )

    assert len(published) == 1

    workflow_id, result = published[0]

    assert workflow_id == "workflow-001"
    assert result.status == StepStatus.FAILED
    assert "already completed" in result.error
    assert navigation.move_calls == 0


def test_matching_cancel_calls_navigation(
    robot_agent_node,
    monkeypatch,
):
    node, navigation = robot_agent_node
    published = []

    monkeypatch.setattr(
        node,
        "_publish_cancel_result",
        lambda **kwargs: published.append(kwargs),
    )

    with node._state_lock:
        node._active_workflow_id = "workflow-001"
        node._active_step_id = "step-001"

    node._cancel_callback(
        make_message({
            "workflow_id": "workflow-001",
            "step_id": "step-001",
        })
    )

    assert navigation.cancel_calls == 1
    assert len(published) == 1
    assert published[0]["workflow_id"] == "workflow-001"
    assert published[0]["step_id"] == "step-001"
    assert published[0]["success"] is True
    assert published[0]["message"] == "Fake cancel accepted"


def test_step_clears_active_before_publishing(
    robot_agent_node,
    monkeypatch,
):
    node, _ = robot_agent_node
    observed = []

    request = agent_node_module.StepRequest(
        step_id="sense-lifecycle-001",
        step_type="SENSE_AND_DETECT",
        action="READ_ENVIRONMENT",
        params={"sensors": ["SMOKE"]},
    )

    workflow_id = "wf-lifecycle-001"

    with node._state_lock:
        node._active_step_id = request.step_id
        node._active_workflow_id = workflow_id

    monkeypatch.setattr(
        node._dispatcher,
        "dispatch",
        lambda request, context:
            agent_node_module.StepResult.success(
                request.step_id,
                {"smoke": 100},
            ),
    )

    def capture_result(workflow_id, result):
        with node._state_lock:
            observed.append({
                "workflow_id": workflow_id,
                "status": result.status.value,
                "active_step_id": node._active_step_id,
                "completed": (
                    result.step_id
                    in node._completed_steps.get(
                        workflow_id,
                        set(),
                    )
                ),
            })

    monkeypatch.setattr(
        node,
        "_publish_result",
        capture_result,
    )

    node._execute_step(workflow_id, request)

    assert len(observed) == 1
    assert observed[0]["status"] == "SUCCEEDED"
    assert observed[0]["active_step_id"] is None
    assert observed[0]["completed"] is True
