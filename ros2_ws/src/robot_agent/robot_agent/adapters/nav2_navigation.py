from __future__ import annotations

import math
import threading
import time
from typing import Any, Dict

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from robot_agent.adapters.navigation import (
    NavigationAdapter,
    NavigationResult,
)


class Nav2NavigationAdapter(NavigationAdapter):
    """Navigation backend using Nav2 NavigateToPose action."""

    def __init__(
        self,
        action_name: str = "/navigate_to_pose",
        server_timeout: float = 10.0,
        result_timeout: float = 300.0,
    ) -> None:
        self._action_name = action_name
        self._server_timeout = server_timeout
        self._result_timeout = result_timeout

        self._goal_lock = threading.Lock()
        self._current_goal_handle = None

        self._owns_rclpy_context = False

        if not rclpy.ok():
            rclpy.init(args=None)
            self._owns_rclpy_context = True

        self._node = Node("robot_agent_nav2_adapter")

        self._action_client = ActionClient(
            self._node,
            NavigateToPose,
            self._action_name,
        )

        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self._node)

        self._spin_thread = threading.Thread(
            target=self._executor.spin,
            name="robot-agent-nav2-executor",
            daemon=True,
        )
        self._spin_thread.start()

    def move_to_point(
        self,
        x: float,
        y: float,
        yaw: float,
        frame_id: str = "map",
    ) -> NavigationResult:
        """Send one NavigateToPose goal and wait for its result."""
        if not self._action_client.wait_for_server(
            timeout_sec=self._server_timeout
        ):
            return NavigationResult(
                success=False,
                message=(
                    f"Nav2 action server '{self._action_name}' "
                    "is not available"
                ),
                data={
                    "backend": "nav2",
                    "action_name": self._action_name,
                },
            )

        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self._node.get_clock().now().to_msg()

        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0

        half_yaw = yaw / 2.0
        goal.pose.pose.orientation.x = 0.0
        goal.pose.pose.orientation.y = 0.0
        goal.pose.pose.orientation.z = math.sin(half_yaw)
        goal.pose.pose.orientation.w = math.cos(half_yaw)

        feedback_data: Dict[str, Any] = {}
        feedback_lock = threading.Lock()

        def feedback_callback(feedback_msg) -> None:
            feedback = feedback_msg.feedback

            with feedback_lock:
                feedback_data["distance_remaining"] = float(
                    feedback.distance_remaining
                )
                feedback_data["number_of_recoveries"] = int(
                    feedback.number_of_recoveries
                )
                feedback_data["navigation_time_sec"] = (
                    float(feedback.navigation_time.sec)
                    + float(feedback.navigation_time.nanosec) / 1e9
                )

        started_at = time.monotonic()

        send_future = self._action_client.send_goal_async(
            goal,
            feedback_callback=feedback_callback,
        )

        if not self._wait_future(
            send_future,
            timeout=self._server_timeout,
        ):
            return NavigationResult(
                success=False,
                message="Timed out while sending Nav2 goal",
                data=self._result_data(
                    feedback_data,
                    started_at,
                ),
            )

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            return NavigationResult(
                success=False,
                message="Nav2 goal was rejected",
                data=self._result_data(
                    feedback_data,
                    started_at,
                ),
            )

        with self._goal_lock:
            self._current_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()

        if not self._wait_future(
            result_future,
            timeout=self._result_timeout,
        ):
            goal_handle.cancel_goal_async()
            self._clear_current_goal(goal_handle)

            return NavigationResult(
                success=False,
                message="Timed out waiting for Nav2 navigation result",
                data=self._result_data(
                    feedback_data,
                    started_at,
                ),
            )

        wrapped_result = result_future.result()
        status = wrapped_result.status

        self._clear_current_goal(goal_handle)

        data = self._result_data(
            feedback_data,
            started_at,
        )
        data["status"] = int(status)

        if status == GoalStatus.STATUS_SUCCEEDED:
            return NavigationResult(
                success=True,
                message="Nav2 goal reached",
                data=data,
            )

        if status == GoalStatus.STATUS_CANCELED:
            return NavigationResult(
                success=False,
                canceled=True,
                message="Nav2 navigation canceled",
                data=data,
            )

        status_name = self._status_name(status)

        return NavigationResult(
            success=False,
            message=f"Nav2 navigation finished with status {status_name}",
            data=data,
        )

    def cancel_current_goal(
        self,
        timeout: float = 5.0,
    ) -> NavigationResult:
        """Request cancellation of the currently active Nav2 goal."""
        with self._goal_lock:
            goal_handle = self._current_goal_handle

        if goal_handle is None:
            return NavigationResult(
                success=False,
                message="No active Nav2 goal to cancel",
                data={
                    "backend": "nav2",
                    "action_name": self._action_name,
                },
            )

        cancel_future = goal_handle.cancel_goal_async()

        if not self._wait_future(
            cancel_future,
            timeout=timeout,
        ):
            return NavigationResult(
                success=False,
                message="Timed out while canceling Nav2 goal",
                data={
                    "backend": "nav2",
                    "action_name": self._action_name,
                },
            )

        cancel_response = cancel_future.result()

        if not cancel_response.goals_canceling:
            return NavigationResult(
                success=False,
                message="Nav2 goal could not be canceled",
                data={
                    "backend": "nav2",
                    "action_name": self._action_name,
                },
            )

        return NavigationResult(
            success=True,
            message="Nav2 cancel request accepted",
            data={
                "backend": "nav2",
                "action_name": self._action_name,
                "goals_canceling": len(
                    cancel_response.goals_canceling
                ),
            },
        )

    def _clear_current_goal(self, goal_handle) -> None:
        with self._goal_lock:
            if self._current_goal_handle is goal_handle:
                self._current_goal_handle = None

    def close(self) -> None:
        """Stop executor and release ROS resources."""
        self._executor.shutdown()
        self._spin_thread.join(timeout=2.0)

        self._node.destroy_node()

        if self._owns_rclpy_context and rclpy.ok():
            rclpy.shutdown()

    @staticmethod
    def _wait_future(future, timeout: float) -> bool:
        deadline = time.monotonic() + timeout

        while not future.done():
            if time.monotonic() >= deadline:
                return False

            time.sleep(0.01)

        return True

    def _result_data(
        self,
        feedback_data: Dict[str, Any],
        started_at: float,
    ) -> Dict[str, Any]:
        with_data = dict(feedback_data)

        with_data.update({
            "backend": "nav2",
            "action_name": self._action_name,
            "elapsed_sec": time.monotonic() - started_at,
        })

        return with_data

    @staticmethod
    def _status_name(status: int) -> str:
        names = {
            GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
            GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
            GoalStatus.STATUS_EXECUTING: "EXECUTING",
            GoalStatus.STATUS_CANCELING: "CANCELING",
            GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
            GoalStatus.STATUS_CANCELED: "CANCELED",
            GoalStatus.STATUS_ABORTED: "ABORTED",
        }

        return names.get(status, str(status))
