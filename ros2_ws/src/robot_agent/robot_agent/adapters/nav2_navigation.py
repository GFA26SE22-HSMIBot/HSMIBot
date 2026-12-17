from __future__ import annotations

import math
import threading
import time
from typing import Any, Dict

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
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
        speed_limit_topic: str = "/speed_limit",
        server_timeout: float = 10.0,
        result_timeout: float = 300.0,
        cancel_timeout: float = 5.0,
    ) -> None:
        self._action_name = action_name
        self._speed_limit_topic = speed_limit_topic
        self._server_timeout = server_timeout
        self._result_timeout = result_timeout
        self._cancel_timeout = cancel_timeout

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

        self._speed_limit_publisher = self._node.create_publisher(
            SpeedLimit,
            self._speed_limit_topic,
            10,
        )
        self._angular_limit_applied = False
        self._parameter_clients = {}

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
        timeout_seconds: float | None = None,
        max_speed: float | None = None,
    ) -> NavigationResult:
        """Send one NavigateToPose goal and wait for its result."""
        if timeout_seconds is None:
            result_timeout = self._result_timeout
        else:
            if (
                isinstance(timeout_seconds, bool)
                or not isinstance(timeout_seconds, (int, float))
                or not math.isfinite(float(timeout_seconds))
                or timeout_seconds <= 0
            ):
                return NavigationResult(
                    success=False,
                    message=(
                        "timeout_seconds must be a positive "
                        "finite number"
                    ),
                    data={
                        "backend": "nav2",
                        "action_name": self._action_name,
                    },
                )

            result_timeout = float(timeout_seconds)

        if max_speed is not None:
            if (
                isinstance(max_speed, bool)
                or not isinstance(max_speed, (int, float))
                or not math.isfinite(float(max_speed))
                or max_speed <= 0
            ):
                return NavigationResult(
                    success=False,
                    message=(
                        "max_speed must be a positive finite number"
                    ),
                    data={
                        "backend": "nav2",
                        "action_name": self._action_name,
                    },
                )

            max_speed = float(max_speed)

        with self._goal_lock:
            active_goal = self._current_goal_handle

        if active_goal is not None:
            return NavigationResult(
                success=False,
                message=(
                    "Cannot start a new Nav2 goal while another "
                    "navigation goal is still active"
                ),
                data={
                    "backend": "nav2",
                    "action_name": self._action_name,
                    "active_goal": True,
                },
            )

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

        speed_limit_applied = max_speed is not None

        if speed_limit_applied:
            self._publish_speed_limit(max_speed)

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
            if speed_limit_applied:
                self._reset_speed_limit()

            # No goal handle was ever obtained, so Nav2 may have accepted this goal and there is
            # nothing left to cancel or watch: the state is unknown and must stay fenced.
            return NavigationResult(
                success=False,
                message="Timed out while sending Nav2 goal",
                data=dict(
                    self._result_data(
                        feedback_data,
                        started_at,
                    ),
                    goal_may_still_be_active=True,
                ),
            )

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            if speed_limit_applied:
                self._reset_speed_limit()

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
            timeout=result_timeout,
        ):
            return self._handle_navigation_timeout(
                goal_handle=goal_handle,
                result_future=result_future,
                feedback_data=feedback_data,
                started_at=started_at,
                timeout_seconds=result_timeout,
                speed_limit_applied=speed_limit_applied,
            )

        wrapped_result = result_future.result()
        status = wrapped_result.status

        self._clear_current_goal(goal_handle)

        if speed_limit_applied:
            self._reset_speed_limit()

        data = self._result_data(
            feedback_data,
            started_at,
        )

        if max_speed is not None:
            data["max_speed"] = max_speed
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

    def goal_server_ready(self):
        return self._action_client.server_is_ready()

    def has_active_goal(self) -> bool:
        """Motor authority may begin only after this adapter owns an accepted goal."""
        with self._goal_lock:
            return self._current_goal_handle is not None

    def _handle_navigation_timeout(
        self,
        goal_handle,
        result_future,
        feedback_data: Dict[str, Any],
        started_at: float,
        timeout_seconds: float,
        speed_limit_applied: bool,
    ) -> NavigationResult:
        """Cancel a timed-out goal and confirm its final state."""
        data = self._result_data(
            feedback_data,
            started_at,
        )

        data.update({
            "timeout_seconds": timeout_seconds,
            "cancel_requested": True,
            "cancel_accepted": False,
            "cancel_confirmed": False,
        })

        cancel_future = goal_handle.cancel_goal_async()

        if not self._wait_future(
            cancel_future,
            timeout=self._cancel_timeout,
        ):
            data["cancel_response_timed_out"] = True
            data["goal_may_still_be_active"] = True

            self._watch_goal_completion(
                goal_handle,
                result_future,
                speed_limit_applied,
            )

            return NavigationResult(
                success=False,
                timed_out=True,
                message=(
                    "Nav2 navigation timed out after "
                    f"{timeout_seconds:g} seconds; "
                    "timed out waiting for cancellation response"
                ),
                data=data,
            )

        cancel_response = cancel_future.result()

        cancel_accepted = bool(
            cancel_response is not None
            and cancel_response.goals_canceling
        )

        data["cancel_accepted"] = cancel_accepted

        if not cancel_accepted:
            data["goal_may_still_be_active"] = True

            self._watch_goal_completion(
                goal_handle,
                result_future,
                speed_limit_applied,
            )

            return NavigationResult(
                success=False,
                timed_out=True,
                message=(
                    "Nav2 navigation timed out after "
                    f"{timeout_seconds:g} seconds; "
                    "cancellation was not accepted"
                ),
                data=data,
            )

        if not self._wait_future(
            result_future,
            timeout=self._cancel_timeout,
        ):
            data["cancel_result_timed_out"] = True
            data["goal_may_still_be_active"] = True

            self._watch_goal_completion(
                goal_handle,
                result_future,
                speed_limit_applied,
            )

            return NavigationResult(
                success=False,
                timed_out=True,
                message=(
                    "Nav2 navigation timed out after "
                    f"{timeout_seconds:g} seconds; "
                    "cancellation was accepted but final "
                    "goal state was not confirmed"
                ),
                data=data,
            )

        wrapped_result = result_future.result()
        status = wrapped_result.status

        data["status"] = int(status)
        data["cancel_confirmed"] = (
            status == GoalStatus.STATUS_CANCELED
        )

        self._clear_current_goal(goal_handle)

        if speed_limit_applied:
            self._reset_speed_limit()

        if data["cancel_confirmed"]:
            return NavigationResult(
                success=False,
                timed_out=True,
                message=(
                    "Nav2 navigation timed out after "
                    f"{timeout_seconds:g} seconds; "
                    "cancellation confirmed"
                ),
                data=data,
            )

        status_name = self._status_name(status)

        return NavigationResult(
            success=False,
            timed_out=True,
            message=(
                "Nav2 navigation timed out after "
                f"{timeout_seconds:g} seconds; "
                "goal finished with status "
                f"{status_name} instead of CANCELED"
            ),
            data=data,
        )

    def _publish_speed_limit(
        self,
        speed_limit: float,
    ) -> None:
        """Publish one absolute translational Nav2 speed limit."""
        message = SpeedLimit()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.percentage = False
        message.speed_limit = float(speed_limit)

        self._speed_limit_publisher.publish(message)

    def set_speed_limit(self, speed_limit: float) -> None:
        """Change the absolute limit of the running goal; the goal end still resets it."""
        if (
            isinstance(speed_limit, bool)
            or not isinstance(speed_limit, (int, float))
            or not math.isfinite(float(speed_limit))
            or speed_limit <= 0
        ):
            raise ValueError("speed_limit must be a positive finite number")
        self._publish_speed_limit(float(speed_limit))

    def set_angular_limit(self, angular_limit: float) -> None:
        """Cap DWB and behavior_server rotation; 0.5 restores the Nav2 defaults."""
        if (
            isinstance(angular_limit, bool)
            or not isinstance(angular_limit, (int, float))
            or not math.isfinite(float(angular_limit))
            or not 0 < float(angular_limit) <= 0.5
        ):
            raise ValueError("angular_limit must be a finite number in (0, 0.5]")
        limit = float(angular_limit)
        self._set_parameters("/controller_server", {
            "FollowPath.max_vel_theta": limit,
            "FollowPath.min_speed_theta": min(0.2, limit),
        })
        self._set_parameters("/behavior_server", {
            "max_rotational_vel": limit,
            "min_rotational_vel": min(0.15, limit),
        })
        self._angular_limit_applied = limit < 0.5

    def _set_parameters(self, node_name: str, values: Dict[str, float]) -> None:
        from rcl_interfaces.srv import SetParameters
        from rclpy.parameter import Parameter

        client = self._parameter_clients.get(node_name)
        if client is None:
            client = self._node.create_client(SetParameters, node_name + "/set_parameters")
            self._parameter_clients[node_name] = client
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(node_name + " set_parameters is unavailable")
        request = SetParameters.Request()
        request.parameters = [
            Parameter(name, Parameter.Type.DOUBLE, value).to_parameter_msg()
            for name, value in values.items()
        ]
        future = client.call_async(request)
        if not self._wait_future(future, timeout=1.0):
            raise RuntimeError(node_name + " set_parameters timed out")
        result = future.result()
        if result is None or not all(item.successful for item in result.results):
            raise RuntimeError(node_name + " rejected angular speed parameters")

    def _reset_speed_limit(self) -> None:
        """Remove the speed limit previously applied by this adapter."""
        self._publish_speed_limit(0.0)
        if getattr(self, "_angular_limit_applied", False):
            try:
                self.set_angular_limit(0.5)
            except Exception:
                pass
            self._angular_limit_applied = False

    def _watch_goal_completion(
        self,
        goal_handle,
        result_future,
        speed_limit_applied: bool,
    ) -> None:
        """Release an uncertain timed-out goal once it finally ends."""
        def wait_and_clear() -> None:
            while not result_future.done():
                time.sleep(0.05)

            self._clear_current_goal(goal_handle)

            if speed_limit_applied:
                self._reset_speed_limit()

        thread = threading.Thread(
            target=wait_and_clear,
            name="robot-agent-nav2-goal-cleanup",
            daemon=True,
        )
        thread.start()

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
