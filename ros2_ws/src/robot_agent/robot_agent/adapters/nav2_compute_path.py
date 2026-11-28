"""Nav2 ComputePathToPose client for emergency safe-point ranking (not patrol)."""

from __future__ import annotations

import math
import threading
import time
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

PathPoint = Tuple[float, float]


class Nav2ComputePathAdapter:
    """Plan-only Nav2 client; does not drive the robot."""

    def __init__(
        self,
        action_name: str = "/full/compute_path_to_pose",
        server_timeout: float = 5.0,
        result_timeout: float = 15.0,
    ) -> None:
        self._action_name = action_name
        self._server_timeout = server_timeout
        self._result_timeout = result_timeout
        self._owns_rclpy_context = False

        if not rclpy.ok():
            rclpy.init(args=None)
            self._owns_rclpy_context = True

        self._node = Node("robot_agent_nav2_compute_path")
        self._action_client = ActionClient(
            self._node,
            ComputePathToPose,
            self._action_name,
        )
        self._executor = MultiThreadedExecutor(num_threads=1)
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(
            target=self._executor.spin,
            name="robot-agent-nav2-compute-path",
            daemon=True,
        )
        self._spin_thread.start()

    def close(self) -> None:
        self._executor.shutdown()
        self._spin_thread.join(timeout=2.0)
        self._node.destroy_node()
        if self._owns_rclpy_context and rclpy.ok():
            rclpy.shutdown()

    def plan_to_pose(
        self,
        start_x: float,
        start_y: float,
        start_yaw: float,
        goal_x: float,
        goal_y: float,
        goal_yaw: float,
        frame_id: str = "map",
    ) -> Optional[List[PathPoint]]:
        if not self._action_client.wait_for_server(timeout_sec=self._server_timeout):
            return None

        goal = ComputePathToPose.Goal()
        goal.goal = _pose_stamped(frame_id, goal_x, goal_y, goal_yaw, self._node)
        goal.start = _pose_stamped(frame_id, start_x, start_y, start_yaw, self._node)
        goal.planner_id = ""
        goal.use_start = True

        send_future = self._action_client.send_goal_async(goal)
        if not _wait_future(send_future, self._server_timeout):
            return None
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return None
        result_future = handle.get_result_async()
        if not _wait_future(result_future, self._result_timeout):
            return None
        wrapped = result_future.result()
        if wrapped is None:
            return None
        path: Path = wrapped.result.path
        if not path.poses:
            return None
        return [(pose.pose.position.x, pose.pose.position.y) for pose in path.poses]


def _pose_stamped(frame_id: str, x: float, y: float, yaw: float, node: Node) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = 0.0
    half = yaw / 2.0
    pose.pose.orientation.z = math.sin(half)
    pose.pose.orientation.w = math.cos(half)
    return pose


def _wait_future(future, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.01)
    return True