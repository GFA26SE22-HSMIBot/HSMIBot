"""SIMULATION only: confirm /full/verify_localization after AMCL evidence exists."""

from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Node('sim_localization_confirm', enable_rosout=False, start_parameter_services=False,
                automatically_declare_parameters_from_overrides=True)
    client = node.create_client(SetBool, '/full/verify_localization')
    deadline = time.monotonic() + 90.0
    while time.monotonic() < deadline and rclpy.ok():
        if client.service_is_ready():
            request = SetBool.Request()
            request.data = True
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
            result = future.result()
            if result is not None and result.success:
                node.get_logger().info('SIM_LOCALIZATION_CONFIRMED %s' % result.message)
                break
            node.get_logger().info('SIM_LOCALIZATION_PENDING %s' % getattr(result, 'message', ''))
        time.sleep(1.0)
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
