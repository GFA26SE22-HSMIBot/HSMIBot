"""Run only on an explicitly isolated ROS domain, with synthetic results."""

import json
import os
import time

import pytest


def test_synthetic_result_topic(config, capture):
    if os.environ.get('ROBOT_GATEWAY_ISOLATED_TEST') != '1':
        pytest.skip('requires explicit isolated ROS environment')
    assert os.environ.get('ROS_DOMAIN_ID') == '199'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    rclpy = pytest.importorskip('rclpy')
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from robot_gateway.node import GatewayNode

    rclpy.init()
    gateway = GatewayNode(config)
    publisher_node = Node('gateway_synthetic_result_publisher')
    publisher = publisher_node.create_publisher(String, '/robot_agent/step_result', 10)
    executor = SingleThreadedExecutor()
    executor.add_node(gateway)
    executor.add_node(publisher_node)
    try:
        deadline = time.monotonic() + 5
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        assert publisher.get_subscription_count() == 1
        message = String(data=json.dumps(capture()))
        publisher.publish(message)
        while gateway.ingestor.accepted == 0 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        assert gateway.store.summary()['PENDING'] == 1
        assert gateway.ingestor.accepted == 1
        assert not config.upload_enabled
    finally:
        executor.shutdown()
        publisher_node.destroy_node()
        gateway.close()
        gateway.destroy_node()
        rclpy.shutdown()
