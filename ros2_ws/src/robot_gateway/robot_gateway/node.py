"""ROS subscription only; no Agent, camera or motor initialization."""

import argparse
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from robot_gateway.config import load_config
from robot_gateway.service import Ingestor
from robot_gateway.store import Store
from robot_gateway.upload_client import HttpsUploader
from robot_gateway.worker import Worker


class GatewayNode(Node):
    def __init__(self, config, transport=None):
        super().__init__('robot_gateway')
        self._last_log = {}
        self.config = config
        self.store = Store(config)
        self.ingestor = Ingestor(config, self.store, self.log)
        self.worker = Worker(config, self.store, transport or HttpsUploader(config), self.log)
        try:
            self.worker.start()
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.subscription = self.create_subscription(
                String, '/robot_agent/step_result',
                lambda msg: self.ingestor.accept(msg.data), qos)
            self.health_timer = self.create_timer(30.0, self.health)
        except BaseException:
            self.worker.close()
            self.store.close()
            self.destroy_node()
            raise
        self.log(event='gateway_started', upload_enabled=config.upload_enabled)

    def log(self, **fields):
        # Bound repetitive input/duplicate/error logs without retaining event IDs.
        category = fields.get('event', 'unknown')
        now = time.monotonic()
        if category != 'gateway_health' and now - self._last_log.get(category, -1e9) < 1:
            return
        self._last_log[category] = now
        self.get_logger().info(json.dumps(fields, sort_keys=True, separators=(',', ':')))

    def health(self):
        self.log(event='gateway_health', queue=self.store.summary(),
                 rejected_events=self.ingestor.rejected,
                 worker_alive=self.worker.thread.is_alive())

    def close(self):
        self.destroy_subscription(self.subscription)
        self.worker.close()
        self.store.close()


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    options, ros_args = parser.parse_known_args(args)
    config = load_config(options.config)
    rclpy.init(args=ros_args)
    node = None
    try:
        node = GatewayNode(config)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
