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
    def __init__(self, config, transport=None, realtime_transport=None):
        super().__init__('robot_gateway')
        self._last_log = {}
        self.config = config
        self.realtime = None
        self.realtime_failure = False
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
                self.on_step_result, qos)
            self.health_timer = self.create_timer(30.0, self.health)
            if config.realtime_enabled:
                try:
                    self.realtime = self.create_realtime(config, realtime_transport)
                except Exception:
                    self.realtime_failure = True
                    self.log(event='realtime_unavailable', code='INITIALIZATION_FAILED')
        except BaseException:
            self.worker.close()
            self.store.close()
            self.destroy_node()
            raise
        self.log(event='gateway_started', upload_enabled=config.upload_enabled)

    def create_realtime(self, config, transport):
        from robot_gateway.ros_bridge import RealtimeBridge
        return RealtimeBridge(self, config, transport)

    def on_step_result(self, message):
        try:
            self.ingestor.accept(message.data)
        except Exception:
            self.log(event='media_ingestion_error', code='HANDLER_FAILED')
        finally:
            if self.realtime is not None:
                self.realtime.observe('step.result', message.data)

    def log(self, **fields):
        # Bound repetitive input/duplicate/error logs without retaining event IDs.
        category = fields.get('event', 'unknown')
        if category == 'realtime_state':
            category += ':' + fields.get('state', 'unknown')
        now = time.monotonic()
        if category != 'gateway_health' and now - self._last_log.get(category, -1e9) < 1:
            return
        self._last_log[category] = now
        self.get_logger().info(json.dumps(fields, sort_keys=True, separators=(',', ':')))

    def health(self):
        self.log(event='gateway_health', queue=self.store.summary(),
                 rejected_events=self.ingestor.rejected,
                 worker_alive=self.worker.thread.is_alive())
        if self.config.realtime_enabled:
            self.log(event='realtime_health', **(self.realtime.health() if self.realtime else
                     dict(state='DEGRADED', code='INITIALIZATION_FAILED')))

    def close(self):
        self.destroy_subscription(self.subscription)
        if self.realtime is not None:
            self.realtime.close()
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
