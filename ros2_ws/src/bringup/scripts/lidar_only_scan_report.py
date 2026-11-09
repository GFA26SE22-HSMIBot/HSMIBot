"""Read-only LiDAR diagnostic: sample /scan_raw and print the driver's own fields.

Measurement only. It creates no publisher, service, timer-driven output, TF broadcast or
parameter write, never touches RF2O/EKF parameters or thresholds, and never alters,
filters or republishes scan data. Sampling is bounded and the node is always destroyed.
"""

import json
import math
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

TOPIC = '/scan_raw'
SAMPLES = 10
DEADLINE_SECONDS = 30.0


def scan_row(message):
    """The driver's raw fields plus a count of finite in-range returns; nothing is rewritten."""
    valid = 0
    for value in message.ranges:
        if math.isfinite(value) and message.range_min <= value <= message.range_max:
            valid += 1
    return {'rays': len(message.ranges), 'valid': valid,
            'angle_increment': float(message.angle_increment),
            'angle_min': float(message.angle_min),
            'angle_max': float(message.angle_max),
            'range_min': float(message.range_min),
            'range_max': float(message.range_max)}


def main():
    rows = []

    def on_scan(message):
        if len(rows) < SAMPLES:
            rows.append(scan_row(message))

    rclpy.init()
    node = rclpy.create_node('hsmibot_lidar_only_scan_report')
    try:
        node.create_subscription(LaserScan, TOPIC, on_scan, qos_profile_sensor_data)
        deadline = node.get_clock().now().nanoseconds + int(DEADLINE_SECONDS * 1e9)
        while len(rows) < SAMPLES and node.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print('SCAN_JSON=' + json.dumps(rows[:SAMPLES]))
    return 0 if len(rows) >= SAMPLES else 1


if __name__ == '__main__':
    sys.exit(main())
