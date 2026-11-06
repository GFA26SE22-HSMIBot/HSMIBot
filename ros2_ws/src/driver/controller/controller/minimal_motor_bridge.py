"""Standalone FULL motor bridge with safety-only TF reads and no odometry publisher."""

import json
import math
import os
import signal
import time

from controller.mecanum import MecanumChassis
from controller.navigation_gate import NavigationGate
from controller.scan_safety import ScanSafety


def one_owner(node, topic, name, subscriptions=False):
    method = (node.get_subscriptions_info_by_topic if subscriptions
              else node.get_publishers_info_by_topic)
    owners = method(topic)
    return len(owners) == 1 and owners[0].node_name == name and owners[0].node_namespace == '/'


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from ros_robot_controller_msgs.msg import MotorsState
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    def terminate(_signum, _frame):
        raise KeyboardInterrupt
    previous = signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args)
    signal.signal(signal.SIGTERM, terminate)
    node = Node('minimal_motor_bridge', enable_rosout=False, start_parameter_services=False)
    motors = node.create_publisher(MotorsState, '/full/set_motor', 1)
    status = node.create_publisher(String, '/full/motor_status', 1)
    chassis = MecanumChassis()
    try:
        max_linear_speed = float(os.environ.get('HSMIBOT_MAX_LINEAR_SPEED', '0.20'))
    except ValueError as exc:
        raise RuntimeError('HSMIBOT_MAX_LINEAR_SPEED must be numeric') from exc
    if not math.isfinite(max_linear_speed) or not 0.05 <= max_linear_speed <= 0.5:
        raise RuntimeError('HSMIBOT_MAX_LINEAR_SPEED must be in [0.05, 0.5]')
    gate = NavigationGate(lambda x, y, z: motors.publish(chassis.set_velocity(x, y, z)),
                          max_linear_speed=max_linear_speed)
    scan = ScanSafety()
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node, spin_thread=False)

    def ros_seconds():
        return node.get_clock().now().nanoseconds / 1e9

    def transforms_ready():
        try:
            # The first lookup fences the LiDAR mounting/static chain at this scan stamp.
            tf_buffer.lookup_transform('base_footprint', scan.frame, Time.from_msg(scan.stamp))
            # Humble's base_shift_correction also needs a live odom chain. A cached but
            # abandoned transform must not keep motion authorized after its publisher dies.
            odom = tf_buffer.lookup_transform('odom', 'base_footprint', Time())
            return scan.stamp_fresh(odom.header.stamp, ros_seconds())
        except Exception:
            return False

    def scan_ready():
        return scan.fresh(time.monotonic(), ros_seconds()) and transforms_ready()

    def ready():
        try:
            nodes = node.get_node_names_and_namespaces()
            # A second /scan_raw publisher could feed obstacle-free scans to this check and the Collision Monitor.
            return (nodes.count(('collision_monitor', '/')) == 1 and scan_ready() and
                    one_owner(node, '/scan_raw', 'hsmibot_sllidar') and
                    one_owner(node, '/full/execution_lease', 'robot_mqtt_gateway_full') and
                    one_owner(node, '/full/cmd_vel_smoothed', 'velocity_smoother') and
                    one_owner(node, '/full/cmd_vel_smoothed', 'collision_monitor', True) and
                    one_owner(node, '/full/cmd_vel_safe', 'collision_monitor') and
                    one_owner(node, '/full/cmd_vel_safe', 'minimal_motor_bridge', True) and
                    one_owner(node, '/full/set_motor', 'minimal_motor_bridge') and
                    one_owner(node, '/full/set_motor', 'ros_robot_controller', True))
        except Exception:
            return False

    def lease(msg):
        try:
            payload = json.loads(msg.data)
            if payload == {}:
                gate.lease(payload)
                return
            if not ready():
                gate.disarm(fault=gate.execution is not None)
                return
            gate.lease(payload)
        except (ValueError, TypeError, KeyError, OverflowError):
            gate.disarm(fault=gate.execution is not None)

    def velocity(msg):
        if not ready():
            gate.disarm(fault=gate.execution is not None)
            return
        gate.velocity(msg.linear.x, msg.linear.y, msg.angular.z,
                      (msg.linear.z, msg.angular.x, msg.angular.y))

    def tick():
        if not ready():
            gate.disarm(fault=gate.execution is not None)
        gate.tick()
        status.publish(String(data=json.dumps(dict(deadline=time.monotonic() + 0.3,
            execution=gate.execution, faulted=gate.faulted, graph_ready=ready()))))

    node.create_subscription(LaserScan, '/scan_raw',
                             lambda msg: scan.observe(msg, time.monotonic()), qos_profile_sensor_data)
    node.create_subscription(String, '/full/execution_lease', lease, 1)
    node.create_subscription(Twist, '/full/cmd_vel_safe', velocity, 1)
    node.create_timer(0.05, tick)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        gate.disarm()
        tf_listener.unregister()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGTERM, previous)


if __name__ == '__main__':
    main()
