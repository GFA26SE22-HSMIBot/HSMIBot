"""Standalone FULL motor bridge with safety-only TF reads and no odometry publisher."""

import json
import math
import os
import signal
import time

from controller.navigation_gate import NavigationGate
from controller.scan_safety import ScanSafety


def one_owner(node, topic, name, subscriptions=False):
    method = (node.get_subscriptions_info_by_topic if subscriptions
              else node.get_publishers_info_by_topic)
    owners = method(topic)
    return len(owners) == 1 and owners[0].node_name == name and owners[0].node_namespace == '/'


def bridge_readiness(node, scan, tf_buffer, ros_now, monotonic_now, time_type):
    """Return readiness plus one actionable failure reason; never relax a safety gate."""
    try:
        nodes = node.get_node_names_and_namespaces()
        if nodes.count(('collision_monitor', '/')) != 1:
            return False, 'COLLISION_MONITOR_NODE_MISMATCH'
        checks = (
            ('/scan_raw', 'hsmibot_sllidar', False),
            ('/full/execution_lease', 'robot_mqtt_gateway_full', False),
            ('/full/cmd_vel_smoothed', 'velocity_smoother', False),
            ('/full/cmd_vel_smoothed', 'collision_monitor', True),
            ('/full/cmd_vel_safe', 'collision_monitor', False),
            ('/full/cmd_vel_safe', 'minimal_motor_bridge', True),
            ('/full/set_motor', 'minimal_motor_bridge', False),
            ('/full/set_motor', 'ros_robot_controller', True),
        )
        for topic, owner, subscriptions in checks:
            if not one_owner(node, topic, owner, subscriptions):
                endpoint = 'subscriber' if subscriptions else 'publisher'
                return False, 'TOPIC_OWNERSHIP_MISMATCH topic=%s endpoint=%s expected=%s' % (
                    topic, endpoint, owner)
    except Exception as exc:
        return False, 'ROS_GRAPH_UNAVAILABLE error=%s' % type(exc).__name__

    scan_reason = scan.unready_reason(monotonic_now, ros_now)
    if scan_reason is not None:
        return False, scan_reason
    try:
        tf_buffer.lookup_transform('base_footprint', scan.frame, time_type.from_msg(scan.stamp))
    except Exception as exc:
        detail = ' '.join(str(exc).split())[:160]
        return False, 'SCAN_TF_UNAVAILABLE error=%s detail=%s' % (type(exc).__name__, detail)
    try:
        odom = tf_buffer.lookup_transform('odom', 'base_footprint', time_type())
    except Exception as exc:
        detail = ' '.join(str(exc).split())[:160]
        return False, 'ODOM_TF_UNAVAILABLE error=%s detail=%s' % (type(exc).__name__, detail)
    seconds = scan._seconds(odom.header.stamp)
    if seconds is None or not math.isfinite(ros_now) or seconds <= 0:
        return False, 'ODOM_TF_STAMP_INVALID'
    age = ros_now - seconds
    if age < -scan.FUTURE_TOLERANCE:
        return False, 'ODOM_TF_STAMP_FUTURE age=%.3fs tolerance=%.3fs' % (age, scan.FUTURE_TOLERANCE)
    if age > scan.SOURCE_TIMEOUT:
        return False, 'ODOM_TF_STALE age=%.3fs limit=%.3fs' % (age, scan.SOURCE_TIMEOUT)
    return True, None


def shutdown_gate(gate, runtime_active, logger):
    """Disarm without publishing into an invalid ROS context; the RRC watchdog remains the final stop."""
    if not runtime_active:
        gate.disarm(send=False)
        return
    try:
        gate.disarm()
    except Exception as exc:
        safe_warning(logger, 'Motor Bridge zero publish failed during shutdown (%s); watchdog remains armed' %
                     type(exc).__name__)
        gate.disarm(send=False)


def safe_warning(logger, message):
    """Shutdown diagnostics must not raise through an already-invalid ROS context."""
    try:
        logger.warning(message)
    except Exception:
        pass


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
    from controller.mecanum import MecanumChassis

    def terminate(_signum, _frame):
        raise KeyboardInterrupt
    previous = signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args)
    signal.signal(signal.SIGTERM, terminate)
    node = Node('minimal_motor_bridge', enable_rosout=False, start_parameter_services=False)
    logger = node.get_logger()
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
                          max_linear_speed=max_linear_speed,
                          on_fault=lambda reason: logger.error(
                              'MOTOR_BRIDGE_FAULT_LATCHED reason=' + reason))
    scan = ScanSafety()
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node, spin_thread=False)

    def ros_seconds():
        return node.get_clock().now().nanoseconds / 1e9

    def readiness():
        return bridge_readiness(node, scan, tf_buffer, ros_seconds(), time.monotonic(), Time)

    def lease(msg):
        try:
            graph_ready, reason = readiness()
            if not graph_ready:
                gate.not_ready(reason)
                return
            gate.lease(json.loads(msg.data))
        except (ValueError, TypeError, KeyError, OverflowError):
            gate.disarm(fault=gate.execution is not None, reason='INVALID_LEASE_PAYLOAD')

    def velocity(msg):
        graph_ready, reason = readiness()
        if not graph_ready:
            gate.not_ready(reason)
            return
        gate.velocity(msg.linear.x, msg.linear.y, msg.angular.z,
                      (msg.linear.z, msg.angular.x, msg.angular.y))

    def tick():
        graph_ready, reason = readiness()
        if not graph_ready:
            gate.not_ready(reason)
        elif gate.faulted and gate.execution is None:
            # A prior Mission fault must not require robot-down: once sensors are
            # fresh again the next Backend Mission can arm without a relaunch.
            gate.clear_fault()
        gate.tick()
        status.publish(String(data=json.dumps(dict(deadline=time.monotonic() + 0.3,
            execution=gate.execution, faulted=gate.faulted, graph_ready=graph_ready,
            fault_reason=gate.fault_reason, readiness_reason=reason))))

    node.create_subscription(LaserScan, '/scan_raw',
                             lambda msg: scan.observe(msg, time.monotonic()), qos_profile_sensor_data)
    # Deeper than one so a release ('{}') is not overwritten by the next lease before this callback runs.
    node.create_subscription(String, '/full/execution_lease', lease, 10)
    node.create_subscription(Twist, '/full/cmd_vel_safe', velocity, 1)
    node.create_timer(0.05, tick)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        runtime_active = rclpy.ok()
        shutdown_gate(gate, runtime_active, logger)
        try:
            tf_listener.unregister()
        except Exception as exc:
            safe_warning(logger, 'TF listener cleanup failed during shutdown (%s)' % type(exc).__name__)
        try:
            node.destroy_node()
        except Exception as exc:
            safe_warning(logger, 'ROS node cleanup failed during shutdown (%s)' % type(exc).__name__)
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGTERM, previous)


if __name__ == '__main__':
    main()
