"""FULL motor lease/gate for simulation. Same NavigationGate as the real bridge.

open_loop:=true (Phase 2 terminal tests) follows /cmd_vel_sim without a lease.
open_loop:=false follows /full/cmd_vel_safe and the FULL lease, like the Pi.
"""

from __future__ import annotations

import json
import time

from controller.mecanum import MecanumChassis
from controller.navigation_gate import NavigationGate
from controller.scan_safety import ScanSafety


def one_owner(node, topic, name, subscriptions=False):
    method = (node.get_subscriptions_info_by_topic if subscriptions
              else node.get_publishers_info_by_topic)
    owners = method(topic)
    return len(owners) == 1 and owners[0].node_name == name and owners[0].node_namespace == '/'


def main(args=None) -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from ros_robot_controller_msgs.msg import MotorsState
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=args)
    node = Node('sim_motor_bridge', enable_rosout=False, start_parameter_services=False)
    node.declare_parameter('open_loop', True)
    open_loop = str(node.get_parameter('open_loop').value).lower() in ('true', '1', 'yes')
    from geometry_msgs.msg import Twist
    motors = node.create_publisher(MotorsState, '/full/set_motor', 1)
    body = node.create_publisher(Twist, '/hsmibot/body_cmd_vel', 1)
    status = node.create_publisher(String, '/full/motor_status', 1)
    chassis = MecanumChassis()

    def send(x, y, z):
        motors.publish(chassis.set_velocity(x, y, z))
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = float(x), float(y), float(z)
        body.publish(twist)

    gate = NavigationGate(send)
    scan = tf_buffer = tf_listener = None
    if not open_loop:
        scan = ScanSafety()
        tf_buffer = Buffer()
        tf_listener = TransformListener(tf_buffer, node, spin_thread=False)

    def ros_seconds():
        return node.get_clock().now().nanoseconds / 1e9

    def transforms_ready():
        try:
            tf_buffer.lookup_transform('base_footprint', scan.frame, Time.from_msg(scan.stamp))
            odom = tf_buffer.lookup_transform('odom', 'base_footprint', Time())
            return scan.stamp_fresh(odom.header.stamp, ros_seconds())
        except Exception:
            return False

    def ready():
        if open_loop:
            return True
        try:
            nodes = node.get_node_names_and_namespaces()
            return (nodes.count(('collision_monitor', '/')) == 1 and
                    scan.fresh(time.monotonic(), ros_seconds()) and transforms_ready() and
                    one_owner(node, '/full/execution_lease', 'robot_mqtt_gateway_full') and
                    one_owner(node, '/full/cmd_vel_smoothed', 'velocity_smoother') and
                    one_owner(node, '/full/cmd_vel_smoothed', 'collision_monitor', True) and
                    one_owner(node, '/full/cmd_vel_safe', 'collision_monitor') and
                    one_owner(node, '/full/cmd_vel_safe', 'sim_motor_bridge', True) and
                    one_owner(node, '/full/set_motor', 'sim_motor_bridge') and
                    one_owner(node, '/full/set_motor', 'sim_rrc', True))
        except Exception:
            return False

    def lease(msg):
        if open_loop:
            return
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

    def velocity_full(msg):
        if not ready():
            gate.disarm(fault=gate.execution is not None)
            return
        gate.velocity(msg.linear.x, msg.linear.y, msg.angular.z,
                      (msg.linear.z, msg.angular.x, msg.angular.y))

    def velocity_open(msg):
        send(msg.linear.x, msg.linear.y, msg.angular.z)

    def tick():
        if open_loop:
            status.publish(String(data=json.dumps(dict(
                deadline=time.monotonic() + 0.3, execution=None, faulted=False, graph_ready=True))))
            return
        if not ready():
            gate.disarm(fault=gate.execution is not None)
        gate.tick()
        status.publish(String(data=json.dumps(dict(
            deadline=time.monotonic() + 0.3, execution=gate.execution,
            faulted=gate.faulted, graph_ready=ready()))))

    if open_loop:
        node.create_subscription(Twist, '/cmd_vel_sim', velocity_open, 1)
    else:
        node.create_subscription(LaserScan, '/scan_raw',
                                 lambda msg: scan.observe(msg, time.monotonic()), qos_profile_sensor_data)
        node.create_subscription(String, '/full/execution_lease', lease, 1)
        node.create_subscription(Twist, '/full/cmd_vel_safe', velocity_full, 1)
    node.create_timer(0.05, tick)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        gate.disarm()
        if tf_listener is not None:
            tf_listener.unregister()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
