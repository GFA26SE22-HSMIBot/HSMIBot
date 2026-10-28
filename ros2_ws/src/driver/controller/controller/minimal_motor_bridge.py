"""Standalone FULL motor bridge. No odometry, TF or legacy controller imports."""

import json
import signal
import time

from controller.mecanum import MecanumChassis
from controller.navigation_gate import NavigationGate


def one_owner(node, topic, name, subscriptions=False):
    method = (node.get_subscriptions_info_by_topic if subscriptions
              else node.get_publishers_info_by_topic)
    owners = method(topic)
    return len(owners) == 1 and owners[0].node_name == name and owners[0].node_namespace == '/'


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from ros_robot_controller_msgs.msg import MotorsState
    from std_msgs.msg import String

    def terminate(_signum, _frame):
        raise KeyboardInterrupt
    previous = signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args)
    signal.signal(signal.SIGTERM, terminate)
    node = Node('minimal_motor_bridge', enable_rosout=False, start_parameter_services=False)
    motors = node.create_publisher(MotorsState, '/full/set_motor', 1)
    status = node.create_publisher(String, '/full/motor_status', 1)
    chassis = MecanumChassis()
    gate = NavigationGate(lambda x, y, z: motors.publish(chassis.set_velocity(x, y, z)))

    def ready():
        try:
            return (one_owner(node, '/full/execution_lease', 'robot_mqtt_gateway_full') and
                    one_owner(node, '/full/cmd_vel_smoothed', 'velocity_smoother') and
                    one_owner(node, '/full/set_motor', 'minimal_motor_bridge') and
                    one_owner(node, '/full/set_motor', 'ros_robot_controller', True))
        except Exception:
            return False

    def lease(msg):
        try:
            if not ready():
                gate.disarm(fault=gate.execution is not None)
                return
            gate.lease(json.loads(msg.data))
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

    node.create_subscription(String, '/full/execution_lease', lease, 1)
    node.create_subscription(Twist, '/full/cmd_vel_smoothed', velocity, 1)
    node.create_timer(0.05, tick)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        gate.disarm()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGTERM, previous)


if __name__ == '__main__':
    main()
