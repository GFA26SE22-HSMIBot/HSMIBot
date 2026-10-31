"""Simulation stand-in for ros_robot_controller: consumes /full/set_motor.

Does not open RRC serial. Converts motor RPS to Gazebo joint velocity commands.
Node name is sim_rrc so REAL graph_ready() never mistakes this for hardware.
"""

from __future__ import annotations

import math

from hsmibot_gazebo.mecanum_kinematics import JOINTS


def rps_to_rad_s(rps: float) -> float:
    return float(rps) * 2.0 * math.pi


def motor_commands(message) -> dict[str, float]:
    commands = {name: 0.0 for name in JOINTS}
    for item in message.data:
        if 1 <= item.id <= 4:
            commands[JOINTS[item.id - 1]] = rps_to_rad_s(item.rps)
    return commands


def main(args=None) -> None:
    import rclpy
    from rclpy.node import Node
    from ros_robot_controller_msgs.msg import MotorsState
    from std_msgs.msg import Float64

    rclpy.init(args=args)
    node = Node('sim_rrc', enable_rosout=False, start_parameter_services=False)
    publishers = {
        name: node.create_publisher(Float64, f'/hsmibot/joints/{name}/cmd_vel', 1)
        for name in JOINTS
    }

    def on_motors(message: MotorsState) -> None:
        for name, velocity in motor_commands(message).items():
            publishers[name].publish(Float64(data=velocity))

    node.create_subscription(MotorsState, '/full/set_motor', on_motors, 1)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
