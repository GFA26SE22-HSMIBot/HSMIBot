"""Launch only the Gateway; never launch the Robot Agent or hardware."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('robot_gateway'),
                           'config', 'gateway.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default),
        Node(package='robot_gateway', executable='robot_gateway_node',
             arguments=['--config', LaunchConfiguration('config')], output='screen'),
    ])
