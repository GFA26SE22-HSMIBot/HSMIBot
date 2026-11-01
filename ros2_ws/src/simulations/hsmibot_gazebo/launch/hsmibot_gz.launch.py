"""Gazebo Fortress bring-up for HSMIBot. Does not start REAL RRC, LiDAR or Gateway.

Phase 2 terminal tests use /cmd_vel_sim. Nav2/FULL graph is a separate launch.
HSMIBOT_EXECUTION_MODE=simulation is set here so a later FULL process cannot
accidentally use the real motor graph while this sim is up.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('hsmibot_gazebo')
    urdf = os.path.join(pkg, 'urdf', 'hsmibot_sim.urdf')
    world = os.path.join(pkg, 'worlds', 'classroom.sdf')
    bridge = os.path.join(pkg, 'config', 'ros_gz_bridge.yaml')
    description = open(urdf, encoding='utf-8').read()
    use_sim_time = LaunchConfiguration('use_sim_time')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_version': '6',
            'gz_args': LaunchConfiguration('gz_args'),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('open_loop', default_value='true'),
        DeclareLaunchArgument(
            'gz_args',
            default_value='-r ' + world,
            description='Fortress args. Headless: -s -r --headless-rendering WORLD',
        ),
        SetEnvironmentVariable('HSMIBOT_EXECUTION_MODE', 'simulation'),
        gz_sim,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': use_sim_time,
                          'publish_frequency': 50.0}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'hsmibot', '-topic', 'robot_description',
                        '-x', '0.005', '-y', '0.005', '-z', '0.05']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': bridge, 'use_sim_time': use_sim_time}],
             output='screen'),
        Node(package='hsmibot_gazebo', executable='sim_tf_odom',
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='hsmibot_gazebo', executable='sim_rrc',
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='hsmibot_gazebo', executable='sim_motor_bridge',
             parameters=[{'use_sim_time': use_sim_time,
                          'open_loop': LaunchConfiguration('open_loop')}]),
        ExecuteProcess(
            cmd=['echo', 'HSMIBot Gazebo: publish Twist on /cmd_vel_sim (open_loop:=true)'],
            output='screen'),
    ])
