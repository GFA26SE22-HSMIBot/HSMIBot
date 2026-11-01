"""Optional Nav2 overlay on the Gazebo bring-up. Keeps /full/navigate_to_pose.

Does not start REAL RRC. Sets use_sim_time true on the registered-map launch.
open_loop must be false so sim_motor_bridge follows the FULL lease graph.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _ros_ws():
    override = os.environ.get('HSMIBOT_ROS_ROOT')
    if override:
        return override
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / 'src/navigation/config/active-map.json').is_file():
            return str(parent)
    return '/home/ubuntu/ros2_ws'


def generate_launch_description():
    gazebo = os.path.join(get_package_share_directory('hsmibot_gazebo'), 'launch', 'hsmibot_gz.launch.py')
    ws = _ros_ws()
    nav2 = os.path.join(get_package_share_directory('navigation'), 'launch', 'hsmibot_registered_map.launch.py')
    source_nav2 = Path(ws) / 'src/navigation/launch/hsmibot_registered_map.launch.py'
    if source_nav2.is_file():
        nav2 = str(source_nav2)
    from hsmibot_gazebo.sim_files import materialize_start_pose
    pose = str(materialize_start_pose(
        Path(get_package_share_directory('hsmibot_gazebo')) / 'config' / 'sim-start-pose.json'))
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        SetEnvironmentVariable('HSMIBOT_EXECUTION_MODE', 'simulation'),
        SetEnvironmentVariable('HSMIBOT_ROS_ROOT', ws),
        SetEnvironmentVariable('HSMIBOT_START_POSE', pose),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'open_loop': 'false'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2),
            launch_arguments={'use_sim_time': 'true', 'full_navigation': 'true',
                              'autostart': 'true', 'start_pose': 'auto'}.items()),
    ])
