"""HSMIBot MAPPING bring-up (Mapping Studio T06): build a map, driven only through the FULL safety chain.

Stationary sensors/odometry exactly as FULL, slam_toolbox (asynchronous mapping with slam/config/slam.yaml on
/scan_raw) and the FULL motor chain: Gateway Teleop lease -> /full/cmd_vel_nav -> velocity_smoother ->
collision_monitor -> minimal_motor_bridge -> RRC watchdog, with the same /full/* remaps and nav2_params.yaml.
There is no AMCL, map_server or Nav2 navigation server, and never the legacy slam/launch/include/robot.launch.py
(legacy controller, joystick, odometry publisher). Starting it never arms motion: the bridge starts READY_IDLE and
writes zero until the Gateway admits a Backend Teleop sample on this graph (FullRos.mapping_graph_ready).
Selected by hsmibot-launch.sh only when $HSMIBOT_MODE_DIR/mode is exactly MAPPING.
"""

import importlib.util
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROS_ROOT = '/home/ubuntu/ros2_ws'
STATIONARY_LAUNCH = ROS_ROOT + '/src/bringup/launch/hsmibot_stationary.launch.py'
SLAM_LAUNCH = ROS_ROOT + '/src/slam/launch/include/slam_base.launch.py'
NAV2_PARAMS = ROS_ROOT + '/src/navigation/config/nav2_params.yaml'
# Same delays as FULL: SLAM/safety chain after the EKF (+10 s) like Nav2, RRC/bridge last.
SLAM_DELAY_SECONDS = 14.0
ACTUATION_DELAY_SECONDS = 20.0
# Activation order as in FULL: no safe output exists until the collision monitor is active.
LIFECYCLE_NODES = ('velocity_smoother', 'collision_monitor')
TF_REMAPS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
# MANUAL Teleop maps up to walls: zones stay off at launch. Gateway turns them on for driveMode AUTO.
MAPPING_ZONES_OFF = {'stop_zone.enabled': False, 'slowdown_zone.enabled': False}


def slam_arguments():
    return {'use_sim_time': 'false', 'map_frame': 'map', 'odom_frame': 'odom', 'base_frame': 'base_footprint',
            'scan_topic': 'scan_raw', 'enable_save': 'true', 'async_mode': 'true'}


def safety_chain_specs():
    """The FULL velocity chain as standalone nodes; the same names, remaps and params file as navigation_base."""
    return [
        dict(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             parameters=[NAV2_PARAMS],
             remappings=TF_REMAPS + [('cmd_vel', '/full/cmd_vel_nav'), ('cmd_vel_smoothed', '/full/cmd_vel_smoothed')]),
        # Topics /full/cmd_vel_smoothed -> /full/cmd_vel_safe come from nav2_params.yaml, as in FULL.
        # Zones default off for free MANUAL Teleop; FullRos enables them while driveMode is AUTO.
        dict(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
             parameters=[NAV2_PARAMS, MAPPING_ZONES_OFF], remappings=list(TF_REMAPS)),
        dict(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_mapping',
             parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': list(LIFECYCLE_NODES)}],
             remappings=[]),
    ]


def _full_launch():
    """The FULL launch module, so RRC and the motor bridge are the identical actions (locks, env, exit handling)."""
    path = Path(__file__).resolve().with_name('hsmibot_full.launch.py')
    spec = importlib.util.spec_from_file_location('_hsmibot_full_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def generate_launch_description():
    full = _full_launch()
    motor_chain = full.motor_chain()
    # Camera Live is served by the effects agent; it never publishes velocity or touches the step channel.
    effects = full.effects_agent()
    safety = [Node(output='screen', **spec) for spec in safety_chain_specs()]
    return LaunchDescription([
        # The camera and Vision Worker are not needed to build a map; opt in explicitly.
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument('vision', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(STATIONARY_LAUNCH),
            launch_arguments={'lidar': 'true', 'camera': LaunchConfiguration('camera'),
                              'vision': LaunchConfiguration('vision')}.items()),
        TimerAction(period=SLAM_DELAY_SECONDS, actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(SLAM_LAUNCH),
                                     launch_arguments=slam_arguments().items()),
            *safety]),
        TimerAction(period=ACTUATION_DELAY_SECONDS, actions=[*motor_chain, effects]),
    ])
