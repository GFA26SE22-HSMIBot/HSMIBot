"""HSMIBot FULL bring-up: everything the robot needs to wait, stationary, for Backend Missions.

Sensors/odometry (+ camera and Vision Worker), the pinned registered map with AMCL seeded at the
measured start pose, Nav2 (autostart) on the private /full graph, RRC with its watchdog, the motor
bridge, the single-owner environment monitor and the non-motion effects agent. The FULL Gateway and
telemetry run in their own containers.

Nothing here moves the robot: the motor chain starts READY_IDLE and writes zero. Motion still needs verified
localization in this Gateway session,
a Backend Mission, the reviewed navigation authority
window, the local Gateway execution lease, and connected motor power. No separate terminal ARM command is
part of the Mission path. If RRC or the bridge exits,
the whole launch shuts down so the supervisor restarts a consistent stack instead of a partial one.
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROS_ROOT = '/home/ubuntu/ros2_ws'
SOURCES = ':'.join(ROS_ROOT + '/src/' + path for path in (
    'robot_mqtt_gateway', 'robot_agent', 'driver/controller', 'driver/ros_robot_controller'))
# Nav2 waits for the static TF, LiDAR, RF2O and EKF started by the sensor launch (EKF at +10 s).
NAV2_DELAY_SECONDS = 14.0
ACTUATION_DELAY_SECONDS = 20.0


def process(name, command, respawn=False):
    path = ':'.join(part for part in (SOURCES, os.environ.get('PYTHONPATH', '')) if part)
    return ExecuteProcess(name=name, cmd=command, output='screen', respawn=respawn, respawn_delay=5.0,
                          additional_env={'PYTHONPATH': path}, sigterm_timeout='10', sigkill_timeout='5')


def shutdown_when_exits(action, name):
    return RegisterEventHandler(OnProcessExit(target_action=action, on_exit=[
        EmitEvent(event=Shutdown(reason=name + ' exited'))]))


def motor_chain():
    """RRC (watchdog) and the motor bridge, each a flock singleton; either exiting shuts the launch down.

    Shared with hsmibot_mapping.launch.py so Mapping uses exactly the same motor chain.
    """
    rrc = process('hsmibot_rrc', [
        'flock', '-n', '-F', '/tmp/hsmibot-full-rrc.lock', 'python3', '-B', '-m',
        'ros_robot_controller.ros_robot_controller_node', '--ros-args', '-p', 'full_navigation_only:=true',
        '-r', '/ros_robot_controller/set_motor:=/full/set_motor'])
    bridge = process('hsmibot_motor_bridge', [
        'flock', '-n', '-F', '/tmp/hsmibot-full-bridge.lock', 'python3', '-B', '-m', 'controller.minimal_motor_bridge'])
    return [rrc, bridge, shutdown_when_exits(rrc, 'hsmibot_rrc'), shutdown_when_exits(bridge, 'hsmibot_motor_bridge')]


def effects_agent():
    """Non-motion effects and the Camera Live MJPEG listener; shared with hsmibot_mapping.launch.py."""
    return process('hsmibot_effects', ['python3', '-B', '-m', 'robot_agent.effects_agent'], respawn=True)


def generate_launch_description():
    rrc, bridge, rrc_exit, bridge_exit = motor_chain()
    environment = process('hsmibot_environment', [
        'python3', '-B', '-m', 'robot_agent.environment_monitor'], respawn=True)
    effects = effects_agent()
    capture_flag = os.environ.get('HSMIBOT_CAPTURE_ENABLED', 'false')
    if capture_flag not in ('true', 'false'):
        raise ValueError('HSMIBOT_CAPTURE_ENABLED must be true or false')
    media = ([process('hsmibot_media_capture', ['python3', '-B', '-m', 'robot_agent.media.node'], respawn=True)]
             if capture_flag == 'true' else [])
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('ir_enable', default_value='false'),
        DeclareLaunchArgument('vision', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ROS_ROOT + '/src/bringup/launch/hsmibot_stationary.launch.py'),
            launch_arguments={'lidar': 'true', 'camera': LaunchConfiguration('camera'),
                              'ir_enable': LaunchConfiguration('ir_enable'),
                              'vision': LaunchConfiguration('vision')}.items()),
        TimerAction(period=NAV2_DELAY_SECONDS, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ROS_ROOT + '/src/navigation/launch/hsmibot_registered_map.launch.py'),
            launch_arguments={'full_navigation': 'true', 'autostart': 'true', 'start_pose': 'auto'}.items())]),
        TimerAction(period=ACTUATION_DELAY_SECONDS, actions=[
            rrc, bridge, environment, effects, rrc_exit, bridge_exit, *media]),
    ])
