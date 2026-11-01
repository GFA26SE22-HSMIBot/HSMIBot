"""Phase 4 SIM FULL: Gazebo + Nav2 + FULL Gateway on the shared MQTT v2 broker.

REAL_ROBOT bring-up is unchanged. This process uses HSMIBOT_EXECUTION_MODE=simulation
(sim_motor_bridge, no RRC). MQTT topics stay hsmibot/v2 — no Gazebo-only topics.

Live Backend Missions require HSMIBOT_FULL_CONFIG (TLS, authority, enabled:true).
HSMIBOT_SIM_MQTT_LOOPBACK=1 is offline-only and must not be set beside the VPS broker.
Do not run this while the Pi FULL Gateway is connected (same MQTT client id).
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def ros_ws() -> Path:
    override = os.environ.get('HSMIBOT_ROS_ROOT')
    if override:
        return Path(override)
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / 'src/navigation/config/active-map.json').is_file():
            return parent
    return Path('/home/ubuntu/ros2_ws')


def mqtt_config():
    loopback = os.environ.get('HSMIBOT_SIM_MQTT_LOOPBACK') == '1'
    if loopback:
        from hsmibot_gazebo.sim_files import prepare
        files = prepare(Path('/tmp/hsmibot-sim-full'))
        return files['config'], {
            'HSMIBOT_SIM_MQTT_LOOPBACK': '1',
            'HSMIBOT_SIM_MQTT_DIR': files['inbox'],
        }
    path = os.environ.get('HSMIBOT_FULL_CONFIG', '')
    if not path or not Path(path).is_file() or Path(path).is_symlink():
        raise RuntimeError(
            'HSMIBOT_FULL_CONFIG must be a regular FULL gateway JSON for the VPS broker. '
            'Set HSMIBOT_SIM_MQTT_LOOPBACK=1 only for offline tests.')
    return path, {}


def generate_launch_description():
    ws = ros_ws()
    config, mqtt_env = mqtt_config()
    from hsmibot_gazebo.sim_files import materialize_start_pose
    pkg = get_package_share_directory('hsmibot_gazebo')
    pose = str(materialize_start_pose(Path(pkg) / 'config' / 'sim-start-pose.json'))
    gazebo = os.path.join(pkg, 'launch', 'hsmibot_gz.launch.py')
    nav2 = os.path.join(get_package_share_directory('navigation'), 'launch', 'hsmibot_registered_map.launch.py')
    source_nav2 = ws / 'src/navigation/launch/hsmibot_registered_map.launch.py'
    if source_nav2.is_file():
        nav2 = str(source_nav2)
    pythonpath = os.pathsep.join(str(ws / 'src' / name) for name in (
        'robot_mqtt_gateway', 'robot_agent', 'driver/controller', 'driver/ros_robot_controller'))
    env = {
        'HSMIBOT_EXECUTION_MODE': 'simulation',
        'HSMIBOT_ROS_ROOT': str(ws),
        'HSMIBOT_START_POSE': pose,
        'FASTDDS_BUILTIN_TRANSPORTS': os.environ.get('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'),
        'PYTHONPATH': pythonpath + os.pathsep + os.environ.get('PYTHONPATH', ''),
    }
    env.update(mqtt_env)
    snapshot = os.environ.get('HSMIBOT_SIM_CONFIG_SNAPSHOT')
    if snapshot:
        env['HSMIBOT_SIM_CONFIG_SNAPSHOT'] = snapshot
    gateway = ExecuteProcess(
        name='hsmibot_full_gateway',
        cmd=['python3', '-B', '-m', 'robot_mqtt_gateway.full_runtime',
             '--config', config, '--run-full-navigation'],
        output='screen', additional_env=env)
    world = os.path.join(pkg, 'worlds', 'classroom.sdf')
    gz_args = os.environ.get('HSMIBOT_GZ_ARGS')
    if not gz_args:
        if os.environ.get('QT_QPA_PLATFORM') == 'offscreen' or os.environ.get('HSMIBOT_GZ_HEADLESS') == '1':
            gz_args = '-s -r --headless-rendering ' + world
        else:
            gz_args = '-r ' + world
    actions = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        *[SetEnvironmentVariable(key, value) for key, value in env.items()],
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'open_loop': 'false',
                              'gz_args': gz_args}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2),
            launch_arguments={'use_sim_time': 'true', 'full_navigation': 'true',
                              'autostart': 'true', 'start_pose': 'auto'}.items()),
        TimerAction(period=25.0, actions=[gateway]),
        TimerAction(period=35.0, actions=[
            Node(package='hsmibot_gazebo', executable='sim_localization_confirm',
                 parameters=[{'use_sim_time': True}])]),
    ]
    telemetry = os.environ.get('HSMIBOT_TELEMETRY_CONFIG', '')
    if telemetry and Path(telemetry).is_file() and not Path(telemetry).is_symlink():
        actions.append(TimerAction(period=28.0, actions=[ExecuteProcess(
            name='hsmibot_sim_telemetry',
            cmd=['python3', '-B', '-m', 'robot_mqtt_gateway.telemetry',
                 '--config', telemetry, '--run'],
            output='screen', additional_env=env)]))
    return LaunchDescription(actions)
