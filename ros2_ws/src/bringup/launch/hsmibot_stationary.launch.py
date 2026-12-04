"""Independent, non-motion ROS sensor/odometry bringup.

Does not construct RRC/RobotAgent, accept Nav2 goals, start navigation,
open Arduino/WonderEcho, publish cmd_vel or select any deployment map.
The actual launch requires a separately approved operator-run live test.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString


ROS_ROOT = '/home/ubuntu/ros2_ws'


def generate_launch_description():
    lidar = LaunchConfiguration('lidar')
    camera = LaunchConfiguration('camera')
    ir_enable = LaunchConfiguration('ir_enable')
    vision = LaunchConfiguration('vision')
    ekf_config = ReplaceString(
        source_file=ROS_ROOT + '/src/driver/controller/config/ekf.yaml',
        replacements={'namespace/': ''},
    )
    camera_launch = PathJoinSubstitution([
        FindPackageShare('deptrum-ros-driver-aurora930'),
        'launch', 'aurora930_launch.py',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('ir_enable', default_value='false'),
        DeclareLaunchArgument('vision', default_value='true'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='hsmibot_tf_footprint_base',
             arguments=['--x', '0', '--y', '0', '--z', '0.07',
                        '--roll', '0', '--pitch', '0', '--yaw', '0',
                        '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='hsmibot_tf_base_lidar',
             arguments=['--x', '-0.025', '--y', '0', '--z', '0.25',
                        '--roll', '0', '--pitch', '0', '--yaw', '0',
                        '--frame-id', 'base_link', '--child-frame-id', 'lidar_frame']),
        # RRC IMU mount from the MentorPi URDF (imu_joint). The EKF transforms every /imu sample into
        # base_footprint; without this frame each lookup waits transform_timeout and odometry falls behind.
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='hsmibot_tf_base_imu',
             arguments=['--x', '0', '--y', '0', '--z', '0',
                        '--roll', '0', '--pitch', '0', '--yaw', '-1.57',
                        '--frame-id', 'base_link', '--child-frame-id', 'imu_link']),
        # Aurora930 mount: provisional MentorPi URDF extrinsics.
        # Aurora930 itself publishes depth_camera_link -> rgb_camera_link.
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='hsmibot_tf_base_depth_camera',
             arguments=['--x', '0.061376',
                        '--y', '-0.00013463',
                        '--z', '0.051154',
                        '--qx', '-0.5',
                        '--qy', '0.5',
                        '--qz', '-0.5',
                        '--qw', '0.5',
                        '--frame-id', 'base_link',
                        '--child-frame-id', 'depth_camera_link']),
        Node(package='sllidar_ros2', executable='sllidar_node',
             name='hsmibot_sllidar', condition=IfCondition(lidar),
             # angle_compensate: a fixed beam count per scan. SLAM Toolbox rejects every scan whose count differs
             # from its first one, so without it the map stops growing as soon as the robot moves.
             parameters=[{'serial_port': '/dev/ttyUSB0', 'serial_baudrate': 115200,
                          'scan_mode': 'Sensitivity', 'frame_id': 'lidar_frame', 'angle_compensate': True}],
             remappings=[('scan', '/scan_raw')], output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_launch),
            condition=IfCondition(camera),
            launch_arguments={'rgb_enable': 'true', 'ir_enable': ir_enable,
                              'depth_enable': 'true', 'rgbd_enable': 'false'}.items()),
        TimerAction(period=7.0, actions=[
            Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
                 name='hsmibot_rf2o', condition=IfCondition(lidar),
                 parameters=[{'laser_scan_topic': '/scan_raw', 'odom_topic': '/odom_rf2o',
                              'publish_tf': False, 'base_frame_id': 'base_footprint',
                              'odom_frame_id': 'odom', 'init_pose_from_topic': '',
                              'freq': 10.0}], output='screen'),
        ]),
        # ekf.yaml fuses the IMU yaw rate from /imu; without this the EKF only advances with RF2O at the
        # A1 LiDAR's ~6.8 Hz, and the odom TF ages past the motor bridge's 350 ms ODOM_TF_STALE limit.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ROS_ROOT + '/src/peripherals/launch/imu_filter.launch.py'),
            condition=IfCondition(lidar)),
        TimerAction(period=10.0, actions=[
            Node(package='robot_localization', executable='ekf_node',
                 name='ekf_filter_node', condition=IfCondition(lidar),
                 parameters=[ekf_config, {'use_sim_time': False}],
                 remappings=[('odometry/filtered', '/odom')], output='screen'),
            # recognition-fps=0: Pi ArcFace/identity is redundant with VPS live recognition.
            # Keep person+face detection for ANALYZE_VISION PERSON/FACE and evidence capture.
            ExecuteProcess(
                cmd=['python3', '-B', ROS_ROOT + '/vision/scripts/vision_worker.py',
                     '--fps', '1', '--face-fps', '1', '--recognition-fps', '0',
                     '--face-input-size', '320', '--recognition-input-size', '320'],
                condition=IfCondition(vision), output='screen'),
        ]),
    ])
