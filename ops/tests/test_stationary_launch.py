"""Offline containment test: check which capabilities are NOT started."""
import ast
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
FILE = ROOT / 'ros2_ws/src/bringup/launch/hsmibot_stationary.launch.py'


class StationaryLaunchTests(unittest.TestCase):
    def test_launch_is_syntactically_valid_py310(self):
        ast.parse(FILE.read_text(), feature_version=(3, 10))

    def test_launch_does_not_start_motor_navigation_or_agent(self):
        text = FILE.read_text()
        self.assertNotIn("package='ros_robot_controller'", text)
        self.assertNotIn("package='nav2_controller'", text)
        self.assertNotIn("package='robot_agent'", text)
        self.assertNotIn("executable='odom_publisher'", text)
        self.assertNotIn("ros2 launch navigation", text)
        self.assertNotIn("map_classroom_2", text)
        self.assertNotIn("map_01", text)
        self.assertIn("'publish_tf': False", text)
        self.assertIn("'odom_topic': '/odom_rf2o'", text)

    def test_the_lidar_publishes_a_fixed_beam_count_for_slam(self):
        # LIVE: without it every scan after the first had another count and SLAM Toolbox dropped it while moving.
        self.assertIn("'frame_id': 'lidar_frame', 'angle_compensate': True}", FILE.read_text())

    def test_the_imu_input_the_ekf_fuses_is_started_with_the_lidar_odometry(self):
        # ekf.yaml reads /imu (yaw rate); without it the odom TF only advances at the LiDAR rate.
        text = FILE.read_text()
        self.assertIn("ROS_ROOT + '/src/peripherals/launch/imu_filter.launch.py'),\n            condition=IfCondition(lidar))",
                      text)
        imu = (ROOT / 'ros2_ws/src/peripherals/launch/imu_filter.launch.py').read_text()
        self.assertIn("('raw', '/ros_robot_controller/imu_raw')", imu)
        self.assertIn("('imu/data', 'imu')", imu)
        ekf = (ROOT / 'ros2_ws/src/driver/controller/config/ekf.yaml').read_text()
        self.assertIn('imu0: imu', ekf)
        # The EKF must be able to transform imu_link samples, with the URDF imu_joint extrinsics.
        self.assertIn("'--yaw', '-1.57',\n                        '--frame-id', 'base_link', '--child-frame-id', 'imu_link'",
                      text)
        urdf = (ROOT / 'ros2_ws/src/simulations/mentorpi_description/urdf/mecanum.xacro').read_text()
        self.assertIn('<child link="imu_link"/>\n    <origin xyz="0 0 0" rpy="0 0 -1.57"/>', urdf)

if __name__ == '__main__':
    unittest.main()
