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

if __name__ == '__main__':
    unittest.main()
