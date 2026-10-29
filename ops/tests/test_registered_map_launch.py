"""Review-only nav bringup contracts. ROS execution requires Pi acceptance."""
import ast
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]

class NavigationMapLaunchTests(unittest.TestCase):
    def test_parse_in_python310(self):
        path = ROOT / 'ros2_ws/src/navigation/launch/hsmibot_registered_map.launch.py'
        ast.parse(path.read_text(), feature_version=(3, 10))

    def test_no_motors_and_no_map_fallback(self):
        path = ROOT / 'ros2_ws/src/navigation/launch/hsmibot_registered_map.launch.py'
        text = path.read_text()
        self.assertIn("DeclareLaunchArgument('autostart', default_value='false')", text)
        self.assertIn("DeclareLaunchArgument('start_pose', default_value='false')", text)
        self.assertIn("HSMIBOT_ACTIVE_MAP_VERIFICATION_FAILED", text)
        self.assertNotIn('odom_publisher.launch.py', text)
        self.assertNotIn('ros_robot_controller.launch.py', text)
        self.assertNotIn("'map': 'map_01'", text)

if __name__ == '__main__':
    unittest.main()
