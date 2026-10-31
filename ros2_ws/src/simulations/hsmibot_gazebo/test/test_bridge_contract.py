import unittest
from pathlib import Path

import yaml


class BridgeContractTests(unittest.TestCase):
    def test_phase1_topic_names_are_bridged(self):
        path = Path(__file__).resolve().parents[1] / 'config' / 'ros_gz_bridge.yaml'
        entries = yaml.safe_load(path.read_text())
        ros_topics = {item['ros_topic_name'] for item in entries}
        self.assertIn('/scan_raw', ros_topics)
        self.assertIn('/odom', ros_topics)
        self.assertIn('/clock', ros_topics)
        self.assertIn('/aurora/rgb/image_raw', ros_topics)
        self.assertIn('/ros_robot_controller/imu_raw', ros_topics)
        self.assertNotIn('/scan', ros_topics)
        self.assertNotIn('/cmd_vel', ros_topics)
        scan = next(item for item in entries if item['ros_topic_name'] == '/scan_raw')
        self.assertEqual(scan['direction'], 'GZ_TO_ROS')
        self.assertEqual(scan['gz_topic_name'], '/scan')
        clock = next(item for item in entries if item['ros_topic_name'] == '/clock')
        self.assertEqual(clock['gz_topic_name'], '/world/hsmibot_classroom/clock')
        clock = next(item for item in entries if item['ros_topic_name'] == '/clock')
        self.assertEqual(clock['gz_topic_name'], '/world/hsmibot_classroom/clock')
