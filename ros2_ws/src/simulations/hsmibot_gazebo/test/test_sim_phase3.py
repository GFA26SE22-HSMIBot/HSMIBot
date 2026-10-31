import json
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

from hsmibot_gazebo.sim_files import prepare

WS = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(WS / 'src' / 'robot_agent'))
sys.path.insert(0, str(WS / 'src' / 'robot_mqtt_gateway'))


class SimPhase3Tests(unittest.TestCase):
    def test_sim_start_pose_is_free_on_official_map(self):
        from robot_agent.start_pose import start_pose
        import yaml
        pose_path = Path(__file__).resolve().parents[1] / 'config' / 'sim-start-pose.json'
        maps = WS / 'src' / 'slam' / 'maps'
        yaml_path = maps / 'map_classroom_3_20261023.yaml'
        params = yaml.safe_load(yaml_path.read_text())
        pose = start_pose(pose_path, yaml_path, params)
        self.assertEqual(pose['endpoint_key'], 'SIM_SPAWN')
        self.assertEqual((pose['x'], pose['y'], pose['yaw']), (0.005, 0.005, 0.0))

    def test_materialized_start_pose_is_a_regular_file_the_guard_accepts(self):
        import tempfile
        from hsmibot_gazebo.sim_files import materialize_start_pose
        from robot_agent.start_pose import configured_start
        source = Path(__file__).resolve().parents[1] / 'config' / 'sim-start-pose.json'
        with tempfile.TemporaryDirectory() as tmp:
            link = Path(tmp) / 'linked.json'
            link.symlink_to(source)
            destination = Path(tmp) / 'sim-start-pose.json'
            written = materialize_start_pose(link, destination)
            self.assertFalse(written.is_symlink())
            self.assertTrue(written.is_file())
            with patch.dict(os.environ, {
                'HSMIBOT_ROS_ROOT': str(WS),
                'HSMIBOT_START_POSE': str(written),
            }):
                config, fingerprint = configured_start()
            self.assertEqual(config, 'START_POSE_CONFIGURED')
            self.assertTrue(fingerprint)

    def test_prepare_writes_full_profile_and_mode_600(self):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            files = prepare(Path(tmp) / 'sim')
            cfg = json.loads(Path(files['config']).read_text())
            self.assertEqual(cfg['profile'], 'full_navigation')
            self.assertTrue(cfg['enabled'])
            self.assertEqual(os.stat(cfg['password_file']).st_mode & 0o077, 0)

    def test_loopback_is_off_on_real_mode(self):
        from robot_mqtt_gateway.sim_runtime import maybe_loopback
        with patch.dict(os.environ, {'HSMIBOT_EXECUTION_MODE': 'real', 'HSMIBOT_SIM_MQTT_LOOPBACK': '1'}):
            self.assertIsNone(maybe_loopback(None))

    def test_full_launch_requires_v2_broker_config_not_loopback(self):
        text = (Path(__file__).resolve().parents[1] / 'launch' / 'hsmibot_gz_full.launch.py').read_text()
        self.assertIn('HSMIBOT_FULL_CONFIG', text)
        self.assertIn('hsmibot/v2', text)
        self.assertNotIn('/robot_agent/step_request', text)
        self.assertIn("HSMIBOT_SIM_MQTT_LOOPBACK') == '1'", text)
        self.assertIn("return path, {}", text)
        self.assertIn('HSMIBOT_FULL_CONFIG must be a regular FULL gateway JSON', text)


if __name__ == '__main__':
    unittest.main()
