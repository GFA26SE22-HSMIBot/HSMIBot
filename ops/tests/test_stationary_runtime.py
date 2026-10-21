"""Pure offline tests. Never invoke Docker, ROS or hardware."""
import ast
import io
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
import unittest
from unittest import mock

from robot_ops import stationary_runtime as sr

ROOT = Path(__file__).resolve().parents[2]

class StationaryRuntimeTests(unittest.TestCase):
    def test_python310_parse_and_launch_contains_no_motion_nodes(self):
        for file in [ROOT / 'ops/robot_ops/stationary_runtime.py',
                     ROOT / 'scripts/robot-stationary']:
            ast.parse(file.read_text(), feature_version=(3, 10))
        source = (ROOT / 'ops/robot_ops/stationary_runtime.py').read_text()
        self.assertNotIn('ros_robot_controller.launch.py', source)
        self.assertNotIn('odom_publisher.launch.py', source)
        self.assertNotIn('navigation.launch.py', source)
        self.assertNotIn('robot_agent_node', source)
        self.assertNotIn('gateway.launch.py', source)
        self.assertIn('FULL_READY=false', source)
        self.assertIn('BACKEND_COMMAND_READY=false', source)

    def test_up_requires_opt_in_before_any_external_calls(self):
        with mock.patch.object(sr, 'setup_dir') as directory, mock.patch.object(sr, 'docker') as docker:
            with self.assertRaisesRegex(sr.Refused, 'EXPLICIT_NON_MOTION'):
                sr.up()
            directory.assert_not_called()
            docker.assert_not_called()

    def test_preflight_denies_running_ros_container(self):
        with mock.patch.object(sr.shutil, 'which', return_value='/usr/bin/docker'), \
             mock.patch.object(sr, 'docker', return_value='running') as docker, \
             mock.patch('robot_ops.active_map.inspect', return_value={'status':'BLOCKED','code':'ACTIVE_MAP_NOT_REGISTERED'}):
            with redirect_stdout(io.StringIO()), self.assertRaisesRegex(sr.Refused, 'ROS_CONTAINER_NOT_EXITED'):
                sr.preflight()
            self.assertEqual(docker.call_count, 1)

    def test_preflight_denies_legacy_container(self):
        def result(*parts, **kwargs):
            return 'exited' if parts[0] == 'inspect' else 'hsmibot-ros'
        with mock.patch.object(sr.shutil, 'which', return_value='/usr/bin/docker'), \
             mock.patch.object(sr, 'docker', side_effect=result), \
             mock.patch('robot_ops.active_map.inspect', return_value={'status':'BLOCKED','code':'ACTIVE_MAP_NOT_REGISTERED'}):
            with redirect_stdout(io.StringIO()), self.assertRaisesRegex(sr.Refused, 'LEGACY_CONTAINER_RUNNING'):
                sr.preflight()

    def test_preflight_permits_unregistered_map_for_nonmotion_only(self):
        def result(*parts, **kwargs):
            return 'exited' if parts[0] == 'inspect' else ''
        with mock.patch.object(sr.shutil, 'which', return_value='/usr/bin/docker'), \
             mock.patch.object(sr, 'docker', side_effect=result), \
             mock.patch('robot_ops.active_map.inspect', return_value={'status':'BLOCKED','code':'ACTIVE_MAP_NOT_REGISTERED'}):
            with redirect_stdout(io.StringIO()) as out:
                sr.preflight()
            self.assertIn('ACTIVE_MAP=BLOCKED', out.getvalue())

    def test_owner_process_reuse_rejected(self):
        with mock.patch.object(sr, 'process_start', return_value=222), \
             mock.patch.object(sr.Path, 'read_bytes', return_value=b'python\0scripts/robot-stationary\0'):
            self.assertFalse(sr.matches_owner({'pid':12345, 'start':333}))
            self.assertTrue(sr.matches_owner({'pid':12345, 'start':222}))

    def test_down_no_bare_docker_stop(self):
        with mock.patch.object(sr, 'STATE_DIR', Path('/tmp/hsmibot-this-path-does-not-exist-302')) , \
             mock.patch.object(sr, 'docker') as docker, mock.patch.object(sr.os, 'kill') as kill:
            with self.assertRaisesRegex(sr.Refused, 'NO_VERIFIED'):
                sr.down()
            docker.assert_not_called()
            kill.assert_not_called()

    def test_status_does_not_modify_files(self):
        with mock.patch.object(sr, 'STATE_DIR', Path('/tmp/hsmibot-this-path-does-not-exist-302')), \
             mock.patch.object(sr, 'owner', return_value=None), \
             mock.patch.object(sr, 'docker', return_value='exited'), \
             mock.patch.object(sr, 'setup_dir') as setup:
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(sr.status(), 2)
            setup.assert_not_called()
            self.assertIn('FULL_READY=false', out.getvalue())

    def test_probe_does_not_fake_pass_when_launch_exits(self):
        child = mock.Mock()
        child.poll.return_value = 1
        with mock.patch.object(sr.subprocess, 'run') as run:
            with self.assertRaisesRegex(sr.Refused, 'LAUNCH_EXITED_BEFORE_LIDAR'):
                sr.wait_probe('LIDAR', '/scan_raw', 'sensor_msgs/msg/LaserScan', child)
            run.assert_not_called()

    def test_cli_default_blocks_without_mutating(self):
        with mock.patch.object(sr, 'docker') as docker, mock.patch.object(sr, 'setup_dir') as setup:
            with redirect_stderr(io.StringIO()) as err:
                self.assertEqual(sr.main(['up']), 2)
            self.assertIn('OPT_IN_REQUIRED', err.getvalue())
            docker.assert_not_called()
            setup.assert_not_called()

if __name__ == '__main__':
    unittest.main()
