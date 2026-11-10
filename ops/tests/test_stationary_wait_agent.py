"""Stage 3A: strictly optional WAIT-only Agent, offline tests only."""
from contextlib import redirect_stderr, redirect_stdout
import io
from pathlib import Path
import unittest
from unittest import mock

from robot_ops import stationary_runtime as sr


class StationaryWaitAgentTests(unittest.TestCase):
    def test_agent_uses_source_not_installed_wrapper(self):
        cmd = sr.wait_only_agent_command()
        self.assertEqual(cmd[:2], ['docker', 'exec'])
        self.assertIn('ROS_DOMAIN_ID=78', cmd)
        joined = ' '.join(cmd)
        self.assertIn('wait_only_test_node.py', joined)
        self.assertIn('python3 -B -c', joined)
        self.assertIn('from robot_agent.wait_only_test_node import main; main()', joined)
        self.assertNotIn('-m robot_agent.wait_only_test_node', joined)
        self.assertNotIn('robot_agent_node ', joined)
        self.assertNotIn('ros_robot_controller', joined)
        self.assertNotIn('nav2', joined)
        self.assertNotIn('cmd_vel', joined)

    def test_agent_probe_requires_all_topics(self):
        child = mock.Mock()
        child.poll.return_value = None
        good = '/robot_agent/step_request /robot_agent/step_result /robot_agent/cancel_request /robot_agent/cancel_result'
        with mock.patch.object(sr.subprocess, 'run', return_value=mock.Mock(returncode=0, stdout=good)):
            with redirect_stdout(io.StringIO()) as out:
                sr.wait_only_agent_probe(child, child)
            self.assertIn('WAIT_ONLY_AGENT_GRAPH=PASS', out.getvalue())

    def test_agent_probe_refuses_partial_graph(self):
        child = mock.Mock()
        child.poll.return_value = None
        with mock.patch.object(sr.subprocess, 'run', return_value=mock.Mock(returncode=0, stdout='/robot_agent/step_request')):
            with self.assertRaisesRegex(sr.Refused, 'GRAPH_UNVERIFIED'):
                sr.wait_only_agent_probe(child, child)

    def test_agent_probe_refuses_dead_agent_without_ros(self):
        agent = mock.Mock()
        agent.poll.return_value = 1
        launch = mock.Mock()
        launch.poll.return_value = None
        with mock.patch.object(sr.subprocess, 'run') as run:
            with self.assertRaisesRegex(sr.Refused, 'WAIT_ONLY_AGENT_EXITED'):
                sr.wait_only_agent_probe(agent, launch)
            run.assert_not_called()

    def test_agent_probe_refuses_dead_launch_without_ros(self):
        agent = mock.Mock()
        agent.poll.return_value = None
        launch = mock.Mock()
        launch.poll.return_value = 2
        with mock.patch.object(sr.subprocess, 'run') as run:
            with self.assertRaisesRegex(sr.Refused, 'STATIONARY_LAUNCH_EXITED'):
                sr.wait_only_agent_probe(agent, launch)
            run.assert_not_called()

    def test_agent_probe_handles_timeout(self):
        child = mock.Mock()
        child.poll.return_value = None
        with mock.patch.object(sr.subprocess, 'run', side_effect=sr.subprocess.TimeoutExpired('ros2', 15)):
            with self.assertRaisesRegex(sr.Refused, 'GRAPH_UNVERIFIED'):
                sr.wait_only_agent_probe(child, child)

    def test_opt_in_argument_routes_correctly(self):
        with mock.patch.object(sr, 'up', return_value=0) as up:
            self.assertEqual(sr.main(['up', '--allow-non-motion-hardware', '--with-wait-only-agent']), 0)
            up.assert_called_once_with(True, True, False)

    def test_unchanged_default_no_agent(self):
        with mock.patch.object(sr, 'up', return_value=0) as up:
            self.assertEqual(sr.main(['up', '--allow-non-motion-hardware']), 0)
            up.assert_called_once_with(True, False, False)

    def test_still_blocked_without_hardware_opt_in(self):
        with mock.patch.object(sr, 'docker') as docker:
            with redirect_stderr(io.StringIO()) as stderr:
                self.assertEqual(sr.main(['up', '--with-wait-only-agent']), 2)
            self.assertIn('OPT_IN_REQUIRED', stderr.getvalue())
            docker.assert_not_called()

    def test_existing_bringup_cli_unchanged(self):
        path = Path(__file__).resolve().parents[2] / 'ops/robot_ops/__main__.py'
        self.assertNotIn('stationary_runtime', path.read_text())
        self.assertIn('LIVE LIFECYCLE UNAVAILABLE', path.read_text())


if __name__ == '__main__':
    unittest.main()
