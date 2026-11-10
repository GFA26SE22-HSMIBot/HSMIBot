"""Pure offline tests for the LiDAR-only diagnostic. Never invoke Docker, ROS or hardware."""
import ast
import io
from contextlib import redirect_stderr, redirect_stdout
import json
from pathlib import Path
import subprocess
import unittest
from unittest import mock

from robot_ops import stationary_runtime as sr

ROOT = Path(__file__).resolve().parents[2]
SAMPLER = ROOT / 'ros2_ws/src/bringup/scripts/lidar_only_scan_report.py'


def row(**overrides):
    base = {'rays': 1147, 'valid': 1100, 'angle_increment': 0.005477, 'angle_min': -3.1241,
            'angle_max': 3.1241, 'range_min': 0.15, 'range_max': 12.0}
    base.update(overrides)
    return base


class SamplerSourceTests(unittest.TestCase):
    def test_sampler_is_read_only_and_bounded(self):
        text = SAMPLER.read_text()
        ast.parse(text, feature_version=(3, 10))
        for forbidden in ('create_publisher', 'set_parameters', 'declare_parameter',
                          'TransformBroadcaster', 'create_service', 'create_client',
                          'rf2o', 'ekf', 'cmd_vel'):
            self.assertNotIn(forbidden, text)
        self.assertIn('/scan_raw', text)
        self.assertIn('destroy_node', text)
        self.assertIn('DEADLINE_SECONDS', text)
        self.assertEqual(10, sr.SCAN_SAMPLES)


class SummariseTests(unittest.TestCase):
    def test_report_states_rays_valid_ratio_increment_and_range(self):
        rows = [row() for _ in range(10)]
        rows[3]['valid'] = 1000
        report = '\n'.join(sr.summarize_scans(rows))
        self.assertIn('LIDAR_ONLY_SCANS=10; TOPIC=/scan_raw', report)
        self.assertIn('LIDAR_ONLY_RAYS=1147', report)
        self.assertIn('LIDAR_ONLY_ANGLE_INCREMENT=0.005477', report)
        self.assertIn('LIDAR_ONLY_RANGE_MIN=0.15; LIDAR_ONLY_RANGE_MAX=12', report)
        self.assertIn('min=0.8718', report)
        self.assertIn('max=0.9590', report)

    def test_varying_fields_are_reported_as_a_measured_span(self):
        rows = [row() for _ in range(10)]
        rows[0]['rays'] = 1100
        rows[0]['range_max'] = 8.0
        report = '\n'.join(sr.summarize_scans(rows))
        self.assertIn('LIDAR_ONLY_RAYS=1100..1147', report)
        self.assertIn('LIDAR_ONLY_RANGE_MAX=8..12', report)

    def test_short_or_malformed_sample_sets_fail_closed(self):
        cases = {
            'LIDAR_SCAN_SAMPLE_INCOMPLETE': [row() for _ in range(9)],
            'LIDAR_SCAN_FIELDS_UNRECOGNISED': [row() for _ in range(9)] + [{'rays': 1}],
            'LIDAR_SCAN_COUNTS_IMPLAUSIBLE': [row() for _ in range(9)] + [row(valid=2000)],
        }
        for code, rows in cases.items():
            with self.subTest(code=code), self.assertRaisesRegex(sr.Refused, code):
                sr.summarize_scans(rows)
        with self.assertRaisesRegex(sr.Refused, 'LIDAR_SCAN_SAMPLE_INCOMPLETE'):
            sr.summarize_scans('not-a-list')
        with self.assertRaisesRegex(sr.Refused, 'LIDAR_SCAN_FIELDS_UNRECOGNISED'):
            sr.summarize_scans([row() for _ in range(9)] + [row(range_min='0.15')])

    def test_reported_values_are_never_rewritten(self):
        rows = [row(range_min=0.0, valid=0) for _ in range(10)]
        report = '\n'.join(sr.summarize_scans(rows))
        self.assertIn('LIDAR_ONLY_RANGE_MIN=0;', report)
        self.assertIn('min=0.0000 mean=0.0000 max=0.0000', report)


class CollectScansTests(unittest.TestCase):
    def live(self):
        child = mock.Mock()
        child.poll.return_value = None
        return child

    def test_sampling_is_skipped_when_the_launch_already_exited(self):
        child = mock.Mock()
        child.poll.return_value = 1
        with mock.patch.object(sr.subprocess, 'run') as run:
            with self.assertRaisesRegex(sr.Refused, 'STATIONARY_LAUNCH_EXITED'):
                sr.collect_scans(child)
            run.assert_not_called()

    def test_report_is_parsed_from_the_sampler_line_only(self):
        payload = json.dumps([row() for _ in range(10)])
        result = mock.Mock(stdout='RF2O warning: ignored\nSCAN_JSON=' + payload + '\n')
        with mock.patch.object(sr.subprocess, 'run', return_value=result) as run:
            report = sr.collect_scans(self.live())
        self.assertIn('LIDAR_ONLY_RAYS=1147', '\n'.join(report))
        self.assertIn(sr.SCAN_REPORT_SOURCE, run.call_args[0][0][-1])

    def test_missing_timed_out_or_unparseable_output_fails_closed(self):
        with mock.patch.object(sr.subprocess, 'run', return_value=mock.Mock(stdout='nothing\n')):
            with self.assertRaisesRegex(sr.Refused, 'LIDAR_SCAN_REPORT_UNAVAILABLE'):
                sr.collect_scans(self.live())
        with mock.patch.object(sr.subprocess, 'run', return_value=mock.Mock(stdout='SCAN_JSON={[\n')):
            with self.assertRaisesRegex(sr.Refused, 'LIDAR_SCAN_REPORT_UNPARSEABLE'):
                sr.collect_scans(self.live())
        timeout = subprocess.TimeoutExpired(cmd='x', timeout=sr.SCAN_TIMEOUT)
        with mock.patch.object(sr.subprocess, 'run', side_effect=timeout):
            with self.assertRaisesRegex(sr.Refused, 'LIDAR_SCAN_SAMPLING_TIMEOUT'):
                sr.collect_scans(self.live())


class LidarOnlyModeTests(unittest.TestCase):
    def test_only_the_scan_topic_is_probed(self):
        self.assertEqual(sr.LIDAR_ONLY_TOPICS, (('LIDAR', '/scan_raw', 'sensor_msgs/msg/LaserScan'),))
        for name, _topic, _type in sr.LIDAR_ONLY_TOPICS:
            self.assertNotIn(name, ('RF2O', 'EKF', 'AURORA_RGB', 'AURORA_DEPTH',
                                    'FACE_DETECTION', 'FACE_RECOGNITION'))

    def test_source_launches_lidar_without_camera_or_vision(self):
        text = (ROOT / 'ops/robot_ops/stationary_runtime.py').read_text()
        self.assertIn("' lidar:=true camera:=false vision:=false'", text)
        # The default bringup argument string is untouched.
        self.assertIn("' lidar:=true camera:=true vision:=true'", text)

    def test_lidar_only_still_requires_the_hardware_opt_in(self):
        with mock.patch.object(sr, 'setup_dir') as directory, mock.patch.object(sr, 'docker') as docker:
            with self.assertRaisesRegex(sr.Refused, 'EXPLICIT_NON_MOTION'):
                sr.up(lidar_only=True)
            directory.assert_not_called()
            docker.assert_not_called()

    def test_lidar_only_refuses_the_wait_only_agent_before_any_external_call(self):
        with mock.patch.object(sr, 'setup_dir') as directory, mock.patch.object(sr, 'docker') as docker:
            with self.assertRaisesRegex(sr.Refused, 'LIDAR_ONLY_EXCLUDES_WAIT_ONLY_AGENT'):
                sr.up(authorized=True, with_wait_agent=True, lidar_only=True)
            directory.assert_not_called()
            docker.assert_not_called()
        with mock.patch.object(sr, 'docker') as docker, mock.patch.object(sr, 'setup_dir') as directory:
            with redirect_stderr(io.StringIO()) as err:
                code = sr.main(['up', '--allow-non-motion-hardware', '--lidar-only',
                                '--with-wait-only-agent'])
            self.assertEqual(code, 2)
            self.assertIn('LIDAR_ONLY_EXCLUDES_WAIT_ONLY_AGENT', err.getvalue())
            docker.assert_not_called()
            directory.assert_not_called()

    def test_cli_accepts_the_flag_and_leaves_defaults_unchanged(self):
        with mock.patch.object(sr, 'up', return_value=0) as up:
            self.assertEqual(sr.main(['up', '--allow-non-motion-hardware', '--lidar-only']), 0)
            self.assertEqual(up.call_args[0], (True, False, True))
            self.assertEqual(sr.main(['up', '--allow-non-motion-hardware']), 0)
            self.assertEqual(up.call_args[0], (True, False, False))
            self.assertEqual(sr.main(['up', '--allow-non-motion-hardware',
                                      '--with-wait-only-agent']), 0)
            self.assertEqual(up.call_args[0], (True, True, False))

    def test_lidar_only_starts_no_motor_navigation_or_agent(self):
        text = (ROOT / 'ops/robot_ops/stationary_runtime.py').read_text()
        for forbidden in ('ros_robot_controller', 'navigation.launch.py', 'gateway.launch.py',
                          'robot_agent_node', 'odom_publisher', 'cmd_vel'):
            self.assertNotIn(forbidden, text)
        self.assertIn('FULL_READY=false', text)


class StatusUnchangedTests(unittest.TestCase):
    def test_status_and_down_take_no_lidar_only_argument(self):
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                sr.main(['status', '--lidar-only'])
            with self.assertRaises(SystemExit):
                sr.main(['down', '--lidar-only'])


if __name__ == '__main__':
    unittest.main()
