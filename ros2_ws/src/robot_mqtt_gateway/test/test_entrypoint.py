"""Exercise the entrypoint shell with a ROS setup fixture, never ROS/Docker."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[4]


class EntrypointTests(unittest.TestCase):
    def run_entrypoint(self, setup, final=None):
        with tempfile.TemporaryDirectory(prefix='c8-entrypoint-') as name:
            directory = Path(name)
            fixture = directory / 'setup.sh'
            fixture.write_text(setup)
            source = (ROOT / 'ops/mqtt/entrypoint.sh').read_text()
            source = source.replace('. /opt/ros/humble/setup.sh', '. ' + shlex.quote(str(fixture)))
            if final is not None:
                source = source.replace('exec python3 -B -m robot_mqtt_gateway "$@"', final)
            entrypoint = directory / 'entrypoint.sh'
            entrypoint.write_text(source)
            python = directory / 'python3'
            python.write_text('#!/bin/sh\nset -eu\nprintf "%s\\n" "$C8_ROS_ENV_READY" "$@"\n')
            python.chmod(0o700)
            env = os.environ.copy()
            env.pop('AMENT_TRACE_SETUP_FILES', None)
            env.pop('C8_UNSET_AFTER_SETUP', None)
            env['PATH'] = str(directory) + os.pathsep + env['PATH']
            return subprocess.run(['sh', str(entrypoint), '--help'], env=env,
                                  capture_output=True, text=True, timeout=5)

    def test_startup_with_unset_ament_trace_setup_files(self):
        result = self.run_entrypoint(
            'if [ -n "$AMENT_TRACE_SETUP_FILES" ]; then :; fi\n'
            'export C8_ROS_ENV_READY=setup-loaded\n')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines(),
                         ['setup-loaded', '-B', '-m', 'robot_mqtt_gateway', '--help'])

    def test_nounset_restored_after_ros_setup(self):
        result = self.run_entrypoint(':\n', 'printf "%s" "$C8_UNSET_AFTER_SETUP"')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('C8_UNSET_AFTER_SETUP', result.stderr)

    def test_setup_failure_still_stops_before_gateway(self):
        result = self.run_entrypoint('false\nexport C8_ROS_ENV_READY=must-not-run\n')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(result.stdout, '')
