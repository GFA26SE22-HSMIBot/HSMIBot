"""Failure evidence only: fake children/ROS, Python and shell fixtures offline."""
import contextlib
import io
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from test_g4_wait_only import runtime, staging, ROOT


class DiagnosticTests(unittest.TestCase):
    def test_exception_location_has_no_message_path_locals_or_authorization(self):
        scope = {}
        exec(compile('def fail():\n    raise ValueError("SYNTHETIC_TOKEN authorization contents")\n',
                     '/private/SYNTHETIC_PASSWORD/failure_fixture.py', 'exec'), scope)
        with mock.patch.object(runtime, 'main', side_effect=lambda argv: scope['fail']()), \
                contextlib.redirect_stdout(io.StringIO()) as out, \
                contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(runtime.cli([]), 70)
        self.assertEqual(out.getvalue(), '')
        self.assertEqual(err.getvalue(), 'G4_RUNTIME_FAILED; ERROR_TYPE=ValueError; '
            'ERROR_AT=failure_fixture.py:2; EXIT_CODE=70; STATE_PRESERVED\n')
        self.assertNotIn('SYNTHETIC_', err.getvalue())
        self.assertNotIn('authorization', err.getvalue())

    def test_actual_python_entrypoints_exit_with_sanitized_stderr_before_runtime(self):
        env = dict(os.environ, PYTHONPATH=os.pathsep.join((str(ROOT / 'ops/container'),
            str(ROOT / 'ros2_ws/src/robot_gateway'))))
        for script, args, code, marker in (
                ('gateway_g4_runtime.py', ['--bundle', '/tmp/SYNTHETIC_TOKEN'], 70, 'G4_RUNTIME_FAILED'),
                ('gateway_staging.py', ['SYNTHETIC_TOKEN'], 64, 'STAGING_VERIFICATION_REJECTED')):
            result = subprocess.run([sys.executable, '-B', str(ROOT / 'ops/container' / script), *args],
                capture_output=True, text=True, env=env, timeout=5)
            self.assertEqual(result.returncode, code, result.stderr)
            self.assertEqual(result.stdout, '')
            self.assertIn(marker, result.stderr)
            self.assertIn('ERROR_AT=' + script + ':', result.stderr)
            self.assertNotIn('SYNTHETIC_TOKEN', result.stderr)
            self.assertNotIn('Traceback', result.stderr)

    def supervisor(self, argv):
        return staging.bounded_run(dict(PYTHON=Path('/fake/python')), {}, 1500, g4_bundle={})

    def test_spawn_failure_reports_location_closes_fd_and_exits_70(self):
        descriptors = []
        def failed_spawn(*args, **kwargs):
            descriptors.extend(kwargs['pass_fds'])
            raise OSError('SYNTHETIC_TOKEN')
        with mock.patch.object(staging.subprocess, 'Popen', side_effect=failed_spawn), \
                mock.patch.object(staging.time, 'time', return_value=1000), \
                mock.patch.object(staging.signal, 'signal') as handlers, \
                mock.patch.object(staging.os, 'killpg') as kill, \
                mock.patch.object(staging, 'main', side_effect=self.supervisor), \
                contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(staging.cli([]), 70)
        self.assertIn('G4_LAUNCH_FAILED; ERROR_TYPE=OSError; ERROR_AT=test_g4_diagnostics.py:', err.getvalue())
        self.assertNotIn('SYNTHETIC_TOKEN', err.getvalue())
        kill.assert_not_called()
        self.assertEqual(handlers.call_count, 6)
        with self.assertRaises(OSError):
            os.fstat(descriptors[0])

    def test_silent_child_exit_is_visible_on_stderr_with_original_code(self):
        child = mock.Mock(pid=12345)
        child.wait.return_value = child.poll.return_value = 70
        with mock.patch.object(staging.subprocess, 'Popen', return_value=child), \
                mock.patch.object(staging.time, 'time', return_value=1000), \
                mock.patch.object(staging.signal, 'signal'), \
                mock.patch.object(staging.os, 'killpg') as kill, \
                contextlib.redirect_stdout(io.StringIO()) as out, \
                contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(self.supervisor([]), 70)
        self.assertEqual(out.getvalue(), '')
        self.assertEqual(err.getvalue(), 'G4_CHILD_EXITED; EXIT_CODE=70; STATE_PRESERVED\n')
        kill.assert_not_called()

    def test_cleanup_timeout_escalates_and_cannot_report_success(self):
        child = mock.Mock(pid=12345)
        child.poll.return_value = None
        child.wait.side_effect = [KeyboardInterrupt(), subprocess.TimeoutExpired('secret', 10),
                                  subprocess.TimeoutExpired('secret', 5)]
        with mock.patch.object(staging.subprocess, 'Popen', return_value=child), \
                mock.patch.object(staging.time, 'time', return_value=1000), \
                mock.patch.object(staging.signal, 'signal'), \
                mock.patch.object(staging.os, 'killpg') as kill, \
                mock.patch.object(staging, 'main', side_effect=self.supervisor), \
                contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(staging.cli([]), 70)
        self.assertEqual(kill.call_args_list, [mock.call(12345, signal.SIGINT), mock.call(12345, signal.SIGKILL)])
        self.assertIn('G4_CLEANUP_UNCONFIRMED', err.getvalue())
        self.assertNotIn('secret', err.getvalue())

    def test_agent_cleanup_disarms_and_attempts_remaining_resources_after_failure(self):
        calls = []
        def record(name, fail=False):
            def action(*args, **kwargs):
                calls.append(name)
                if fail:
                    raise OSError('SYNTHETIC_TOKEN')
            return action
        readiness, executor, agent, gateway, store, ros = [mock.Mock() for _ in range(6)]
        readiness.confirm.side_effect = record('disarm')
        executor.shutdown.side_effect = record('executor', True)
        agent.close.side_effect = record('agent.close')
        agent.destroy_node.side_effect = record('agent.destroy')
        gateway.close.side_effect = record('gateway.close', True)
        gateway.destroy_node.side_effect = record('gateway.destroy')
        store.close.side_effect = record('store.close')
        ros.ok.return_value = True
        ros.shutdown.side_effect = record('ros.shutdown')
        with contextlib.redirect_stderr(io.StringIO()) as err, \
                self.assertRaisesRegex(RuntimeError, 'G4_CLEANUP_UNCONFIRMED'):
            runtime.cleanup_owned(readiness, executor, agent, gateway, store, ros)
        self.assertEqual(calls, ['disarm', 'executor', 'agent.close', 'agent.destroy',
                                'gateway.close', 'gateway.destroy', 'store.close', 'ros.shutdown'])
        readiness.confirm.assert_called_once_with(False)
        self.assertEqual(err.getvalue().count('G4_CLEANUP_FAILED'), 2)
        self.assertNotIn('SYNTHETIC_TOKEN', err.getvalue())

    def test_shell_setup_failure_is_sanitized_and_never_launches_child(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            setup = root / 'setup.bash'
            setup.write_text('echo SYNTHETIC_TOKEN >&2\nreturn 70\n')
            script = (ROOT / 'ops/container/gateway-staging-entrypoint.sh').read_text()
            script = script.replace('/opt/ros/humble/setup.bash', str(setup))
            # The only possible child is a local marker fixture, never ROS.
            marker = root / 'child'
            child = root / 'child.sh'
            child.write_text('#!/bin/bash\ntouch ' + str(marker) + '\n')
            child.chmod(0o700)
            script = script.replace('/opt/robot-gateway/venv/bin/python', str(child))
            result = subprocess.run(['/bin/bash', '-c', script, 'entrypoint', '--verify'],
                                    capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 70)
            self.assertEqual(result.stdout, '')
            self.assertIn('STAGING_ENTRYPOINT_FAILED; ERROR_AT=gateway-staging-entrypoint.sh:', result.stderr)
            self.assertIn('EXIT_CODE=70', result.stderr)
            self.assertNotIn('SYNTHETIC_TOKEN', result.stderr)
            self.assertFalse(marker.exists())


if __name__ == '__main__':
    unittest.main()
