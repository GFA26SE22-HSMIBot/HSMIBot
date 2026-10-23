"""Offline stdlib tests. All robot paths/processes are injected fixtures."""

import ast
import contextlib
import copy
import io
import json
import math
import os
from pathlib import Path
import runpy
import stat
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

from robot_ops.__main__ import main
from robot_ops.inspection import (
    ALLOWED_COMMANDS, CAPABILITIES, COMMAND_TIMEOUT, CONTAINER, FLAGS,
    GATEWAY_INTEGER_KEYS, GATEWAY_NUMBER_KEYS, GATEWAY_TEXT_KEYS,
    INSPECT_COMMAND, MAX_PROCESSES, SAFETY_DISABLED, SOURCES,
    TOP_COMMAND, CommandResult, InspectionError, Inspector, ReadOnlySystem,
    _gateway_mapping, _process_role, freshness_status, load_profiles, overall,
)

REPOSITORY = Path(__file__).resolve().parents[2]
PUBLIC_FIELDS = {'schema_version', 'observed_at_utc', 'profile', 'command',
                 'overall_status', 'capabilities', 'evidence', 'warnings',
                 'plan', 'exit_code'}
SECRET = 'Bearer_TEST_SECRET_NEVER_PRINT_92a7'


def proc_stat(pid, ticks=1234, state='S'):
    return (str(pid) + ' (name with ) spaces) ' +
            ' '.join([state] + ['0'] * 18 + [str(ticks)])).encode()


@contextlib.contextmanager
def passive_write_guard(test, calls, readable_paths=()):
    """Reject Python/pathlib writes and filesystem mutation during inspection."""
    original = os.open
    original_file_open = io.open
    readable_paths = {str(path) for path in readable_paths}

    def read_only_file_open(path, mode='r', *args, **kwargs):
        test.assertIn(str(path), readable_paths, 'unexpected local file read')
        test.assertIn(mode, ('r', 'rb'), 'file writes forbidden')
        return original_file_open(path, mode, *args, **kwargs)

    def read_only_open(path, flags, *args, **kwargs):
        test.assertFalse(flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND))
        test.assertFalse(str(path).startswith('/dev/'))
        calls.append((str(path), flags))
        return original(path, flags, *args, **kwargs)

    mutations = ('write', 'writev', 'pwrite', 'pwritev', 'truncate', 'ftruncate',
                 'unlink', 'remove', 'rename', 'replace', 'mkdir', 'makedirs',
                 'rmdir', 'removedirs', 'chmod', 'fchmod', 'chown', 'fchown',
                 'lchown', 'utime', 'link', 'symlink', 'mknod', 'mkfifo')
    with contextlib.ExitStack() as stack:
        stack.enter_context(mock.patch('os.open', side_effect=read_only_open))
        for name in ('builtins.open', 'io.open'):
            stack.enter_context(mock.patch(name, side_effect=read_only_file_open))
        stack.enter_context(mock.patch('subprocess.Popen', side_effect=AssertionError('forbidden I/O')))
        for name in mutations:
            if hasattr(os, name):
                stack.enter_context(mock.patch.object(os, name, side_effect=AssertionError('filesystem mutation')))
        # Python 3.10 pathlib caches I/O functions on its accessor. Intercept that
        # boundary too; patching os/io alone otherwise permits pathlib writes.
        accessor = getattr(Path, '_accessor', None)
        if accessor is not None:
            stack.enter_context(mock.patch.object(accessor, 'open',
                side_effect=read_only_file_open))
            for name in mutations:
                if hasattr(accessor, name):
                    stack.enter_context(mock.patch.object(accessor, name,
                        side_effect=AssertionError('filesystem mutation')))
        yield


class FixtureSystem(ReadOnlySystem):
    def __init__(self, root):
        self.root = root
        self.calls, self.reads, self.metadata_calls = [], [], []
        self.inspect_result = CommandResult('OK', json.dumps({
            'id': 'a' * 64, 'name': '/' + CONTAINER,
            'status': 'running', 'running': True}).encode(), 100.0)
        self.proc = {}
        self.devices = {
            '/dev/bus/usb': stat.S_IFDIR | 0o755,
            '/dev/arduino': stat.S_IFCHR | 0o660,
            '/dev/i2c-1': stat.S_IFCHR | 0o660,
            '/dev/snd': stat.S_IFDIR | 0o755,
        }
        self.processes([(1, ['sleep', 'infinity'], 'S')])

    def run(self, argv, timeout):
        if tuple(argv) not in ALLOWED_COMMANDS:
            raise AssertionError('unexpected subprocess')
        if not 0 < timeout <= COMMAND_TIMEOUT:
            raise AssertionError('unbounded timeout')
        self.calls.append(tuple(argv))
        return self.inspect_result if tuple(argv) == INSPECT_COMMAND else self.top_result

    def read(self, path, limit):
        path = str(path)
        self.reads.append(path)
        if path.startswith('/proc/'):
            value = self.proc.get(path)
            if isinstance(value, Exception):
                raise value
            if value is None:
                raise PermissionError('fixture inaccessible')
            if isinstance(value, list):
                return value.pop(0)
            return value
        if not Path(path).is_relative_to(self.root):
            raise AssertionError('real runtime read forbidden')
        return super().read(path, limit)

    def metadata(self, path):
        path = str(path)
        self.metadata_calls.append(path)
        if path.startswith('/dev/'):
            if path not in self.devices:
                raise FileNotFoundError
            if isinstance(self.devices[path], Exception):
                raise self.devices[path]
            return SimpleNamespace(st_mode=self.devices[path])
        if not Path(path).is_relative_to(self.root):
            raise AssertionError('real runtime metadata forbidden')
        return super().metadata(path)

    def processes(self, rows):
        # GNU ps PID/COMMAND titles as rendered by the Docker CLI tabwriter.
        self.top_result = CommandResult('OK', ('PID                 COMMAND\n' + ''.join(
            f'{pid:<20}{Path(argv[0]).name}\n' for pid, argv, _ in rows)).encode(), 100.0)
        for pid, argv, state in rows:
            self.proc[f'/proc/{pid}/stat'] = proc_stat(pid, state=state)
            self.proc[f'/proc/{pid}/cmdline'] = ('\0'.join(argv) + '\0').encode()


class InspectionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='robot-ops-unit-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.profiles = json.loads((REPOSITORY / 'ops/config/profiles.json').read_text())
        self.profile_path = self.root / 'ops/config/profiles.json'
        self.write_profiles()
        for paths in SOURCES.values():
            for relative in paths:
                path = self.root / relative
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text('# offline fixture\n')
        self.config_path = self.root / 'ros2_ws/src/robot_gateway/config/gateway.yaml'
        self.config_path.parent.mkdir(parents=True, exist_ok=True)
        self.config_path.write_text(''.join(f'{flag}: false\n' for flag in FLAGS))
        python = self.root / 'ros2_ws/vision/.venv/bin/python'
        python.parent.mkdir(parents=True)
        python.write_text('fixture, never executed')
        (self.root / 'ros2_ws/vision/models/person/yolo26n_ncnn_model').mkdir(parents=True)
        self.system = FixtureSystem(self.root)
        self.inspector = Inspector(self.root, self.system,
                                   utc_now=lambda: '2026-10-17T00:00:00.000Z',
                                   monotonic=lambda: 100.0)

    def write_profiles(self):
        self.profile_path.parent.mkdir(parents=True, exist_ok=True)
        self.profile_path.write_text(json.dumps(self.profiles))

    def evidence(self, report, ident):
        return next(row for row in report['evidence'] if row['check_id'] == ident)

    def cap(self, report, name):
        return next(row for row in report['capabilities'] if row['name'] == name)

    def call(self, argv):
        out, err = io.StringIO(), io.StringIO()
        code = main(argv, self.inspector, out, err)
        return code, out.getvalue(), err.getvalue()

    def test_json_contract_all_commands(self):
        for command in ('doctor', 'status', 'plan'):
            with self.subTest(command=command):
                code, out, _ = self.call([command, '--json'])
                report = json.loads(out)
                self.assertEqual(set(report), PUBLIC_FIELDS)
                self.assertEqual(report['schema_version'], '1.0')
                self.assertEqual(report['command'], command)
                self.assertEqual(report['exit_code'], code)
                self.assertEqual({c['name'] for c in report['capabilities']}, set(CAPABILITIES))
                for row in report['evidence']:
                    self.assertEqual(set(row), {'check_id', 'capability', 'status', 'observed',
                                                'observed_at_utc', 'evidence_age_seconds'})
                    self.assertIsNotNone(row['observed_at_utc'])
                self.assertEqual(bool(report['plan']), command == 'plan')

    def test_missing_docker(self):
        self.system.inspect_result = CommandResult('DOCKER_MISSING')
        report = self.inspector.inspect(profile_name='gateway-observation')
        self.assertEqual(self.cap(report, 'container')['status'], 'BLOCKED')
        self.assertEqual(report['exit_code'], 2)
        self.assertEqual(self.system.calls, [INSPECT_COMMAND])

    def test_missing_container(self):
        self.system.inspect_result = CommandResult('CONTAINER_NOT_FOUND')
        report = self.inspector.inspect(profile_name='gateway-observation')
        self.assertEqual(self.evidence(report, 'container.state')['observed']['code'], 'CONTAINER_NOT_FOUND')
        self.assertEqual(report['overall_status'], 'BLOCKED')

    def test_unavailable_docker_is_not_claimed_missing(self):
        for code in ('PERMISSION_DENIED', 'DOCKER_UNAVAILABLE', 'COMMAND_TIMEOUT',
                     'COMMAND_FAILED', 'OUTPUT_LIMIT'):
            with self.subTest(code=code):
                self.system.inspect_result = CommandResult(code)
                report = self.inspector.inspect()
                self.assertEqual(self.cap(report, 'container')['status'], 'UNVERIFIED')

    def test_stopped_or_paused_container_is_blocked(self):
        for status in ('exited', 'paused', 'restarting', 'dead', 'created'):
            with self.subTest(status=status):
                data = {'id': 'a' * 64, 'name': '/' + CONTAINER,
                        'status': status, 'running': status == 'paused'}
                self.system.inspect_result = CommandResult('OK', json.dumps(data).encode(), 100)
                self.assertEqual(self.cap(self.inspector.inspect(), 'container')['status'], 'BLOCKED')

    def test_missing_device_metadata_only(self):
        del self.system.devices['/dev/arduino']
        report = self.inspector.inspect()
        row = self.evidence(report, 'environment.metadata:/dev/arduino')
        self.assertEqual(row['status'], 'BLOCKED')
        self.assertFalse(any(path.startswith('/dev/') for path in self.system.reads))

    def test_device_permission_and_wrong_type(self):
        self.system.devices['/dev/arduino'] = PermissionError(SECRET)
        report = self.inspector.inspect()
        self.assertEqual(self.cap(report, 'environment')['status'], 'UNVERIFIED')
        self.assertNotIn(SECRET, json.dumps(report))
        self.system.devices['/dev/arduino'] = stat.S_IFREG | 0o644
        report = self.inspector.inspect()
        self.assertEqual(self.cap(report, 'environment')['status'], 'BLOCKED')

    def test_exact_agent_process_is_named_check_pass_only(self):
        self.system.processes([(41, ['/usr/bin/python3',
            '/home/ubuntu/ros2_ws/install/robot_agent/lib/robot_agent/robot_agent_node'], 'S')])
        report = self.inspector.inspect()
        row = self.evidence(report, 'agent.process_identity')
        self.assertEqual(row['status'], 'PASS')
        self.assertEqual(row['observed']['matching_processes'], [{'pid': 41, 'start_ticks': 1234, 'state': 'S'}])
        self.assertEqual(self.cap(report, 'agent')['status'], 'UNVERIFIED')
        self.assertEqual(self.cap(report, 'agent_readiness')['status'], 'UNVERIFIED')
        self.assertEqual(self.cap(report, 'backend_readiness')['status'], 'UNVERIFIED')

    def test_process_matcher_roles_and_positions(self):
        cases = [
            (['/usr/bin/python3.10', '/x/lib/robot_gateway/robot_gateway_node'], 'gateway'),
            (['/x/lib/deptrum-ros-driver-aurora930/aurora930_node'], 'camera'),
            (['python3', '/home/ubuntu/ros2_ws/vision/scripts/vision_worker.py'], 'vision'),
            (['python3', '/home/ubuntu/ros2_ws/vision/scripts/motion_worker.py'], 'motion'),
            (['ros2', 'run', 'robot_agent', 'robot_agent_node'], None),
            (['bash', '-c', '/x/lib/robot_agent/robot_agent_node'], None),
            (['python3', '-c', '/x/lib/robot_agent/robot_agent_node'], None),
            (['sleep', '/x/lib/robot_agent/robot_agent_node'], None),
            (['python3', '/tmp/robot_agent_node'], None),
            (['python3', '/x/lib/robot_agent/robot_agent_node_extra'], None),
        ]
        for argv, expected in cases:
            with self.subTest(argv=argv):
                self.assertEqual(_process_role(argv), expected)

    def test_stopped_and_zombie_processes_degraded(self):
        for state in ('T', 't', 'Z', 'X', 'x'):
            with self.subTest(state=state):
                self.system.processes([(41, ['/x/lib/robot_agent/robot_agent_node'], state)])
                report = self.inspector.inspect()
                self.assertEqual(self.evidence(report, 'agent.process_identity')['status'], 'DEGRADED')

    def test_ambiguous_processes_blocked(self):
        self.system.processes([(41, ['/x/lib/robot_agent/robot_agent_node'], 'S'),
                               (42, ['/x/lib/robot_agent/robot_agent_node'], 'S')])
        report = self.inspector.inspect()
        self.assertEqual(self.cap(report, 'agent')['status'], 'BLOCKED')
        self.assertEqual(self.evidence(report, 'agent.process_identity')['observed']['exact_argv_match_count'], 2)

    def test_absent_process_not_claimed_stopped(self):
        report = self.inspector.inspect()
        row = self.evidence(report, 'gateway.process_identity')
        self.assertEqual(row['status'], 'DEGRADED')
        self.assertEqual(row['observed']['matching_processes'], [])

    def test_inaccessible_argv_never_trusts_process_name(self):
        self.system.top_result = CommandResult('OK', b'PID COMMAND\n41 robot_agent_node\n', 100)
        report = self.inspector.inspect()
        self.assertEqual(self.evidence(report, 'agent.process_identity')['status'], 'UNVERIFIED')

    def test_pid_reuse_and_truncated_cmdline_unverified(self):
        self.system.processes([(41, ['/x/lib/robot_agent/robot_agent_node'], 'S')])
        self.system.proc['/proc/41/stat'] = [proc_stat(41, 1), proc_stat(41, 2)]
        self.assertEqual(self.evidence(self.inspector.inspect(), 'agent.process_identity')['status'], 'UNVERIFIED')
        self.system.processes([(41, ['/x/lib/robot_agent/robot_agent_node'], 'S')])
        self.system.proc['/proc/41/cmdline'] = b'/x/lib/robot_agent/robot_agent_node'
        self.assertEqual(self.evidence(self.inspector.inspect(), 'agent.process_identity')['status'], 'UNVERIFIED')

    def test_process_scan_limit_and_malformed_top(self):
        for output in (b'PID COMMAND\nnot-a-pid arbitrary\n', b'PID COMMAND\n41 name\n41 name\n',
                       b'PID COMMAND\n' + b'1 name\n' * (MAX_PROCESSES + 1)):
            with self.subTest(output_length=len(output)):
                self.system.top_result = CommandResult('OK', output, 100)
                self.assertEqual(self.evidence(self.inspector.inspect(), 'agent.process_identity')['status'], 'UNVERIFIED')

    def test_disabled_capabilities_are_not_probed(self):
        report = self.inspector.inspect(profile_name='gateway-observation')
        for name in SAFETY_DISABLED | {'agent', 'camera', 'environment', 'audio', 'vision', 'motion'}:
            self.assertEqual(self.cap(report, name)['status'], 'DISABLED')
        self.assertFalse(any(path.startswith('/dev/') for path in self.system.metadata_calls))

    def test_profile_with_only_config_makes_no_subprocess_calls(self):
        profile = self.profiles['profiles']['observation']
        profile['required'] = ['gateway_defaults']
        profile['optional'] = []
        profile['disabled'] = [cap for cap in CAPABILITIES if cap != 'gateway_defaults']
        self.write_profiles()
        report = self.inspector.inspect()
        self.assertEqual(report['overall_status'], 'PASS')
        self.assertEqual(report['exit_code'], 0)
        self.assertEqual(self.system.calls, [])

    def test_freshness_unknown_stale_future(self):
        for age, expected in ((None, 'UNVERIFIED'), (0, 'PASS'), (30, 'PASS'),
                              (31, 'DEGRADED'), (-1, 'UNVERIFIED'),
                              (float('nan'), 'UNVERIFIED'), (float('inf'), 'UNVERIFIED')):
            with self.subTest(age=age):
                self.assertEqual(freshness_status(age), expected)

    def test_unknown_and_stale_container_evidence(self):
        for timestamp, expected_age, expected_status in ((None, None, 'UNVERIFIED'),
                                                       (50, 50, 'DEGRADED')):
            self.system.inspect_result = CommandResult('OK', self.system.inspect_result.output, timestamp)
            row = self.evidence(self.inspector.inspect(), 'container.state')
            self.assertEqual(row['evidence_age_seconds'], expected_age)
            self.assertEqual(row['status'], expected_status)

    def test_stale_or_unknown_process_snapshot_never_passes(self):
        self.system.processes([(41, ['/x/lib/robot_gateway/robot_gateway_node'], 'S')])
        for timestamp, expected in ((None, 'UNVERIFIED'), (50, 'DEGRADED')):
            with self.subTest(timestamp=timestamp):
                self.system.top_result = CommandResult('OK', self.system.top_result.output, timestamp)
                report = self.inspector.inspect()
                self.assertEqual(self.evidence(report, 'gateway.process_identity')['status'], expected)

    def test_data_evidence_age_is_null(self):
        report = self.inspector.inspect()
        for cap in ('data_freshness', 'agent_readiness', 'backend_readiness'):
            row = next(e for e in report['evidence'] if e['capability'] == cap)
            self.assertEqual(row['status'], 'UNVERIFIED')
            self.assertIsNone(row['evidence_age_seconds'])

    def test_malformed_profiles_and_safety_enablement(self):
        mutations = [
            lambda p: p.update(schema_version='2'),
            lambda p: p.update(default='missing'),
            lambda p: p.update(profiles=[]),
            lambda p: p['profiles']['observation'].update(required='container'),
            lambda p: p['profiles']['observation']['optional'].append('arbitrary'),
            lambda p: p['profiles']['observation']['required'].append('gateway_defaults'),
            lambda p: p['profiles']['observation']['disabled'].remove('navigation'),
            lambda p: p['profiles']['observation'].update(command=['docker', 'start']),
        ]
        original = copy.deepcopy(self.profiles)
        for mutate in mutations:
            with self.subTest(mutation=mutate):
                self.profiles = copy.deepcopy(original)
                mutate(self.profiles)
                self.write_profiles()
                code, out, _ = self.call(['doctor', '--json'])
                self.assertEqual(code, 64)
                self.assertEqual(json.loads(out)['warnings'], ['INVALID_PROFILES'])
        self.assertEqual(self.system.calls, [])

    def test_profile_duplicate_json_keys_invalid(self):
        self.profile_path.write_text('{"schema_version":"1.0","schema_version":"1.0"}')
        with self.assertRaises(InspectionError):
            load_profiles(self.system, self.root)

    def test_unknown_profile_and_argument_do_not_echo_secrets(self):
        for argv in (['status', '--profile', SECRET, '--json'],
                     ['status', '--json', '--' + SECRET], []):
            code, out, err = self.call(argv)
            self.assertEqual(code, 64)
            self.assertNotIn(SECRET, out + err)

    def test_profiles_cannot_disable_container_dependency(self):
        profile = self.profiles['profiles']['observation']
        profile['optional'].remove('container')
        profile['disabled'].append('container')
        self.write_profiles()
        with self.assertRaises(InspectionError):
            self.inspector.inspect()

    def test_gateway_false_defaults_and_no_effective_config_claim(self):
        report = self.inspector.inspect()
        row = self.evidence(report, 'gateway_defaults.shipped_flags')
        self.assertEqual(row['status'], 'PASS')
        self.assertEqual(row['observed']['flags'], dict.fromkeys(FLAGS, False))
        self.assertEqual(row['observed']['effective_runtime_configuration'], 'UNVERIFIED')

    def test_missing_source_or_config_blocks_required_capability(self):
        (self.root / SOURCES['gateway'][0]).unlink()
        self.assertEqual(self.inspector.inspect(profile_name='gateway-observation')['overall_status'], 'BLOCKED')
        self.config_path.unlink()
        self.assertEqual(self.cap(self.inspector.inspect(), 'gateway_defaults')['status'], 'BLOCKED')

    def test_gateway_enabled_flag_blocked(self):
        for flag in FLAGS:
            self.config_path.write_text(''.join(f'{f}: {"true" if f == flag else "false"}\n' for f in FLAGS))
            self.assertEqual(self.inspector.inspect()['overall_status'], 'BLOCKED')

    def test_gateway_unsupported_yaml_or_duplicate_unverified(self):
        for text in ('upload_enabled: false\nupload_enabled: true\n',
                     'flags:\n  upload_enabled: false\n',
                     'upload_enabled: NO\n', '<<: *defaults\n'):
            self.config_path.write_text(text)
            self.assertEqual(self.cap(self.inspector.inspect(), 'gateway_defaults')['status'], 'UNVERIFIED')

    def test_secrets_never_serialized_from_config_or_argv(self):
        with self.config_path.open('a') as stream:
            stream.write('realtime_url: wss://user:' + SECRET + '@example.invalid\n')
            stream.write('token_file: /private/' + SECRET + '\n')
        self.system.processes([(41, ['/x/lib/robot_agent/robot_agent_node', '--token', SECRET], 'S')])
        _, out, err = self.call(['doctor', '--json'])
        self.assertNotIn(SECRET, out + err)
        self.assertNotIn('example.invalid', out + err)

    def test_malformed_docker_response_never_echoed(self):
        for output in (SECRET.encode(), json.dumps({'secret': SECRET}).encode(), b'null'):
            self.system.inspect_result = CommandResult('OK', output, 100)
            _, out, err = self.call(['doctor', '--json'])
            self.assertNotIn(SECRET, out + err)
            self.assertEqual(json.loads(out)['evidence'][0]['status'], 'UNVERIFIED')

    def test_plan_has_no_actions_and_no_extra_commands(self):
        report = self.inspector.inspect('plan')
        self.assertTrue(all(step['starts_processes'] is False for step in report['plan']))
        self.assertEqual(self.system.calls, [INSPECT_COMMAND, TOP_COMMAND])

    def test_passive_inspection_performs_no_writes(self):
        calls = []
        before = {p.relative_to(self.root): p.read_bytes() for p in self.root.rglob('*') if p.is_file()}
        with passive_write_guard(self, calls):
            self.inspector.inspect()
        after = {p.relative_to(self.root): p.read_bytes() for p in self.root.rglob('*') if p.is_file()}
        self.assertEqual(before, after)
        self.assertEqual(len(calls), 4)  # O_PATH pin + procfs reopen for each config.
        self.assertEqual(sum(bool(flags & os.O_PATH) for _, flags in calls), 2)
        self.assertFalse(any('sqlite' in path or 'environ' in path for path in self.system.reads))

    def test_inspection_deadline_skips_process_reads(self):
        count = [0]

        def clock():
            count[0] += 1
            return 0 if count[0] == 1 else 100

        self.inspector.monotonic = clock
        report = self.inspector.inspect()
        self.assertEqual(self.system.calls, [])
        self.assertEqual(self.evidence(report, 'container.state')['observed']['code'], 'INSPECTION_DEADLINE')

    def test_overall_exit_precedence(self):
        def cap(status, requirement='required'):
            return {'status': status, 'requirement': requirement}
        self.assertEqual(overall([cap('PASS')]), 'PASS')
        self.assertEqual(overall([cap('UNVERIFIED')]), 'UNVERIFIED')
        self.assertEqual(overall([cap('BLOCKED', 'optional')]), 'DEGRADED')
        self.assertEqual(overall([cap('BLOCKED')]), 'BLOCKED')
        self.assertEqual(overall([cap('DISABLED', 'disabled')]), 'DISABLED')

    def test_help_does_not_inspect(self):
        inspector = mock.Mock()
        for argv in (['--help'], ['doctor', '--help'], ['status', '--help'], ['plan', '--help']):
            with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(SystemExit) as result:
                main(argv, inspector)
            self.assertEqual(result.exception.code, 0)
        inspector.inspect.assert_not_called()

    def test_repository_wrapper_help_never_inspects(self):
        with mock.patch.object(sys, 'argv', ['scripts/robot-ops', '--help']), \
                mock.patch.object(sys, 'path', sys.path.copy()), \
                mock.patch.object(Inspector, 'inspect') as inspect, \
                contextlib.redirect_stdout(io.StringIO()), \
                self.assertRaises(SystemExit) as result:
            runpy.run_path(str(REPOSITORY / 'scripts/robot-ops'), run_name='__main__')
        self.assertEqual(result.exception.code, 0)
        inspect.assert_not_called()

    def test_human_output_and_meaningful_stderr(self):
        for command in ('doctor', 'status', 'plan'):
            code, out, err = self.call([command])
            self.assertIn('robot-ops ' + command + ':', out)
            self.assertIn('physical and authenticated Backend readiness are unverified', out)
            self.assertIn('no remediation attempted', err)
            self.assertEqual(code, 1)

    def test_unexpected_exception_text_is_private(self):
        inspector = mock.Mock()
        inspector.inspect.side_effect = Exception(SECRET)
        out, err = io.StringIO(), io.StringIO()
        self.assertEqual(main(['status', '--json'], inspector, out, err), 70)
        self.assertNotIn(SECRET, out.getvalue() + err.getvalue())
        self.assertEqual(set(json.loads(out.getvalue())), PUBLIC_FIELDS)

    def test_docker_top_valid_headers_and_padding(self):
        self.assertEqual(TOP_COMMAND[-1], 'pid,comm')
        self.system.processes([(41, ['/x/lib/robot_agent/robot_agent_node'], 'S')])
        for output in (b'PID COMMAND\n41 robot_agent_nod\n',
                       b'PID                 COMMAND\n41                  robot_agent_nod\n',
                       b'  PID\tCOMMAND\n  41\trobot_agent_nod\n'):
            with self.subTest(output=output):
                self.system.top_result = CommandResult('OK', output, 100)
                row = self.evidence(self.inspector.inspect(), 'agent.process_identity')
                self.assertEqual(row['status'], 'PASS')
                self.assertEqual(row['observed']['exact_argv_match_count'], 1)

    def test_docker_top_rejects_empty_missing_or_ambiguous_headers(self):
        outputs = (b'', b'\n', b'PID COMMAND\n', b'41 robot_agent_nod\n',
                   b'PID CMD\n41 name\n', b'PID PID\n41 name\n',
                   b'PID COMMAND EXTRA\n41 name\n', b'\nPID COMMAND\n41 name\n',
                   b'PID COMMAND\nPID COMMAND\n', b'PID COMMAND\n41\n',
                   b'PID COMMAND\n41 name extra\n', b'PID COMMAND\n\n41 name\n')
        for output in outputs:
            with self.subTest(output=output):
                self.system.top_result = CommandResult('OK', output, 100)
                report = self.inspector.inspect()
                self.assertEqual(self.evidence(report, 'agent.process_identity')['status'], 'UNVERIFIED')

    def test_docker_top_rejects_invalid_or_duplicate_pids(self):
        for value in ('0', '-1', '+41', '041', '4x', '4194305', '99999999'):
            self.system.top_result = CommandResult('OK', f'PID COMMAND\n{value} name\n'.encode(), 100)
            self.assertEqual(self.evidence(self.inspector.inspect(), 'agent.process_identity')['status'], 'UNVERIFIED')
        self.system.top_result = CommandResult('OK', b'PID COMMAND\n41 name\n41 name\n', 100)
        self.assertEqual(self.evidence(self.inspector.inspect(), 'agent.process_identity')['status'], 'UNVERIFIED')

    def test_docker_top_errors_are_unverified_without_sensitive_output(self):
        for code in ('COMMAND_FAILED', 'PERMISSION_DENIED', 'CONTAINER_NOT_FOUND',
                     'COMMAND_TIMEOUT', 'OUTPUT_LIMIT', 'COMMAND_CLEANUP_FAILED'):
            with self.subTest(code=code):
                self.system.top_result = CommandResult(code, SECRET.encode(), 100)
                report = self.inspector.inspect()
                row = self.evidence(report, 'agent.process_identity')
                self.assertEqual(row['status'], 'UNVERIFIED')
                self.assertFalse(row['observed']['scan_complete'])
                self.assertNotIn(SECRET, json.dumps(report))

    def test_process_limit_counts_rows_after_header(self):
        rows = [(pid, ['sleep', 'infinity'], 'S') for pid in range(1, MAX_PROCESSES + 1)]
        self.system.processes(rows)
        row = self.evidence(self.inspector.inspect(), 'agent.process_identity')
        self.assertTrue(row['observed']['scan_complete'])
        self.system.processes(rows + [(MAX_PROCESSES + 1, ['sleep'], 'S')])
        row = self.evidence(self.inspector.inspect(), 'agent.process_identity')
        self.assertFalse(row['observed']['scan_complete'])

    def test_process_and_json_order_independent_of_docker_enumeration(self):
        rows = [(41, ['/x/lib/robot_agent/robot_agent_node'], 'S'),
                (8, ['/x/lib/robot_gateway/robot_gateway_node'], 'S'),
                (5, ['/x/lib/robot_agent/robot_agent_node'], 'S')]
        for command in ('doctor', 'status', 'plan'):
            self.system.processes(rows)
            self.system.proc['/proc/5/stat'] = proc_stat(5, 999)
            first = self.inspector.inspect(command)
            self.system.processes(list(reversed(rows)))
            self.system.proc['/proc/5/stat'] = proc_stat(5, 999)
            second = self.inspector.inspect(command)
            self.assertEqual(json.dumps(first, sort_keys=True), json.dumps(second, sort_keys=True))
            processes = self.evidence(first, 'agent.process_identity')['observed']['matching_processes']
            self.assertEqual([(p['pid'], p['start_ticks']) for p in processes], [(5, 999), (41, 1234)])

    def test_supported_flag_literals_and_separated_comments(self):
        for scalar, enabled in (('false', False), ('false ', False), ('false\t', False),
                                ('false # separated', False), ('false\t# separated', False),
                                ('true', True), ('true  # separated', True)):
            for selected in FLAGS:
                self.config_path.write_text(''.join(
                    f'{flag}: {scalar if flag == selected else "false"}\n' for flag in FLAGS))
                row = self.evidence(self.inspector.inspect(), 'gateway_defaults.shipped_flags')
                # Retain the old tab cases, but never accept syntax the Gateway
                # loader rejects. The supported subset now permits spaces only.
                if '\t' in scalar:
                    self.assertEqual(row['status'], 'UNVERIFIED')
                    self.assertNotIn('flags', row['observed'])
                else:
                    self.assertEqual(row['status'], 'BLOCKED' if enabled else 'PASS')
                    self.assertIs(row['observed']['flags'][selected], enabled)

    def test_uncertain_boolean_scalars_never_become_disabled(self):
        scalars = ('false#not-separated', 'true#not-separated', '"false"', "'false'",
                   'False', 'FALSE', 'yes', 'no', '0', '1', 'null', '~',
                   '!!bool false', 'false garbage', '[false]', '{value: false}',
                   '&flag false', '*flag', '', '# comment only')
        for scalar in scalars:
            for selected in FLAGS:
                self.config_path.write_text(''.join(
                    f'{flag}: {scalar if flag == selected else "false"}\n' for flag in FLAGS))
                row = self.evidence(self.inspector.inspect(), 'gateway_defaults.shipped_flags')
                self.assertEqual(row['status'], 'UNVERIFIED', (selected, scalar))
                self.assertNotIn('flags', row['observed'])

    def test_duplicate_or_missing_critical_flags_unverified(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for flag in FLAGS:
            for text in (base + f'{flag}: false\n', base + f'{flag}: true\n',
                         base.replace(f'{flag}: false\n', '')):
                self.config_path.write_text(text)
                row = self.evidence(self.inspector.inspect(), 'gateway_defaults.shipped_flags')
                self.assertEqual(row['status'], 'UNVERIFIED')
                self.assertNotIn('flags', row['observed'])

    def test_malformed_flags_and_comments_do_not_leak(self):
        for scalar in ('false#' + SECRET, 'false # ' + SECRET):
            self.config_path.write_text(''.join(
                f'{flag}: {scalar if flag == FLAGS[0] else "false"}\n' for flag in FLAGS))
            for command in ('doctor', 'status', 'plan'):
                _, out, err = self.call([command, '--json'])
                self.assertNotIn(SECRET, out + err)

    def test_write_guard_rejects_pathlib_io_and_mutations(self):
        target = self.root / 'must-not-exist'
        operations = (lambda: target.write_text('forbidden'), lambda: target.write_bytes(b'forbidden'),
                      lambda: io.open(target, 'w'), lambda: open(target, 'w'),
                      lambda: target.touch(), lambda: target.unlink(),
                      lambda: target.mkdir(), lambda: target.rename(self.root / 'renamed'),
                      lambda: target.chmod(0o600), lambda: os.replace(target, self.root / 'replaced'),
                      lambda: os.utime(target), lambda: os.symlink('target', target),
                      lambda: os.write(999999, b'forbidden'))
        with passive_write_guard(self, []):
            for operation in operations:
                with self.assertRaises(AssertionError):
                    operation()
        self.assertFalse(target.exists())

    def test_nested_json_types_references_uniqueness_and_profiles(self):
        statuses = {'PASS', 'DEGRADED', 'BLOCKED', 'UNVERIFIED', 'DISABLED'}
        exits = {'PASS': 0, 'DISABLED': 0, 'DEGRADED': 1, 'BLOCKED': 2, 'UNVERIFIED': 3}
        for profile in self.profiles['profiles']:
            for command in ('doctor', 'status', 'plan'):
                code, out, _ = self.call([command, '--profile', profile, '--json'])
                report = json.loads(out)
                self.assertEqual(set(report), PUBLIC_FIELDS)
                self.assertEqual(report['profile'], profile)
                self.assertIn(report['overall_status'], statuses)
                self.assertIs(type(code), int)
                self.assertEqual(code, exits[report['overall_status']])
                self.assertRegex(report['observed_at_utc'], r'^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\.\d{3}Z$')
                self.assertTrue(all(isinstance(warning, str) for warning in report['warnings']))
                self.assertEqual([c['name'] for c in report['capabilities']], list(CAPABILITIES))
                checks = {row['check_id']: row for row in report['evidence']}
                self.assertEqual(len(checks), len(report['evidence']))
                referenced = []
                for cap in report['capabilities']:
                    self.assertEqual(set(cap), {'name', 'requirement', 'status', 'check_ids'})
                    self.assertIn(cap['status'], statuses)
                    self.assertIn(cap['requirement'], {'required', 'optional', 'disabled'})
                    self.assertIn(cap['name'], self.profiles['profiles'][profile][cap['requirement']])
                    self.assertEqual(len(set(cap['check_ids'])), len(cap['check_ids']))
                    for ident in cap['check_ids']:
                        self.assertIsInstance(ident, str)
                        self.assertEqual(checks[ident]['capability'], cap['name'])
                        referenced.append(ident)
                    if cap['requirement'] == 'disabled':
                        self.assertEqual(cap['status'], 'DISABLED')
                self.assertEqual(len(referenced), len(set(referenced)))
                self.assertEqual(set(referenced), set(checks))
                for row in report['evidence']:
                    self.assertEqual(set(row), {'check_id', 'capability', 'status', 'observed',
                                                'observed_at_utc', 'evidence_age_seconds'})
                    self.assertIn(row['status'], statuses)
                    self.assertIsInstance(row['observed'], dict)
                    age = row['evidence_age_seconds']
                    self.assertTrue(age is None or (type(age) in (int, float) and math.isfinite(age) and age >= 0))
                    if 'flags' in row['observed']:
                        self.assertEqual(set(row['observed']['flags']), set(FLAGS))
                        self.assertTrue(all(type(value) is bool for value in row['observed']['flags'].values()))
                self.assertEqual([step['order'] for step in report['plan']],
                                 [1, 2, 3] if command == 'plan' else [])
                self.assertTrue(all(step['starts_processes'] is False for step in report['plan']))


    def assert_unsupported_gateway(self, text):
        self.config_path.write_text(text)
        row = self.evidence(self.inspector.inspect(), 'gateway_defaults.shipped_flags')
        self.assertEqual(row['status'], 'UNVERIFIED')
        self.assertNotIn('flags', row['observed'])
        with self.assertRaises(ValueError):
            _gateway_mapping(text)

    def test_actual_shipped_gateway_structure_is_supported(self):
        text = (REPOSITORY / 'ros2_ws/src/robot_gateway/config/gateway.yaml').read_text()
        self.config_path.write_text(text)
        row = self.evidence(self.inspector.inspect(), 'gateway_defaults.shipped_flags')
        self.assertEqual(row['status'], 'PASS')
        self.assertEqual(row['observed']['flags'], dict.fromkeys(FLAGS, False))
        mapping = _gateway_mapping(text)
        self.assertEqual(set(mapping), set(FLAGS) | GATEWAY_TEXT_KEYS | GATEWAY_INTEGER_KEYS | GATEWAY_NUMBER_KEYS)
        self.assertIs(type(mapping['max_file_bytes']), int)
        self.assertIs(type(mapping['connect_timeout']), float)
        self.assertIs(type(mapping['robot_id']), str)
        self.assertEqual(mapping['realtime_url'], '')

    def test_closed_mapping_schema_matches_frozen_gateway_field_types(self):
        # Inspect annotations, never import the Gateway or its dependencies.
        tree = ast.parse((REPOSITORY / 'ros2_ws/src/robot_gateway/robot_gateway/config.py').read_text())
        config = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'Config')
        actual = {node.target.id: node.annotation.id for node in config.body if isinstance(node, ast.AnnAssign)}
        expected = {key: 'bool' for key in FLAGS}
        expected.update({key: 'str' for key in GATEWAY_TEXT_KEYS})
        expected.update({key: 'int' for key in GATEWAY_INTEGER_KEYS})
        expected.update({key: 'float' for key in GATEWAY_NUMBER_KEYS})
        self.assertEqual(actual, expected)

    def test_flat_mapping_supported_line_endings_and_comments(self):
        text = (REPOSITORY / 'ros2_ws/src/robot_gateway/config/gateway.yaml').read_text()
        for variant in (text, text.replace('\n', '\r\n'), '\n  # comment\n' + text + '  \n',
                        text.replace('upload_enabled: false', 'upload_enabled:    false   # comment')):
            self.config_path.write_text(variant)
            row = self.evidence(self.inspector.inspect(), 'gateway_defaults.shipped_flags')
            self.assertEqual(row['status'], 'PASS')

    def test_mapping_requires_colon_space_separation_for_every_entry(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        self.assert_unsupported_gateway(base.replace(': ', ':'))
        for flag in FLAGS:
            self.assert_unsupported_gateway(base.replace(f'{flag}: false', f'{flag}:false'))
        for line in ('robot_id:hsmibot\n', 'max_jobs:10000\n', 'poll_seconds:0.5\n'):
            self.assert_unsupported_gateway(base + line)

    def test_non_yaml_line_separators_and_controls_are_rejected(self):
        lines = [f'{flag}: false' for flag in FLAGS]
        for separator in ('\v', '\f', '\x1c', '\x1d', '\x1e', '\x85', '\u2028', '\u2029',
                          '\r', '\t', '\0', '\x7f'):
            with self.subTest(separator=repr(separator)):
                self.assert_unsupported_gateway(separator.join(lines))
                self.assert_unsupported_gateway('# comment' + separator + 'suffix\n' + '\n'.join(lines))

    def test_multiline_quoted_strings_cannot_supply_flag_entries(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for quote in ('"', "'"):
            self.assert_unsupported_gateway('robot_id: ' + quote + 'begin\n' + base + 'map_frame: end' + quote + '\n')
            self.assert_unsupported_gateway(base + 'robot_id: ' + quote + 'unclosed\nmap_frame: end\n')
            self.assert_unsupported_gateway(base + 'robot_id: ' + quote + 'begin\nend' + quote + '\n')

    def test_block_scalars_cannot_supply_or_hide_flag_entries(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for marker in ('|', '>', '|-', '>+', '|2', '>2-'):
            self.assert_unsupported_gateway('robot_id: ' + marker + '\n' + base)
            self.assert_unsupported_gateway('robot_id: ' + marker + '\n  ' + base.replace('\n', '\n  '))
            self.assert_unsupported_gateway(base + 'robot_id: ' + marker + '\n  hidden\n')

    def test_nested_indented_and_sequence_mappings_are_rejected(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for text in (' ' + base.replace('\n', '\n '),
                     'robot_gateway:\n  ' + base.replace('\n', '\n  '),
                     'robot_id:\n  ' + base.replace('\n', '\n  '),
                     '- ' + base.replace('\n', '\n- '),
                     base + ' robot_id: hsmibot\n', base + '\trobot_id: hsmibot\n'):
            self.assert_unsupported_gateway(text)

    def test_tags_aliases_anchors_and_flow_values_are_rejected(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for line in ('robot_id: &name hsmibot', 'map_frame: *name', 'robot_id: !tag hsmibot',
                     'robot_id: !!str hsmibot', 'max_jobs: &count 10000',
                     'map_frame: [map]', 'robot_id: {name: hsmibot}', '<<: *defaults'):
            self.assert_unsupported_gateway(base + line + '\n')

    def test_documents_directives_and_unknown_fields_are_rejected(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for text in ('---\n' + base, base + '...\n', base + '---\n' + base,
                     '%YAML 1.2\n---\n' + base, base + 'unknown_field: safe\n'):
            self.assert_unsupported_gateway(text)

    def test_nonflag_entries_must_have_complete_supported_scalars(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for line in ('robot_id: "unclosed', "robot_id: 'unclosed", 'robot_id: hsmibot:',
                     'robot_id: hsmibot#text', 'robot_id: hsmibot extra',
                     'robot_id: "two words"', r'robot_id: "escaped\ntext"',
                     'robot_id: # empty', 'max_jobs: 10000 extra', 'map_frame:'):
            self.assert_unsupported_gateway(base + line + '\n')

    def test_nonflag_scalar_types_are_validated_without_coercion(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for line in ('robot_id: false', 'robot_id: 123', 'robot_id: null', 'robot_id: off',
                     'max_jobs: false', 'max_jobs: "10000"', 'max_jobs: 1.5',
                     'poll_seconds: "0.5"', 'poll_seconds: true', 'poll_seconds: .nan',
                     'max_jobs: 010', 'max_jobs: 0x10', 'max_jobs: -1',
                     'poll_seconds: 1e1', 'poll_seconds: .5', 'poll_seconds: +0.5'):
            self.assert_unsupported_gateway(base + line + '\n')

    def test_all_duplicate_keys_are_rejected_not_only_flags(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for key, first, second in (('robot_id', 'hsmibot', 'other'), ('max_jobs', '1', '2'),
                                   ('poll_seconds', '0.5', '1.0')):
            self.assert_unsupported_gateway(base + f'{key}: {first}\n{key}: {second}\n')

    def test_flags_must_be_root_boolean_nodes_not_quoted_keys_or_strings(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        for flag in FLAGS:
            for quote in ('"', "'"):
                self.assert_unsupported_gateway(base.replace(f'{flag}: false', f'{quote}{flag}{quote}: false'))
                self.assert_unsupported_gateway(base.replace(f'{flag}: false', f'{flag}: {quote}false{quote}'))

    def test_scalar_subset_preserves_explicit_string_and_numeric_types(self):
        base = ''.join(f'{flag}: false\n' for flag in FLAGS)
        mapping = _gateway_mapping(base + 'map_id: "false"\nrobot_id: hsmibot\nmap_frame: \'map\'\n'
                                   'upload_url: \'\'\nrealtime_url: ""\nmax_jobs: 10\npoll_seconds: 1\n')
        self.assertIs(type(mapping['map_id']), str)
        self.assertEqual(mapping['map_id'], 'false')
        self.assertIs(type(mapping['max_jobs']), int)
        self.assertIs(type(mapping['poll_seconds']), int)
        self.assertTrue(all(type(mapping[flag]) is bool and mapping[flag] is False for flag in FLAGS))

    def test_structural_errors_keep_json_contract_and_hide_input(self):
        text = 'robot_id: "' + SECRET + '\n' + ''.join(f'{flag}: false\n' for flag in FLAGS) + 'end"\n'
        self.config_path.write_text(text)
        for command in ('doctor', 'status', 'plan'):
            code, out, err = self.call([command, '--json'])
            report = json.loads(out)
            self.assertEqual(set(report), PUBLIC_FIELDS)
            self.assertIn(code, (1, 2, 3))
            row = self.evidence(report, 'gateway_defaults.shipped_flags')
            self.assertEqual(row['status'], 'UNVERIFIED')
            self.assertNotIn('flags', row['observed'])
            self.assertEqual(self.cap(report, 'backend_readiness')['status'], 'UNVERIFIED')
            self.assertNotIn(SECRET, out + err)


class PipeChild:
    """Local pipes stand in for subprocess pipes; no child is launched."""
    def __init__(self, stdout=b'', stderr=b'', returncode=0):
        self.stdout = self.pipe(stdout)
        self.stderr = self.pipe(stderr)
        self.returncode = returncode
        self.killed = False

    @staticmethod
    def pipe(data):
        reader, writer = os.pipe()
        try:
            os.write(writer, data)
        finally:
            os.close(writer)
        return os.fdopen(reader, 'rb')

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        self.returncode = self.returncode if self.returncode is not None else -9
        return self.returncode

    def kill(self):
        self.killed = True
        self.returncode = -9


class BoundaryTests(unittest.TestCase):
    def test_forbidden_commands_rejected_before_spawn(self):
        forbidden = [('docker', 'start', CONTAINER), ('docker', 'exec', CONTAINER, 'true'),
                     ('docker', 'stop', CONTAINER), ('ros2', 'node', 'list'),
                     ('ros2', 'topic', 'pub'), ('ros2', 'launch'),
                     ('python3', 'startup_check.py'), ('robot_gateway_queue',),
                     TOP_COMMAND + ('extra',)]
        with mock.patch('subprocess.Popen') as popen:
            for argv in forbidden:
                with self.subTest(argv=argv), self.assertRaises(InspectionError):
                    ReadOnlySystem().run(argv, 1)
            popen.assert_not_called()

    def test_missing_binary_and_permission(self):
        for error, code in ((FileNotFoundError(), 'DOCKER_MISSING'),
                            (PermissionError(SECRET), 'PERMISSION_DENIED'),
                            (OSError(SECRET), 'COMMAND_UNAVAILABLE')):
            with mock.patch('subprocess.Popen', side_effect=error):
                self.assertEqual(ReadOnlySystem().run(INSPECT_COMMAND, 1).code, code)

    def test_runner_sanitizes_environment_and_preserves_allowlist(self):
        child = PipeChild(b'safe output')
        with mock.patch.dict(os.environ, {'DOCKER_HOST': 'tcp://example.invalid',
                                         'DOCKER_AUTH_CONFIG': SECRET}), \
                mock.patch('subprocess.Popen', return_value=child) as popen:
            result = ReadOnlySystem().run(TOP_COMMAND, 1)
        self.assertEqual(result.code, 'OK')
        self.assertEqual(result.output, b'safe output')
        args, kwargs = popen.call_args
        self.assertEqual(args[0], TOP_COMMAND)
        self.assertIs(kwargs['shell'], False)
        self.assertNotIn('DOCKER_HOST', kwargs['env'])
        self.assertNotIn(SECRET, str(kwargs))
        self.assertEqual(kwargs['env']['HOME'], '/nonexistent')
        self.assertTrue(child.stdout.closed and child.stderr.closed)

    def test_nonzero_exit_discards_secret_output(self):
        for message, code in ((b'No such container: ' + SECRET.encode(), 'CONTAINER_NOT_FOUND'),
                              (b'permission denied ' + SECRET.encode(), 'PERMISSION_DENIED'),
                              (SECRET.encode(), 'COMMAND_FAILED')):
            child = PipeChild(SECRET.encode(), message, 1)
            with mock.patch('subprocess.Popen', return_value=child):
                result = ReadOnlySystem().run(INSPECT_COMMAND, 1)
            self.assertEqual(result.code, code)
            self.assertEqual(result.output, b'')

    def test_subprocess_timeout_kills_owned_probe(self):
        child = PipeChild(returncode=None)
        with mock.patch('subprocess.Popen', return_value=child), \
                mock.patch('robot_ops.inspection.time.monotonic', side_effect=[0, 2, 2]):
            result = ReadOnlySystem().run(TOP_COMMAND, 1)
        self.assertEqual(result.code, 'COMMAND_TIMEOUT')
        self.assertTrue(child.killed)

    def test_subprocess_output_limit(self):
        child = PipeChild(b'a' * 64, returncode=None)
        with mock.patch('subprocess.Popen', return_value=child), \
                mock.patch('robot_ops.inspection.MAX_OUTPUT', 32):
            result = ReadOnlySystem().run(TOP_COMMAND, 1)
        self.assertEqual(result.code, 'OUTPUT_LIMIT')
        self.assertEqual(result.output, b'')
        self.assertTrue(child.killed)

    def test_closed_pipes_with_live_child_has_bounded_cleanup(self):
        child = PipeChild(returncode=None)
        child.wait = mock.Mock(side_effect=subprocess.TimeoutExpired('probe', 1))
        with mock.patch('subprocess.Popen', return_value=child):
            result = ReadOnlySystem().run(TOP_COMMAND, 1)
        self.assertEqual(result.code, 'COMMAND_CLEANUP_TIMEOUT')
        self.assertEqual(child.wait.call_count, 2)
        self.assertTrue(all(0 < call.kwargs['timeout'] <= 1 for call in child.wait.call_args_list))
        self.assertTrue(child.killed)
        self.assertTrue(child.stdout.closed and child.stderr.closed)

    def test_invalid_timeout_does_not_spawn(self):
        with mock.patch('subprocess.Popen') as popen:
            for timeout in (0, -1, COMMAND_TIMEOUT + 1):
                with self.assertRaises(InspectionError):
                    ReadOnlySystem().run(TOP_COMMAND, timeout)
            popen.assert_not_called()

    def test_read_limit_regular_file_and_symlink(self):
        with tempfile.TemporaryDirectory(prefix='robot-ops-boundary-') as temp:
            root = Path(temp)
            (root / 'file').write_bytes(b'12345')
            (root / 'link').symlink_to(root / 'file')
            self.assertEqual(ReadOnlySystem().read(root / 'file', 5), b'12345')
            with self.assertRaises(InspectionError):
                ReadOnlySystem().read(root / 'file', 4)
            with self.assertRaises(OSError):
                ReadOnlySystem().read(root / 'link', 5)
            with self.assertRaises(InspectionError):
                ReadOnlySystem().read(root, 4096)

    def test_selector_failures_close_pipes_and_kill_only_probe(self):
        from selectors import DefaultSelector
        for stage in ('construct', 'register', 'select'):
            with self.subTest(stage=stage):
                child = PipeChild(returncode=None)
                with contextlib.ExitStack() as stack:
                    stack.enter_context(mock.patch('subprocess.Popen', return_value=child))
                    if stage == 'construct':
                        stack.enter_context(mock.patch('robot_ops.inspection.selectors.DefaultSelector',
                                                       side_effect=OSError(SECRET)))
                    else:
                        selector = DefaultSelector()
                        stack.enter_context(mock.patch('robot_ops.inspection.selectors.DefaultSelector',
                                                       return_value=selector))
                        stack.enter_context(mock.patch.object(selector, stage, side_effect=OSError(SECRET)))
                    result = ReadOnlySystem().run(TOP_COMMAND, 1)
                self.assertEqual(result.code, 'COMMAND_IO_ERROR')
                self.assertEqual(result.output, b'')
                self.assertTrue(child.killed)
                self.assertTrue(child.stdout.closed and child.stderr.closed)
                self.assertNotIn(SECRET, repr(result))

    def test_pipe_read_failure_closes_and_reaps_probe(self):
        child = PipeChild(b'data', returncode=None)
        with mock.patch('subprocess.Popen', return_value=child), \
                mock.patch('robot_ops.inspection.os.read', side_effect=OSError(SECRET)):
            result = ReadOnlySystem().run(TOP_COMMAND, 1)
        self.assertEqual(result.code, 'COMMAND_IO_ERROR')
        self.assertTrue(child.killed)
        self.assertTrue(child.stdout.closed and child.stderr.closed)
        self.assertNotIn(SECRET, repr(result))

    def test_kill_failure_still_reaps_and_closes_both_pipes(self):
        child = PipeChild(returncode=None)
        child.kill = mock.Mock(side_effect=PermissionError(SECRET))
        child.wait = mock.Mock(return_value=0)
        with mock.patch('subprocess.Popen', return_value=child), \
                mock.patch('robot_ops.inspection.time.monotonic', side_effect=[0, 2, 2]):
            result = ReadOnlySystem().run(TOP_COMMAND, 1)
        self.assertEqual(result.code, 'COMMAND_CLEANUP_FAILED')
        child.wait.assert_called_once_with(timeout=0.25)
        self.assertTrue(child.stdout.closed and child.stderr.closed)
        self.assertNotIn(SECRET, repr(result))

    def test_kill_exit_race_is_reaped_without_cleanup_exception(self):
        child = PipeChild(returncode=None)
        child.kill = mock.Mock(side_effect=ProcessLookupError(SECRET))
        with mock.patch('subprocess.Popen', return_value=child), \
                mock.patch('robot_ops.inspection.time.monotonic', side_effect=[0, 2, 2]):
            result = ReadOnlySystem().run(TOP_COMMAND, 1)
        self.assertEqual(result.code, 'COMMAND_TIMEOUT')
        self.assertTrue(child.stdout.closed and child.stderr.closed)

    def test_wait_oserror_closes_both_pipes(self):
        child = PipeChild()
        child.wait = mock.Mock(side_effect=OSError(SECRET))
        with mock.patch('subprocess.Popen', return_value=child):
            result = ReadOnlySystem().run(TOP_COMMAND, 1)
        self.assertEqual(result.code, 'COMMAND_CLEANUP_FAILED')
        self.assertTrue(child.stdout.closed and child.stderr.closed)
        self.assertNotIn(SECRET, repr(result))

    def test_stream_close_error_does_not_skip_other_stream(self):
        child = PipeChild()
        original = child.stdout.close

        def fail_close():
            original()
            raise OSError(SECRET)

        with mock.patch('subprocess.Popen', return_value=child), \
                mock.patch.object(child.stdout, 'close', side_effect=fail_close):
            result = ReadOnlySystem().run(TOP_COMMAND, 1)
        self.assertEqual(result.code, 'COMMAND_CLEANUP_FAILED')
        self.assertTrue(child.stdout.closed and child.stderr.closed)

    def test_combined_output_cap_exact_boundary_and_overflow(self):
        for stderr, expected in ((b'e' * 16, 'OK'), (b'e' * 17, 'OUTPUT_LIMIT')):
            child = PipeChild(b'o' * 16, stderr)
            with mock.patch('subprocess.Popen', return_value=child), \
                    mock.patch('robot_ops.inspection.MAX_OUTPUT', 32):
                result = ReadOnlySystem().run(TOP_COMMAND, 1)
            self.assertEqual(result.code, expected)
            self.assertEqual(result.output, b'o' * 16 if expected == 'OK' else b'')
            self.assertTrue(child.stdout.closed and child.stderr.closed)


class FileSafetyTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='robot-ops-pinned-read-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.path = self.root / 'config'
        self.path.write_bytes(b'original')
        self.real_open, self.real_fstat = os.open, os.fstat
        self.opened = []

    def traced_open(self, path, flags, *args, **kwargs):
        fd = self.real_open(path, flags, *args, **kwargs)
        self.opened.append((fd, str(path), flags))
        return fd

    def assert_all_closed(self):
        self.assertTrue(self.opened)
        for fd, _, _ in self.opened:
            with self.assertRaises(OSError):
                self.real_fstat(fd)

    def test_regular_file_is_pinned_and_reopened_only_via_procfs(self):
        with mock.patch('os.open', side_effect=self.traced_open):
            self.assertEqual(ReadOnlySystem().read(self.path, 64), b'original')
        self.assertEqual(len(self.opened), 2)
        pin, original_path, flags = self.opened[0]
        self.assertEqual(original_path, str(self.path))
        self.assertTrue(flags & os.O_PATH)
        self.assertEqual(self.opened[1][1], f'/proc/self/fd/{pin}')
        self.assertFalse(self.opened[1][2] & (os.O_WRONLY | os.O_RDWR | os.O_CREAT))
        self.assert_all_closed()

    def test_special_file_types_rejected_without_readable_open(self):
        # Simulate device/block/socket substitution; never create/open real devices.
        for mode in (stat.S_IFCHR, stat.S_IFBLK, stat.S_IFSOCK, stat.S_IFIFO, stat.S_IFDIR):
            with self.subTest(mode=mode):
                self.opened = []
                with mock.patch('os.open', side_effect=self.traced_open), \
                        mock.patch('os.fstat', return_value=SimpleNamespace(st_mode=mode)), \
                        mock.patch('os.read', side_effect=AssertionError('special file I/O forbidden')):
                    with self.assertRaises(InspectionError):
                        ReadOnlySystem().read(self.path, 64)
                self.assertEqual(len(self.opened), 1)
                self.assertTrue(self.opened[0][2] & os.O_PATH)
                self.assert_all_closed()

    def test_real_fifo_is_only_path_opened_and_never_read(self):
        fifo = self.root / 'fifo'
        os.mkfifo(fifo)
        with mock.patch('os.open', side_effect=self.traced_open), \
                mock.patch('os.read', side_effect=AssertionError('FIFO read forbidden')):
            with self.assertRaises(InspectionError):
                ReadOnlySystem().read(fifo, 64)
        self.assertEqual(len(self.opened), 1)
        self.assertTrue(self.opened[0][2] & os.O_PATH)
        self.assert_all_closed()

    def test_symlink_and_directory_rejected_before_readable_open(self):
        link = self.root / 'link'
        link.symlink_to(self.path)
        for path, error in ((link, OSError), (self.root, InspectionError)):
            self.opened = []
            with mock.patch('os.open', side_effect=self.traced_open):
                with self.assertRaises(error):
                    ReadOnlySystem().read(path, 64)
            self.assertEqual(len(self.opened), 1)
            self.assertTrue(self.opened[0][2] & os.O_PATH)
            self.assert_all_closed()

    def test_path_replaced_by_fifo_reads_original_pinned_inode(self):
        def substitute(path, flags, *args, **kwargs):
            if not flags & os.O_PATH:
                self.path.unlink()
                os.mkfifo(self.path)
            return self.traced_open(path, flags, *args, **kwargs)

        with mock.patch('os.open', side_effect=substitute):
            self.assertEqual(ReadOnlySystem().read(self.path, 64), b'original')
        self.assertTrue(stat.S_ISFIFO(self.path.stat().st_mode))
        self.assertEqual(len(self.opened), 2)
        self.assert_all_closed()

    def test_missing_o_path_fails_without_fallback(self):
        with mock.patch('robot_ops.inspection.os.O_PATH', 0), mock.patch('os.open') as opening:
            with self.assertRaises(InspectionError):
                ReadOnlySystem().read(self.path, 64)
            opening.assert_not_called()

    def test_pin_fstat_error_closes_descriptor(self):
        with mock.patch('os.open', side_effect=self.traced_open), \
                mock.patch('os.fstat', side_effect=PermissionError(SECRET)):
            with self.assertRaises(OSError):
                ReadOnlySystem().read(self.path, 64)
        self.assertEqual(len(self.opened), 1)
        self.assert_all_closed()

    def test_procfs_reopen_failure_closes_pin_without_path_fallback(self):
        calls = []

        def fail_reopen(path, flags, *args, **kwargs):
            calls.append(str(path))
            if not flags & os.O_PATH:
                raise PermissionError(SECRET)
            return self.traced_open(path, flags, *args, **kwargs)

        with mock.patch('os.open', side_effect=fail_reopen):
            with self.assertRaises(OSError):
                ReadOnlySystem().read(self.path, 64)
        self.assertEqual(len(calls), 2)
        self.assertTrue(calls[1].startswith('/proc/self/fd/'))
        self.assertEqual(calls.count(str(self.path)), 1)
        self.assert_all_closed()

    def test_reopened_descriptor_mismatch_or_fstat_error_closes_both(self):
        info = self.path.stat()
        mismatches = (SimpleNamespace(st_mode=stat.S_IFREG, st_dev=info.st_dev, st_ino=info.st_ino + 1),
                      SimpleNamespace(st_mode=stat.S_IFCHR), OSError(SECRET))
        for second in mismatches:
            self.opened = []
            with mock.patch('os.open', side_effect=self.traced_open), \
                    mock.patch('os.fstat', side_effect=[info, second]):
                with self.assertRaises((InspectionError, OSError)):
                    ReadOnlySystem().read(self.path, 64)
            self.assertEqual(len(self.opened), 2)
            self.assert_all_closed()

    def test_read_error_and_size_limit_close_all_descriptors(self):
        with mock.patch('os.open', side_effect=self.traced_open), \
                mock.patch('os.read', side_effect=OSError(SECRET)):
            with self.assertRaises(OSError):
                ReadOnlySystem().read(self.path, 64)
        self.assertEqual(len(self.opened), 2)
        self.assert_all_closed()
        self.opened = []
        with mock.patch('os.open', side_effect=self.traced_open):
            with self.assertRaises(InspectionError):
                ReadOnlySystem().read(self.path, 1)
        self.assertEqual(len(self.opened), 1)
        self.assert_all_closed()

    def test_growth_after_stat_is_still_bounded(self):
        info = self.path.stat()
        size_unknown = SimpleNamespace(st_mode=info.st_mode, st_dev=info.st_dev,
                                       st_ino=info.st_ino, st_size=0)
        with mock.patch('os.open', side_effect=self.traced_open), \
                mock.patch('os.fstat', return_value=size_unknown):
            with self.assertRaises(InspectionError):
                ReadOnlySystem().read(self.path, 2)
        self.assert_all_closed()


if __name__ == '__main__':
    unittest.main()
