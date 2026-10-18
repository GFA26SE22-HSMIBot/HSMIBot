"""Offline supervision fixtures only; no live Docker, ROS or database access."""

import ast
import copy
import io
import json
from pathlib import Path
import unittest
from unittest import mock

import test_inspection as fixtures
from robot_ops.__main__ import main
from robot_ops.inspection import (
    ALLOWED_COMMANDS, CONTAINER, TOP_COMMAND, CommandResult, InspectionError,
    ReadOnlySystem,
)
from robot_ops import supervision as s


class System(fixtures.FixtureSystem):
    def __init__(self):
        super().__init__(Path('/offline-fixture-only'))
        self.rows = [dict(id='a' * 64, name=CONTAINER, state='exited')]
        self.container = dict(
            id='a' * 64, name='/' + CONTAINER, status='exited', running=False,
            image_id=s.ROS_IMAGE_ID, image_ref='gfa26se22-hsmibot-humble:aurora930',
            user='ubuntu', restarts=0, restart_policy='no', exit_code=0,
            oom_killed=False, started_at='2026-10-17T00:00:00.000Z',
            finished_at='2026-10-18T00:00:00.000Z')
        self.image = dict(id='sha256:' + 'b' * 64, os='linux', architecture='arm64', tags=[s.GATEWAY_TAG])
        self.overrides = {}
        self.counts = {}

    def run(self, argv, timeout):
        assert argv in s.SUPERVISION_COMMANDS
        assert 0 < timeout <= 3
        self.calls.append(argv)
        self.counts[argv] = self.counts.get(argv, 0) + 1
        if argv in self.overrides:
            override = self.overrides[argv]
            return override(self.counts[argv]) if callable(override) else override
        if argv == s.INVENTORY_COMMAND:
            raw = ''.join(json.dumps(row) + '\n' for row in self.rows).encode()
        elif argv == s.CONTAINER_COMMAND:
            raw = json.dumps(self.container).encode()
        elif argv == s.IMAGE_COMMAND:
            raw = json.dumps(self.image).encode()
        else:
            return self.top_result
        return CommandResult('OK', raw, 100.0)


class SupervisionTests(unittest.TestCase):
    def setUp(self):
        self.system = System()
        self.supervisor = s.Supervisor(system=self.system, monotonic=lambda: 100.0,
                                       utc_now=lambda: '2026-10-18T00:00:00.000Z')

    def running(self, rows=None):
        self.system.rows[0]['state'] = 'running'
        self.system.container.update(status='running', running=True,
                                     finished_at='0001-01-01T00:00:00Z')
        self.system.processes(rows if rows is not None else [
            (11, ['/usr/bin/python3', '/opt/install/lib/robot_agent/robot_agent_node'], 'S'),
            (12, ['/usr/bin/python3', '/opt/robot-gateway/install/robot_gateway/lib/robot_gateway/robot_gateway_node'], 'S')])

    def assess(self):
        report = self.supervisor.inspect()
        self.assertFalse(report['command_ready'])
        self.assertFalse(report['control_authorized'])
        self.assertEqual(report['actions'], [])
        self.assertIn(report['exit_code'], (2, 3))
        self.assertNotEqual(report['overall_status'], 'PASS')
        self.assertTrue(all(row['ownership'] == 'UNVERIFIED' for row in report['processes'].values()))
        self.assertEqual(report['gates']['backend_readiness'], 'UNVERIFIED')
        json.dumps(report, allow_nan=False)
        return report

    def codes(self, report):
        return {row['code'] for row in report['findings']}

    def test_expected_stopped_ros_never_means_command_ready(self):
        report = self.assess()
        self.assertEqual(report['overall_status'], 'BLOCKED')
        self.assertEqual(report['image_state'], 'IMAGE_READY')
        for row in report['processes'].values():
            self.assertEqual(row['state'], 'PROCESS_STOPPED')
            self.assertEqual(row['count'], 0)
        self.assertNotIn(TOP_COMMAND, self.system.calls)
        self.assertIn('ROS_CONTAINER_STOPPED_INTENT_UNVERIFIED', self.codes(report))
        self.assertEqual(self.system.reads, [])

    def test_both_missing_from_complete_running_snapshot(self):
        self.running([(1, ['sleep', 'infinity'], 'S')])
        report = self.assess()
        self.assertEqual(report['overall_status'], 'BLOCKED')
        self.assertEqual([row['state'] for row in report['processes'].values()], ['PROCESS_STOPPED'] * 2)

    def test_exactly_one_each_observed_without_ownership(self):
        self.running()
        report = self.assess()
        self.assertEqual(report['overall_status'], 'UNVERIFIED')
        for row in report['processes'].values():
            self.assertEqual(row['state'], 'PROCESS_RUNNING')
            self.assertEqual(row['count'], 1)
            self.assertEqual(row['singleton'], 'PASS')
            self.assertEqual(row['scope'], 'named_ros_container_only')
        self.assertTrue(all(value == 'UNVERIFIED' for value in report['gates'].values()))

    def test_duplicate_agent_or_gateway_blocks(self):
        for role in ('agent', 'gateway'):
            with self.subTest(role=role):
                self.setUp()
                package = 'robot_' + role
                self.running([(pid, ['/usr/bin/python3', f'/opt/lib/{package}/{package}_node'], 'S')
                              for pid in (11, 12)])
                report = self.assess()
                self.assertEqual(report['processes'][role]['count'], 2)
                self.assertEqual(report['processes'][role]['state'], 'BLOCKED')
                self.assertIn('DUPLICATE_PROCESSES', self.codes(report))

    def test_stopped_or_zombie_process_blocks(self):
        for state in ('T', 't', 'Z', 'X', 'x'):
            self.running([(11, ['/opt/lib/robot_agent/robot_agent_node'], state)])
            self.assertEqual(self.assess()['processes']['agent']['state'], 'BLOCKED')

    def test_extra_containers_block_without_assigning_gateway_owner(self):
        for name in ('gfa26se22-hsmibot-gateway', 'renamed-clone', 'unreviewed-other-service'):
            self.system.rows = [self.system.rows[0], dict(id='c' * 64, name=name, state='exited')]
            report = self.assess()
            self.assertIn('UNREVIEWED_ADDITIONAL_CONTAINERS', self.codes(report))
            self.assertNotIn(name, json.dumps(report))

    def test_missing_ros_container_blocks_without_claiming_stopped_process(self):
        self.system.rows = []
        report = self.assess()
        self.assertIn('ROS_CONTAINER_MISSING', self.codes(report))
        self.assertEqual(report['processes']['agent']['state'], 'READINESS_UNVERIFIED')
        self.assertNotIn(s.CONTAINER_COMMAND, self.system.calls)
        self.assertNotIn(TOP_COMMAND, self.system.calls)

    def test_docker_failure_redacted_and_no_process_probe(self):
        for code in ('DOCKER_MISSING', 'PERMISSION_DENIED', 'COMMAND_TIMEOUT', fixtures.SECRET):
            self.system.overrides[s.INVENTORY_COMMAND] = CommandResult(code, fixtures.SECRET.encode(), 100.0)
            report = self.assess()
            self.assertEqual(report['overall_status'], 'UNVERIFIED')
            self.assertEqual(report['processes']['agent']['count'], None)
            self.assertNotIn(fixtures.SECRET, json.dumps(report))
            self.assertNotIn(TOP_COMMAND, self.system.calls)

    def test_missing_or_malformed_image_is_not_image_ready(self):
        for result in (CommandResult('COMMAND_FAILED'), CommandResult('OK', b'{}', 100.0)):
            self.system.overrides[s.IMAGE_COMMAND] = result
            self.assertEqual(self.assess()['image_state'], 'READINESS_UNVERIFIED')

    def test_wrong_image_platform_or_tag_blocks(self):
        for field, value in (('os', 'windows'), ('architecture', 'amd64'), ('tags', ['different:tag'])):
            original = self.system.image[field]
            self.system.image[field] = value
            report = self.assess()
            self.assertEqual(report['image_state'], 'BLOCKED')
            self.assertIn('UNEXPECTED_IMAGE_PLATFORM_OR_TAG', self.codes(report))
            self.system.image[field] = original

    def test_unexpected_container_image_reference_id_or_user_blocks(self):
        for field, value in (('image_ref', 'unexpected:tag'), ('image_id', 'sha256:' + 'd' * 64), ('user', 'root')):
            original = self.system.container[field]
            self.system.container[field] = value
            self.assertIn('UNEXPECTED_IMAGE_OR_USER', self.codes(self.assess()))
            self.system.container[field] = original

    def test_restart_history_or_auto_policy_blocks(self):
        for field, value, code in (
            ('restarts', 1, 'RESTART_HISTORY_REQUIRES_REVIEW'),
            ('restart_policy', 'always', 'AUTOMATIC_OR_UNKNOWN_RESTART_POLICY'),
            ('restart_policy', 'unless-stopped', 'AUTOMATIC_OR_UNKNOWN_RESTART_POLICY'),
            ('restart_policy', 'on-failure', 'AUTOMATIC_OR_UNKNOWN_RESTART_POLICY'),
            ('restart_policy', '', 'AUTOMATIC_OR_UNKNOWN_RESTART_POLICY')):
            original = self.system.container[field]
            self.system.container[field] = value
            self.assertIn(code, self.codes(self.assess()))
            self.system.container[field] = original

    def test_crash_and_oom_are_observations_not_recovery_actions(self):
        for field, value in (('exit_code', 137), ('oom_killed', True)):
            original = self.system.container[field]
            self.system.container[field] = value
            self.assertIn('EXIT_FAILURE_OR_OOM_OBSERVED', self.codes(self.assess()))
            self.system.container[field] = original

    def test_no_restart_history_does_not_prove_no_process_crash(self):
        self.running()
        report = self.assess()
        self.assertEqual(report['gates']['restart_history'], 'UNVERIFIED')
        self.assertIn('NO_DURABLE_RESTART_BASELINE', self.codes(report))

    def test_stale_missing_future_or_invalid_ownership_observation(self):
        self.running()
        for stamp in (None, 69.0, 101.0, float('nan'), float('inf')):
            self.system.top_result = CommandResult('OK', self.system.top_result.output, stamp)
            report = self.assess()
            self.assertEqual(report['processes']['agent']['state'], 'READINESS_UNVERIFIED')
            self.assertEqual(report['processes']['agent']['count'], None)
            self.assertIn('INCOMPLETE_OR_STALE_PROCESS_SCAN', self.codes(report))

    def test_stale_inventory_never_supplies_membership(self):
        self.system.overrides[s.INVENTORY_COMMAND] = CommandResult(
            'OK', (json.dumps(self.system.rows[0]) + '\n').encode(), 69.0)
        report = self.assess()
        self.assertNotIn(s.CONTAINER_COMMAND, self.system.calls)
        self.assertIn('STALE_OR_MISSING_OBSERVATION', self.codes(report))

    def test_invalid_top_or_pid_race_cannot_claim_absence(self):
        self.running()
        self.system.top_result = CommandResult('OK', b'PID COMMAND\n11 python\n11 python\n', 100.0)
        self.assertEqual(self.assess()['processes']['agent']['count'], None)
        self.running()
        self.system.proc['/proc/11/stat'] = [fixtures.proc_stat(11, ticks=1), fixtures.proc_stat(11, ticks=2)]
        self.assertEqual(self.assess()['processes']['agent']['state'], 'READINESS_UNVERIFIED')

    def test_unreadable_process_cannot_claim_singleton(self):
        self.running()
        self.system.proc['/proc/11/cmdline'] = PermissionError('private')
        report = self.assess()
        self.assertEqual(report['processes']['gateway']['singleton'], 'UNVERIFIED')
        self.assertEqual(report['processes']['gateway']['count'], None)

    def test_missing_dds_persistence_and_authority_stay_unverified(self):
        self.running()
        report = self.assess()
        for gate in ('ownership', 'global_singleton', 'dds_isolation', 'persistence_migration', 'resources', 'runtime_configuration'):
            self.assertEqual(report['gates'][gate], 'UNVERIFIED')
        self.assertNotIn('IMAGE_READY', [row['state'] for row in report['processes'].values()])

    def test_container_changes_discard_process_findings(self):
        self.running()
        original = copy.deepcopy(self.system.container)
        for field, value in (('id', 'b' * 64), ('restarts', 1), ('started_at', '2026-10-18T01:00:00Z')):
            changed = dict(original, **{field: value})
            self.system.counts = {}
            self.system.overrides[s.CONTAINER_COMMAND] = lambda n: CommandResult(
                'OK', json.dumps(original if n == 1 else changed).encode(), 100.0)
            report = self.assess()
            self.assertIn('CONTAINER_STABILITY_UNPROVEN', self.codes(report))
            self.assertEqual(report['processes']['agent']['count'], None)
            self.assertNotIn('identities', report['processes']['agent'])

    def test_stale_at_report_assembly_withdraws_positive_states(self):
        self.running()
        clock = [100.0]
        self.supervisor.monotonic = lambda: clock[0]
        def inventory_then_advance(n):
            if n == 2:
                clock[0] = 131.0
            return CommandResult('OK', (json.dumps(self.system.rows[0]) + '\n').encode(), clock[0])
        self.system.overrides[s.INVENTORY_COMMAND] = inventory_then_advance
        report = self.assess()
        self.assertEqual(report['image_state'], 'READINESS_UNVERIFIED')
        self.assertEqual(report['processes']['agent']['count'], None)
        self.assertEqual(report['container']['stability'], 'UNVERIFIED')

    def test_supervision_help_exits_without_observations(self):
        with mock.patch('sys.stdout', new=io.StringIO()), self.assertRaises(SystemExit) as raised:
            main(['supervise', '--help'], supervisor=self.supervisor)
        self.assertEqual(raised.exception.code, 0)
        self.assertEqual(self.system.calls, [])

    def test_inventory_changes_discard_process_findings(self):
        self.running()
        before = (json.dumps(self.system.rows[0]) + '\n').encode()
        self.system.overrides[s.INVENTORY_COMMAND] = lambda n: CommandResult('OK', before if n == 1 else b'', 100.0)
        report = self.assess()
        self.assertIn('INVENTORY_STABILITY_UNPROVEN', self.codes(report))
        self.assertEqual(report['processes']['agent']['count'], None)

    def test_list_inspect_contradiction_rejects_process_scan(self):
        self.system.container['id'] = 'c' * 64
        report = self.assess()
        self.assertIn('CONTAINER_CHANGED_DURING_INSPECTION', self.codes(report))
        self.assertNotIn(TOP_COMMAND, self.system.calls)

    def test_malformed_container_response_never_reaches_top(self):
        for value in (b'{}', b'[]', b'not json', b'{"id":1,"id":2}', b'x' * 65537):
            self.system.overrides[s.CONTAINER_COMMAND] = CommandResult('OK', value, 100.0)
            report = self.assess()
            self.assertIn('MALFORMED_OR_CONTRADICTORY_EVIDENCE', self.codes(report))
            self.assertNotIn(TOP_COMMAND, self.system.calls)

    def test_paused_restarting_dead_or_removing_is_not_stopped_ready(self):
        for state in ('paused', 'restarting', 'dead', 'removing'):
            self.system.rows[0]['state'] = state
            self.system.container['status'] = state
            report = self.assess()
            self.assertEqual(report['processes']['agent']['state'], 'READINESS_UNVERIFIED')
            self.assertEqual(report['overall_status'], 'BLOCKED')
            self.assertNotIn(TOP_COMMAND, self.system.calls)

    def test_deadline_exhaustion_schedules_no_queries(self):
        self.supervisor.monotonic = mock.Mock(side_effect=[0.0] + [100.0] * 30)
        report = self.assess()
        self.assertEqual(self.system.calls, [])
        self.assertEqual(report['image_state'], 'READINESS_UNVERIFIED')

    def test_passive_execution_cannot_write_spawn_or_open_runtime_database(self):
        self.running()
        with fixtures.passive_write_guard(self, []):
            self.assess()
        self.assertTrue(all(path.startswith('/proc/') for path in self.system.reads))
        self.assertTrue(set(self.system.calls) <= s.SUPERVISION_COMMANDS)

    def test_cli_json_and_human_keep_separate_schema(self):
        for json_mode in (True, False):
            out, err = io.StringIO(), io.StringIO()
            args = ['supervise'] + (['--json'] if json_mode else [])
            code = main(args, stdout=out, stderr=err, supervisor=self.supervisor)
            self.assertEqual(code, 2)
            if json_mode:
                report = json.loads(out.getvalue())
                self.assertEqual(report['report_kind'], 'passive_supervision')
                self.assertEqual(report['schema_version'], '1.0')
                self.assertFalse(report['command_ready'])
                self.assertNotIn('capabilities', report)
            else:
                self.assertIn('PROCESS_STOPPED', out.getvalue())
                self.assertIn('ownership=UNVERIFIED', out.getvalue())

    def test_invalid_supervision_options_fail_before_queries_and_redact(self):
        for args in (['--profile', fixtures.SECRET], ['--start'], ['--restart'], ['--owner', fixtures.SECRET]):
            out, err = io.StringIO(), io.StringIO()
            code = main(['supervise', '--json', *args], stdout=out, stderr=err, supervisor=self.supervisor)
            report = json.loads(out.getvalue())
            self.assertEqual(code, 64)
            self.assertEqual(report['overall_status'], 'BLOCKED')
            self.assertFalse(report['command_ready'])
            self.assertNotIn(fixtures.SECRET, out.getvalue() + err.getvalue())
        self.assertEqual(self.system.calls, [])

    def test_internal_error_is_redacted_and_fail_closed(self):
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(self.supervisor, 'inspect', side_effect=RuntimeError(fixtures.SECRET)):
            code = main(['supervise', '--json'], stdout=out, stderr=err, supervisor=self.supervisor)
        self.assertEqual(code, 70)
        self.assertFalse(json.loads(out.getvalue())['control_authorized'])
        self.assertNotIn(fixtures.SECRET, out.getvalue() + err.getvalue())


class ParserAndBoundaryTests(unittest.TestCase):
    def test_inventory_duplicate_id_name_unknown_fields_and_limits(self):
        row = dict(id='a' * 64, name=CONTAINER, state='exited')
        raw = lambda rows: ''.join(json.dumps(r) + '\n' for r in rows).encode()
        for value in (raw([row, row]), raw([row, dict(row, name='clone')]),
                      raw([row, dict(row, id='b' * 64)]), raw([dict(row, extra=True)]),
                      raw([dict(row, state='unknown')]), raw([dict(row, id='short')]),
                      raw([dict(row, name='bad\nname')]), b'\n', b'{}', b'[]\n',
                      b'{"id":1,"id":2}\n', raw([row]) * 129, b'x' * 65537):
            with self.subTest(raw=value[:100]), self.assertRaises((ValueError, TypeError)):
                s.inventory(value)
        self.assertEqual(s.inventory(b''), [])
        self.assertEqual(s.inventory(raw([row])), [row])

    def test_container_types_missing_fields_and_contradictions_reject(self):
        row = System().container
        for field in row:
            invalid = dict(row)
            invalid.pop(field)
            with self.subTest(missing=field), self.assertRaises(ValueError):
                s.container_record(json.dumps(invalid).encode())
        for field, value in (('running', True), ('oom_killed', 0), ('restarts', True),
                             ('restarts', -1), ('exit_code', False), ('exit_code', 256),
                             ('started_at', 'not a timestamp'),
                             ('finished_at', '2026-99-99T00:00:00Z'), ('name', '/other'),
                             ('restart_policy', '\n'), ('image_id', 'invalid')):
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                s.container_record(json.dumps(dict(row, **{field: value})).encode())

    def test_new_runner_allows_only_fixed_read_only_commands(self):
        for command in s.SUPERVISION_COMMANDS:
            child = fixtures.PipeChild(b'selected metadata')
            with mock.patch('subprocess.Popen', return_value=child) as popen:
                result = s.SupervisionSystem().run(command, 1)
            self.assertEqual(result.code, 'OK')
            args, kwargs = popen.call_args
            self.assertEqual(args[0], command)
            self.assertEqual(args[0][1:3], ('--host', 'unix:///var/run/docker.sock'))
            self.assertFalse(kwargs['shell'])
            self.assertEqual(kwargs['env']['HOME'], '/nonexistent')
            self.assertNotIn('DOCKER_HOST', kwargs['env'])

    def test_original_runner_allowlist_remains_unchanged(self):
        with mock.patch('subprocess.Popen') as popen:
            for command in s.SUPERVISION_COMMANDS - ALLOWED_COMMANDS:
                with self.assertRaises(InspectionError):
                    ReadOnlySystem().run(command, 1)
            popen.assert_not_called()

    def test_mutations_arbitrary_commands_and_argument_suffixes_reject(self):
        commands = [('docker', 'start', CONTAINER), ('docker', 'stop', CONTAINER),
                    ('docker', 'restart', CONTAINER), ('docker', 'exec', CONTAINER, 'true'),
                    ('docker', 'image', 'load'), ('docker', 'build', '.'),
                    ('ros2', 'launch'), ('kill', '11'),
                    s.INVENTORY_COMMAND + ('--filter', 'name=other')]
        with mock.patch('subprocess.Popen') as popen:
            for command in commands:
                with self.subTest(command=command), self.assertRaises(InspectionError):
                    s.SupervisionSystem().run(command, 1)
            popen.assert_not_called()

    def test_python_310_grammar(self):
        for path in (Path(s.__file__), Path(__file__)):
            ast.parse(path.read_text(), feature_version=(3, 10))
