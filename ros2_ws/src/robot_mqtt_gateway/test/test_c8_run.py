"""Bounded orchestration with fake Docker/processes; only temporary evidence/DB."""

import io
import json
import os
import subprocess
from unittest import mock

from helpers import GatewayCase, canonical, result_ack
from test_c8 import load_source
from robot_mqtt_gateway.observation import inspect_ack


class Child:
    def __init__(self):
        self.code = None
        self.terminated = self.killed = False

    def poll(self):
        return self.code

    def wait(self, timeout):
        if self.code is None:
            raise subprocess.TimeoutExpired('simulated-client', timeout)
        return self.code

    def terminate(self):
        self.terminated = True
        self.code = -15

    def kill(self):
        self.killed = True
        self.code = -9


class Docker:
    ros_id, gateway_id = 'a' * 64, 'b' * 64

    def __init__(self, module, directory, ros_event):
        self.module, self.directory, self.ros_event = module, directory, ros_event
        self.calls, self.children = [], []
        self.finish = True
        self.fail_stop = self.fail_down = self.no_owner = False
        self.running = False
        self.ready = dict(instance='c' * 32, pid=1, start='789', observed_monotonic=100,
                          expected_command_ids=[1, 2, 3], lifecycle='running', mqtt_connected=True,
                          ros_wait_graph_ready=True, authority_valid=True, clock_consistent=True)

    def write(self, name, rows):
        (self.directory / name).write_text(''.join(canonical(row) + '\n' for row in rows))

    def inspect(self, ident):
        ros = ident == self.ros_id
        return dict(id=ident, name='/gfa26se22-hsmibot-ros' if ros else '/hsmibot-c8-mqtt-gateway',
                    started_at='2026-10-26T01:00:00Z' if ros else
                        ('2026-10-26T01:01:00Z' if self.running or self.children else '0001-01-01T00:00:00Z'),
                    finished_at='2026-10-26T01:02:00Z', status='running' if ros or self.running else 'exited',
                    running=ros or self.running, pid=123 if ros or self.running else 0,
                    exit_code=0, oom_killed=False, error='', restart_count=0, restart_policy='no')

    def start_child(self, args, path):
        child = Child()
        self.children.append(child)
        if 'launch' in args:
            self.write(path.name, [dict(event='OWNED_WAIT_AGENT_LAUNCHED', pid=123, start='456')])
        else:
            self.write(path.name, [dict(event='OWNED_WAIT_AGENT_OBSERVED', pid=123, start='456', readiness_verified=False)])
        return child

    def call(self, *args, timeout=5, include_stderr=False):
        self.calls.append((args, timeout))
        if args[0] == 'start':
            self.running = True
        elif args[0] == 'stop':
            if self.fail_stop:
                raise subprocess.TimeoutExpired('simulated-stop', timeout)
            self.running = False
        elif 'status' in args and self.no_owner:
            raise subprocess.CalledProcessError(2, 'simulated-owner')
        elif 'down' in args:
            if self.fail_down or self.no_owner:
                raise subprocess.CalledProcessError(2, 'simulated-owner')
            self.children[0].code = 0
            self.children[1].code = 0
            self.write('agent-launch.log', [dict(event='OWNED_WAIT_AGENT_LAUNCHED', pid=123, start='456'),
                dict(event='OWNED_WAIT_AGENT_REAPED', pid=123, start='456', exit_code=0, bounded_out=False)])
            self.write('agent-observer.log', [dict(event='OWNED_WAIT_AGENT_OBSERVED', pid=123, start='456', readiness_verified=False),
                dict(event='OWNED_WAIT_AGENT_EXIT_CONFIRMED', pid=123, start='456', exit_code=None)])
        elif 'ready' in args:
            if self.finish:
                (self.directory / 'request-stop').write_bytes(b'STOP\n')
            return canonical(self.ready).encode()
        elif args[0] == 'logs':
            return (canonical(self.ros_event) + '\n').encode()
        return b''


class RunTests(GatewayCase):
    def setUp(self):
        super().setUp()
        previous = os.umask(0o077)
        self.addCleanup(os.umask, previous)
        self.module = load_source('c8_run_fixture', 'ops/mqtt/c8_run.py')
        self.directory_run = self.directory / 'run'
        self.actual = dict(event='ROS_WAIT_RESULT_ACCEPTED', workflow_id='w', step_id='s',
                           status='SUCCEEDED', output=dict(action='WAIT', duration_seconds=1, reason='DELAY'))
        self.docker = Docker(self.module, self.directory_run, self.actual)
        self.run = self.module.Run(self.directory_run, self.docker.ros_id, self.docker.gateway_id,
                                  [1, 2, 3], self.docker, clock=lambda: self.clock.mono,
                                  sleep=self.clock.advance, lock_path=self.directory / 'launch.lock')

    def execute(self):
        with mock.patch('sys.stdout', new=io.StringIO()):
            return self.run.execute()

    def test_single_launch_explicit_stop_and_all_owned_exits(self):
        self.assertEqual(self.execute(), 0)
        calls = [args for args, _ in self.docker.calls]
        self.assertEqual(sum(args[0] == 'start' for args in calls), 1)
        self.assertEqual(len(self.docker.children), 2)
        self.assertTrue(any('down' in args and '123' in args and '456' in args for args in calls))
        report = json.loads((self.directory_run / 'run.json').read_text())
        self.assertFalse(report['execution_success_verified'])
        self.assertIsNone(report['primary_failure'])

    def test_readonly_gateway_uses_baked_observer_without_archive_copy(self):
        call = self.docker.call
        def readonly(*args, **kwargs):
            if args[0] == 'cp':
                raise subprocess.CalledProcessError(1, args, stderr=b'container rootfs is marked read-only')
            return call(*args, **kwargs)
        with mock.patch.object(self.docker, 'call', side_effect=readonly):
            self.assertEqual(self.execute(), 0)
        calls = [args for args, _ in self.docker.calls]
        self.assertTrue(any('ready' in args and '/usr/local/bin/c8-observe.py' in args for args in calls))
        root = self.module.Path(__file__).resolve().parents[4]
        self.assertIn('COPY ops/mqtt/c8_observe.py /usr/local/bin/c8-observe.py',
                      (root / 'docker/robot-mqtt-gateway.Dockerfile').read_text())
        self.assertIn('!ops/mqtt/c8_observe.py',
                      (root / 'docker/robot-mqtt-gateway.Dockerfile.dockerignore').read_text())

    def test_early_docker_failure_is_saved_before_cleanup_with_original_streams(self):
        call = self.docker.call
        def fail(*args, **kwargs):
            if args[0] == 'start':
                call(*args, **kwargs)  # Ambiguous start: cleanup must still run.
                raise subprocess.CalledProcessError(1, ['docker', *args],
                    output=b'start stdout\n', stderr=b'underlying daemon failure\n')
            if args[0] == 'logs':
                row = json.loads((self.directory_run / 'failure.json').read_text())
                self.assertEqual(row['stage'], 'gateway_start')
                self.assertEqual(row['returncode'], 1)
                self.assertEqual(row['stderr'], 'underlying daemon failure\n')
                self.assertIn('CalledProcessError', row['traceback'])
            return call(*args, **kwargs)
        with mock.patch.object(self.docker, 'call', side_effect=fail):
            self.assertEqual(self.execute(), 2)
        self.assertFalse(self.docker.running)
        self.assertTrue(any('down' in args for args, _ in self.docker.calls))

    def test_failed_readiness_retains_last_observer_exception_and_pre_stop_logs(self):
        call = self.docker.call
        def unready(*args, **kwargs):
            if 'ready' in args:
                raise subprocess.CalledProcessError(2, ['docker', *args],
                    stderr=b'Traceback: PermissionError: unsafe snapshot\n')
            if args[0] == 'logs':
                self.assertTrue(kwargs['include_stderr'])
                return b'python ROS exception on stderr\n'
            if args[0] == 'stop':
                self.assertIn('ROS exception', (self.directory_run / 'gateway-before-stop.log').read_text())
            return call(*args, **kwargs)
        with mock.patch.object(self.docker, 'call', side_effect=unready):
            self.assertEqual(self.execute(), 2)
        self.assertEqual(self.run.primary, 'OBSERVATION_DEADLINE')
        row = json.loads((self.directory_run / 'gateway-observation-error.json').read_text())
        self.assertIn('PermissionError', row['stderr'])
        self.assertEqual(row['stage'], 'gateway_readiness')
        self.assertTrue(json.loads((self.directory_run / 'gateway-before-stop.json').read_text())['running'])
        self.assertFalse((self.directory_run / 'ready.json').exists())

    def test_docker_logs_include_stderr_but_other_calls_keep_streams_separate(self):
        docker = self.module.Docker()
        with mock.patch.object(self.module.subprocess, 'run', return_value=mock.Mock(stdout=b'logs')) as run:
            docker.call('logs', 'reserved', include_stderr=True)
            self.assertEqual(run.call_args.kwargs['stderr'], subprocess.STDOUT)
            docker.call('inspect', 'reserved')
            self.assertEqual(run.call_args.kwargs['stderr'], subprocess.PIPE)

    def test_deadline_preserved_when_gateway_stop_fails_agent_cleanup_still_runs(self):
        self.docker.finish, self.docker.fail_stop = False, True
        self.assertEqual(self.execute(), 2)
        self.assertEqual(self.run.primary, 'OBSERVATION_DEADLINE')
        self.assertIn('GATEWAY_STOP_OR_EXIT', self.run.cleanup_errors)
        self.assertTrue(any('down' in args for args, _ in self.docker.calls))
        self.assertLess(self.clock.mono, 162)

    def test_missing_matching_agent_owner_never_starts_gateway_or_retries_agent(self):
        self.docker.no_owner = True
        self.assertEqual(self.execute(), 2)
        self.assertFalse(any(args[0] == 'start' for args, _ in self.docker.calls))
        self.assertEqual(len(self.docker.children), 1)
        self.assertTrue(self.docker.children[0].terminated)

    def test_conflicting_evidence_directory_and_running_gateway_fail_before_launch(self):
        self.directory_run.mkdir()
        with self.assertRaises(FileExistsError):
            self.execute()
        self.directory_run.rmdir()
        self.docker.running = True
        self.assertEqual(self.execute(), 2)
        self.assertEqual(self.docker.children, [])
        self.assertFalse(any(args[0] == 'stop' for args, _ in self.docker.calls))

    def test_changed_gateway_launch_does_not_authorize_stop(self):
        inspect = self.docker.inspect
        def changed(ident):
            row = inspect(ident)
            if self.run.ready is not None and ident == self.docker.gateway_id:
                row['started_at'] = '2026-10-26T03:00:00Z'
            return row
        with mock.patch.object(self.docker, 'inspect', side_effect=changed):
            self.assertEqual(self.execute(), 2)
        self.assertFalse(any(args[0] == 'stop' for args, _ in self.docker.calls))
        self.assertTrue(any('down' in args for args, _ in self.docker.calls))

    def test_interruption_and_cleanup_failure_are_separate(self):
        self.docker.fail_down = True
        call = self.docker.call
        def interrupted(*args, **kwargs):
            if 'ready' in args:
                raise KeyboardInterrupt
            return call(*args, **kwargs)
        with mock.patch.object(self.docker, 'call', side_effect=interrupted):
            self.assertEqual(self.execute(), 2)
        self.assertEqual(self.run.primary, 'INTERRUPTED')
        self.assertIn('AGENT_DOWN', self.run.cleanup_errors)
        self.assertFalse(self.docker.running)

    def test_ros_restart_does_not_authorize_agent_signal_in_new_process_namespace(self):
        inspect = self.docker.inspect
        def changed(ident):
            row = inspect(ident)
            if self.run.ready is not None and ident == self.docker.ros_id:
                row['started_at'] = '2026-10-26T03:00:00Z'
            return row
        with mock.patch.object(self.docker, 'inspect', side_effect=changed):
            self.assertEqual(self.execute(), 2)
        self.assertFalse(any('down' in args for args, _ in self.docker.calls))
        self.assertIn('AGENT_DOWN', self.run.cleanup_errors)
        self.assertFalse(self.docker.running)

    def test_ambiguous_start_is_not_retried_and_reserved_gateway_cleanup_is_attempted(self):
        call = self.docker.call
        def uncertain(*args, **kwargs):
            result = call(*args, **kwargs)
            if args[0] == 'start':
                raise subprocess.TimeoutExpired('simulated-start', 5)
            return result
        with mock.patch.object(self.docker, 'call', side_effect=uncertain):
            self.assertEqual(self.execute(), 2)
        self.assertEqual(self.run.primary, 'DOCKER_OPERATION_TIMEOUT')
        self.assertEqual(sum(args[0] == 'start' for args, _ in self.docker.calls), 1)
        self.assertFalse(self.docker.running)
        self.assertIn('GATEWAY_STOP_OR_EXIT', self.run.cleanup_errors)

    def test_early_gateway_exit_retains_launch_logs_and_remains_failed(self):
        call, inspect = self.docker.call, self.docker.inspect
        def exited(ident):
            row = inspect(ident)
            if ident == self.docker.gateway_id and any(
                    args[0] == 'start' for args, _ in self.docker.calls):
                row.update(running=False, status='exited', pid=0, exit_code=2)
            return row
        def startup_error(*args, **kwargs):
            if args[0] == 'logs':
                return b'AMENT_TRACE_SETUP_FILES: parameter not set\n'
            return call(*args, **kwargs)
        with mock.patch.object(self.docker, 'inspect', side_effect=exited), \
                mock.patch.object(self.docker, 'call', side_effect=startup_error):
            self.assertEqual(self.execute(), 2)
        report = json.loads((self.directory_run / 'run.json').read_text())
        self.assertEqual(report['gateway_started_at'], '2026-10-26T01:01:00Z')
        self.assertEqual(report['primary_failure'], 'LAUNCH_OR_OBSERVATION_FAILED')
        self.assertEqual(report['cleanup_failures'], ['GATEWAY_STOP_OR_EXIT'])
        self.assertFalse(report['execution_success_verified'])
        self.assertTrue((self.directory_run / 'owners.json').is_file())
        self.assertEqual(json.loads((self.directory_run / 'gateway-exit.json').read_text())['exit_code'], 2)
        self.assertIn('AMENT_TRACE_SETUP_FILES', (self.directory_run / 'gateway.log').read_text())
        self.assertFalse(any(args[0] == 'stop' for args, _ in self.docker.calls))
        self.assertTrue(any(args[0] == 'wait' for args, _ in self.docker.calls))
        self.assertTrue(any('down' in args for args, _ in self.docker.calls))
        self.assertTrue(all(child.code == 0 for child in self.docker.children))

    def test_failed_agent_down_diagnostics_are_preserved_without_exit_claim(self):
        call = self.docker.call
        def failed(*args, **kwargs):
            if 'down' in args:
                raise subprocess.CalledProcessError(2, 'simulated-owner',
                    output=b'OWNED_WAIT_AGENT_OBSERVED\n', stderr=b'NO_VERIFIED_WAIT_AGENT_OWNER\n')
            return call(*args, **kwargs)
        with mock.patch.object(self.docker, 'call', side_effect=failed):
            self.assertEqual(self.execute(), 2)
        self.assertIn('AGENT_DOWN', self.run.cleanup_errors)
        self.assertIn('NO_VERIFIED_WAIT_AGENT_OWNER', (self.directory_run / 'agent-down.log').read_text())
        self.assertIn('OBSERVER', self.run.cleanup_errors)
        self.assertIn('AGENT_SUPERVISOR', self.run.cleanup_errors)

    def test_incomplete_live_json_event_is_not_an_owned_start(self):
        self.directory_run.mkdir()
        path = self.directory_run / 'agent-launch.log'
        path.write_bytes(b'{"event":"OWNED_WAIT_AGENT_LAUNCHED",')
        self.assertIsNone(self.run.launch_event())

    def collection(self):
        self.complete()
        self.receive(result_ack(self.cmd), kind='RESULT_ACK')
        row = self.journal.get(1)
        self.actual.update(workflow_id=row['ros_workflow'], step_id=row['ros_step'])
        self.assertEqual(self.execute(), 0)
        self.journal.close()
        values = dict(command=self.cmd, result=json.loads(row['result']), ack=result_ack(self.cmd),
                      journal=inspect_ack(self.directory, self.config.namespace, [1, 2, 3]))
        paths = []
        for name, value in values.items():
            path = self.directory / (name + '.json')
            path.write_text(canonical(value))
            paths.append(path)
        return paths

    def test_correlates_real_temporary_acked_state_backend_frames_ros_and_both_exits(self):
        paths = self.collection()
        result = self.module.collect(self.directory_run, *paths, namespace=self.config.namespace)
        self.assertTrue(result['robot_evidence_complete'])
        self.assertFalse(result['backend_database_success_verified'])
        self.assertFalse(result['c8_live_go'])

    def test_no_postrun_artifacts_are_required_to_launch_but_missing_evidence_fails_collection(self):
        self.assertEqual(self.execute(), 0)
        with self.assertRaises(OSError):
            self.module.collect(self.directory_run, *([self.directory / 'not-yet-generated'] * 4))

    def test_missing_conflicting_and_failed_evidence_never_completes_collection(self):
        paths = self.collection()
        cases = [('ack.json', dict(commandId=9)), ('journal.json', dict(state='RESULT')),
                 ('journal.json', dict(namespace='wrong')), ('journal.json', dict(result_sha256='wrong')),
                 ('journal.json', dict(ros_step='wrong')),
                 ('run/run.json', dict(primary_failure='OBSERVATION_DEADLINE')),
                 ('run/run.json', dict(cleanup_failures=['GATEWAY_STOP_OR_EXIT'])),
                 ('run/ready.json', dict(instance='wrong')),
                 ('run/gateway-exit.json', dict(exit_code=137))]
        for name, changes in cases:
            path = self.directory / name
            original = path.read_bytes()
            path.write_text(canonical(dict(json.loads(original), **changes)))
            with self.subTest(name=name, changes=changes), self.assertRaises(ValueError):
                self.module.collect(self.directory_run, *paths, namespace=self.config.namespace)
            path.write_bytes(original)
        for name in ('agent-observer.log', 'agent-launch.log', 'gateway.log'):
            path = self.directory_run / name
            original = path.read_bytes()
            path.write_bytes(b'')
            with self.subTest(name=name), self.assertRaises(ValueError):
                self.module.collect(self.directory_run, *paths, namespace=self.config.namespace)
            path.write_bytes(original)
        path = self.directory_run / 'gateway.log'
        actual = dict(self.actual, output=dict(action='WAIT', duration_seconds=True, reason='DELAY'))
        path.write_text(canonical(actual) + '\n')
        with self.assertRaises(ValueError):
            self.module.collect(self.directory_run, *paths, namespace=self.config.namespace)

    def test_supervisor_reaps_only_its_direct_child_and_reports_timeout_as_failure(self):
        owner = load_source('c8_supervisor_fixture', 'ops/mqtt/c8_agent_owner.py')
        child = mock.Mock(pid=123)
        with mock.patch.dict(os.environ, {'HSMIBOT_C8_LIVE_APPROVED': 'YES'}), \
                mock.patch.object(owner.subprocess, 'Popen', return_value=child) as start, \
                mock.patch.object(owner.Path, 'read_text', return_value='123 (bash) S ' + ' '.join(['0'] * 18 + ['456'])), \
                mock.patch('sys.stdout', new=io.StringIO()) as output:
            child.wait.side_effect = [subprocess.TimeoutExpired('child', 90), 0]
            self.assertEqual(owner.main(['launch']), 124)
            start.assert_called_once_with(['bash', '/tmp/hsmibot-c8-agent.sh'])
            child.terminate.assert_called_once()
            child.kill.assert_not_called()
            events = [json.loads(line) for line in output.getvalue().splitlines()]
            self.assertTrue(events[-1]['bounded_out'])
            child.reset_mock()
            child.wait.side_effect = [subprocess.TimeoutExpired('child', 90),
                                      subprocess.TimeoutExpired('child', 5), -9]
            self.assertEqual(owner.main(['launch']), 124)
            child.kill.assert_called_once()

    def test_supervisor_requires_explicit_approval_and_never_installs_or_starts_on_help(self):
        owner = load_source('c8_supervisor_approval_fixture', 'ops/mqtt/c8_agent_owner.py')
        with mock.patch.dict(os.environ, {}, clear=True), mock.patch.object(owner.subprocess, 'Popen') as start, \
                mock.patch('sys.stderr', new=io.StringIO()):
            self.assertEqual(owner.main(['launch']), 2)
            start.assert_not_called()
        with mock.patch.object(self.module, 'Run') as run, mock.patch('sys.stdout', new=io.StringIO()):
            with self.assertRaises(SystemExit) as exit:
                self.module.main(['run', '--help'])
            self.assertEqual(exit.exception.code, 0)
            run.assert_not_called()
