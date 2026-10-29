"""Opt-in one-shot C8 launcher and offline evidence collector. Never dispatches."""

import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback

from robot_mqtt_gateway.observation import gateway_exited, private_path
from robot_mqtt_gateway.protocol import Rejected, canonical, decode, fingerprint, validate

OWNER = '/tmp/hsmibot-c8-agent-owner.py'
OBSERVE = '/usr/local/bin/c8-observe.py'
NAMESPACE = 'hsmibot-vps.tailefcec3.ts.net:8883/hsmibot/v2'
FORMAT = ('{"id":{{json .Id}},"name":{{json .Name}},"started_at":{{json .State.StartedAt}},'
          '"finished_at":{{json .State.FinishedAt}},"status":{{json .State.Status}},'
          '"running":{{json .State.Running}},"pid":{{json .State.Pid}},'
          '"exit_code":{{json .State.ExitCode}},"oom_killed":{{json .State.OOMKilled}},'
          '"error":{{json .State.Error}},"restart_count":{{json .RestartCount}},'
          '"restart_policy":{{json .HostConfig.RestartPolicy.Name}}}')


def require(condition, code):
    if not condition:
        raise ValueError(code)


def read(path):
    path = private_path(Path(path))
    require(path.stat().st_size <= 1048576, 'EVIDENCE_LIMIT')
    return path.read_bytes()


def events(path, prefix, live=False):
    result = []
    for line in read(path).splitlines(keepends=True):
        if live and not line.endswith(b'\n'):
            continue  # docker-exec may still be writing this event.
        if line.startswith(b'{'):
            row = decode(line, limit=16384)
            if row.get('event', '').startswith(prefix):
                result.append(row)
    return result


class Docker:
    def call(self, *args, timeout=5, include_stderr=False):
        return subprocess.run(['docker', *args], check=True, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT if include_stderr else subprocess.PIPE,
                              timeout=timeout).stdout

    def start_child(self, args, path):
        with path.open('xb') as output:
            return subprocess.Popen(['docker', *args], stdout=output, stderr=subprocess.STDOUT)

    def inspect(self, ident):
        return decode(self.call('inspect', '--format', FORMAT, ident), limit=16384)


class Run:
    def __init__(self, directory, ros, gateway, ids, docker=None,
                 clock=time.monotonic, sleep=time.sleep, lock_path='/tmp/hsmibot-c8-launch.lock'):
        self.directory = Path(directory)
        self.ros, self.gateway, self.ids = ros, gateway, ids
        self.docker, self.clock, self.sleep = docker or Docker(), clock, sleep
        self.lock_path = Path(lock_path)
        self.agent = self.observer = None
        self.started = False
        self.agent_owner = self.gateway_start = None
        self.ros_start = None
        self.primary, self.cleanup_errors = None, []
        self.ready = None
        self.stage = 'preflight'
        self.observation_error = None
        self.cleanup_details = []

    def save(self, name, row):
        path = self.directory / name
        with path.open('x') as output:
            json.dump(row, output, sort_keys=True)

    def owner(self, action, *args):
        return ['exec', '-u', 'ubuntu', self.ros, 'python3', '-B', OWNER, action, *args]

    def exception(self, exc):
        # Private evidence only; no locals/environment/config or credentials.
        row = dict(stage=self.stage, type=type(exc).__name__, message=str(exc),
                   traceback=''.join(traceback.format_exception(type(exc), exc, exc.__traceback__)))
        if isinstance(exc, (subprocess.CalledProcessError, subprocess.TimeoutExpired)):
            row.update(command=exc.cmd, returncode=getattr(exc, 'returncode', None))
            for name in ('stdout', 'stderr'):
                raw = getattr(exc, name, None) or b''
                row[name] = raw[:1048576].decode('utf-8', errors='replace') if isinstance(raw, bytes) else raw[:1048576]
        return row

    def gateway_logs(self, name):
        args = ['logs']
        if self.gateway_start is not None:
            args += ['--since', self.gateway_start]
        raw = self.docker.call(*args, self.gateway, timeout=5, include_stderr=True)
        require(len(raw) <= 1048576, 'LOG_LIMIT')
        (self.directory / name).write_bytes(raw)

    def wait_for(self, predicate, deadline):
        while self.clock() < deadline:
            if self.agent is not None:
                require(self.agent.poll() is None, 'AGENT_EXITED_BEFORE_STOP')
            if self.observer is not None:
                require(self.observer.poll() is None, 'OWNER_OBSERVATION_ENDED_EARLY')
            value = predicate()
            if value:
                return value
            self.sleep(0.1)
        raise ValueError('OBSERVATION_DEADLINE')

    def launch_event(self):
        rows = events(self.directory / 'agent-launch.log', 'OWNED_WAIT_AGENT_LAUNCHED', live=True)
        require(len(rows) <= 1, 'AMBIGUOUS_AGENT_LAUNCH')
        return rows[0] if rows else None

    def agent_ready(self):
        try:
            self.docker.call(*self.owner('status', '--pid', str(self.agent_owner['pid']),
                                        '--start', self.agent_owner['start']), timeout=1)
            return True
        except subprocess.CalledProcessError:
            return False  # Read-only startup sampling; never relaunch the child.

    def gateway_ready(self):
        args = ['exec', '-u', '10001', self.gateway, 'python3', '-B', OBSERVE, 'ready',
                '--directory', '/tmp/c8-observation', '--ids', *map(str, self.ids)]
        if self.ready is not None:
            args += ['--instance', self.ready['instance']]
        try:
            result = decode(self.docker.call(*args, timeout=3), limit=16384)
            self.observation_error = None
            return result
        except subprocess.TimeoutExpired as exc:
            self.observation_error = self.exception(exc)
            if self.ready is None:
                return None  # Startup: retry read-only readiness within deadline.
            raise  # Already READY: observation loss must fail closed.
        except subprocess.CalledProcessError as exc:
            self.observation_error = self.exception(exc)
            return None

    def cleanup(self):
        def attempt(name, callback):
            try:
                callback()
            except (Exception, KeyboardInterrupt) as exc:
                self.cleanup_errors.append(name)
                self.cleanup_details.append(dict(action=name, **self.exception(exc)))

        def stop_gateway():
            current = self.docker.inspect(self.gateway)
            require(current['id'] == self.gateway and current['restart_count'] == 0,
                    'GATEWAY_OWNER_CHANGED')
            if self.gateway_start is not None:
                require(current['started_at'] == self.gateway_start, 'GATEWAY_START_CHANGED')
            self.save('gateway-before-stop.json', current)
            # The supplied stopped container was reserved exclusively for this
            # launch before requesting start, including ambiguous start failures.
            if current['running']:
                self.docker.call('stop', '-t', '15', self.gateway, timeout=20)
            self.docker.call('wait', self.gateway, timeout=2)
            terminal = self.docker.inspect(self.gateway)
            self.save('gateway-exit.json', terminal)
            require(self.gateway_start is not None, 'GATEWAY_START_UNVERIFIED')
            gateway_exited(terminal, self.gateway, self.gateway_start)

        if self.started:
            # Capture both streams before any TERM/KILL can obscure the cause,
            # including ambiguous starts with no recorded start timestamp yet.
            attempt('GATEWAY_LOGS_BEFORE_STOP', lambda: self.gateway_logs('gateway-before-stop.log'))
            attempt('GATEWAY_STOP_OR_EXIT', stop_gateway)
        if self.agent_owner is not None:
            def down():
                ros = self.docker.inspect(self.ros)
                require(ros['id'] == self.ros and ros['started_at'] == self.ros_start
                        and ros['running'] is True, 'ROS_OWNER_CHANGED')
                try:
                    raw = self.docker.call(*self.owner('down', '--pid', str(self.agent_owner['pid']),
                        '--start', self.agent_owner['start'], '--timeout', '5'), timeout=7)
                except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
                    (self.directory / 'agent-down.log').write_bytes(
                        (exc.stdout or b'') + (exc.stderr or b''))
                    raise
                (self.directory / 'agent-down.log').write_bytes(raw)
            attempt('AGENT_DOWN', down)
        # A missing owner cannot authorize a signal; the container supervisor
        # retains the direct child and its independent 90+5+2 second hard bound.
        for name, child in (('OBSERVER', self.observer), ('AGENT_SUPERVISOR', self.agent)):
            if child is not None:
                def reap(child=child):
                    try:
                        require(child.wait(timeout=5) == 0, 'CHILD_EXIT_FAILED')
                    except subprocess.TimeoutExpired:
                        # Reap only our local Docker client. This does NOT prove
                        # remote Agent exit: collection remains failed/uncertain.
                        child.terminate()
                        try:
                            child.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            child.kill()
                            child.wait(timeout=2)
                        raise
                attempt(name, reap)
        if self.started and self.gateway_start is not None:
            attempt('GATEWAY_LOGS', lambda: self.gateway_logs('gateway.log'))
        if self.cleanup_details:
            self.save('cleanup-errors.json', self.cleanup_details)

    def execute(self):
        require(self.directory.is_absolute() and self.directory.resolve() == self.directory,
                'ABSOLUTE_FRESH_EVIDENCE_DIRECTORY_REQUIRED')
        self.directory.mkdir(mode=0o700, exist_ok=False)
        private_path(self.directory, directory=True)
        # One collector per local Docker host/uid. External credential and DDS
        # exclusivity remain operator prerequisites, not something flock proves.
        lock = os.open(self.lock_path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        try:
            private_path(self.lock_path)
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._execute()
        finally:
            os.close(lock)
        return 0 if self.primary is None and not self.cleanup_errors else 2

    def _execute(self):
        deadline = self.clock() + 60
        try:
            ros, gateway = self.docker.inspect(self.ros), self.docker.inspect(self.gateway)
            require(ros['id'] == self.ros and ros['name'] == '/gfa26se22-hsmibot-ros'
                    and ros['running'] is True, 'ROS_OWNER_UNVERIFIED')
            require(gateway['id'] == self.gateway and gateway['name'] == '/hsmibot-c8-mqtt-gateway'
                    and gateway['status'] in ('created', 'exited') and gateway['running'] is False
                    and gateway['restart_policy'] == 'no' and gateway['restart_count'] == 0,
                    'STOPPED_GATEWAY_OWNER_REQUIRED')
            self.save('before.json', dict(ros=ros, gateway=gateway, ids=self.ids))
            self.ros_start = ros['started_at']
            self.stage = 'agent_startup'
            args = ['exec', '-u', 'ubuntu', '-e', 'HSMIBOT_C8_LIVE_APPROVED=YES',
                    '-e', 'ROS_DOMAIN_ID=78', '-e', 'ROS_LOCALHOST_ONLY=0',
                    '-e', 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
                    '-e', 'CYCLONEDDS_URI=file:///tmp/hsmibot-c8-cyclonedds.xml',
                    self.ros, 'python3', '-B', OWNER, 'launch']
            self.agent = self.docker.start_child(args, self.directory / 'agent-launch.log')
            startup = min(deadline, self.clock() + 10)
            self.agent_owner = self.wait_for(self.launch_event, startup)
            self.save('agent-owner.json', self.agent_owner)
            self.wait_for(self.agent_ready, startup)
            self.observer = self.docker.start_child(self.owner('observe', '--pid', str(self.agent_owner['pid']),
                '--start', self.agent_owner['start'], '--timeout', '85'), self.directory / 'agent-observer.log')
            self.wait_for(lambda: events(self.directory / 'agent-observer.log', 'OWNED_WAIT_AGENT_OBSERVED', live=True), startup)
            self.started = True  # Reserve cleanup before the start request.
            self.stage = 'gateway_start'
            self.docker.call('start', self.gateway)
            running = self.docker.inspect(self.gateway)
            require(running['id'] == self.gateway and running['restart_count'] == 0
                    and running['started_at'] != gateway['started_at'], 'GATEWAY_START_UNVERIFIED')
            self.gateway_start = running['started_at']
            self.save('owners.json', dict(agent=self.agent_owner, ros_container=self.ros,
                ros_started_at=self.ros_start, gateway_container=self.gateway,
                gateway_started_at=self.gateway_start))
            # A short-lived entrypoint can exit before inspect. Retain its
            # identity/logs, but never treat that exit as readiness or success.
            require(running['running'] is True, 'GATEWAY_EXITED_BEFORE_READINESS')
            # The observer is immutable image content. Docker archive extraction
            # into a read-only container is not a startup/readiness operation.
            self.stage = 'gateway_readiness'
            self.ready = self.wait_for(self.gateway_ready, min(deadline, self.clock() + 10))
            self.save('ready.json', self.ready)
            print('C8_OWNED_READY; coordinate the sole Backend command; request-stop only stops, never attests success', flush=True)
            self.stage = 'gateway_observation'
            def stop_requested():
                require(self.gateway_ready() is not None, 'GATEWAY_OBSERVATION_LOST')
                marker = self.directory / 'request-stop'
                return marker.exists() and read(marker) == b'STOP\n'
            self.wait_for(stop_requested, deadline)
        except KeyboardInterrupt as exc:
            self.primary = 'INTERRUPTED'
            self.save('failure.json', self.exception(exc))
        except Exception as exc:
            self.primary = ('OBSERVATION_DEADLINE' if str(exc) == 'OBSERVATION_DEADLINE' else
                            'DOCKER_OPERATION_TIMEOUT' if isinstance(exc, subprocess.TimeoutExpired) else
                            'LAUNCH_OR_OBSERVATION_FAILED')
            self.save('failure.json', self.exception(exc))
        finally:
            try:
                if self.observation_error is not None:
                    self.save('gateway-observation-error.json', self.observation_error)
            finally:
                self.stage = 'cleanup'
                self.cleanup()
            self.save('run.json', dict(ids=self.ids, ros_container=self.ros, gateway_container=self.gateway,
                gateway_started_at=self.gateway_start, agent=self.agent_owner,
                gateway_instance=self.ready['instance'] if self.ready is not None else None,
                primary_failure=self.primary, cleanup_failures=self.cleanup_errors,
                execution_success_verified=False))


def collect(directory, command_path, result_path, ack_path, journal_path, namespace=NAMESPACE):
    directory = private_path(Path(directory), directory=True)
    run = decode(read(directory / 'run.json'), limit=16384)
    require(run['primary_failure'] is None and run['cleanup_failures'] == [], 'RUN_FAILED')
    command, result, ack = (validate(decode(read(path)), kind) for path, kind in
                            ((command_path, 'COMMAND'), (result_path, 'STEP_RESULT'), (ack_path, 'RESULT_ACK')))
    ids = run['ids']
    require(isinstance(ids, list) and len(ids) == 3 and
            all(type(value) is int and 0 < value <= 9223372036854775807 for value in ids), 'INVALID_IDS')
    before = decode(read(directory / 'before.json'), limit=16384)
    ready = decode(read(directory / 'ready.json'), limit=16384)
    require(before['ids'] == ids and before['gateway']['id'] == run['gateway_container']
            and before['ros']['id'] == run['ros_container']
            and ready['expected_command_ids'] == ids and ready['instance'] == run['gateway_instance']
            and ready['lifecycle'] == 'running' and all(ready[key] is True for key in
                ('mqtt_connected', 'ros_wait_graph_ready', 'authority_valid', 'clock_consistent')),
            'LAUNCH_SCOPE_OR_READINESS_CONFLICT')
    for row in (command, result, ack):
        require([row[key] for key in ('commandId', 'missionId', 'missionStepId')] == ids, 'BACKEND_IDS_CONFLICT')
    require(result['status'] == 'SUCCEEDED', 'BACKEND_RESULT_FAILED')
    journal = decode(read(journal_path), limit=16384)
    require(journal['event'] == 'C8_JOURNAL_INSPECTED' and journal['expected_command_ids'] == ids
            and journal['namespace'] == namespace
            and journal['state'] == 'ACKED' and journal['acked'] is True
            and journal['result_status'] == 'SUCCEEDED'
            and journal['command_fingerprint'] == fingerprint(command)
            and journal['result_sha256'] == hashlib.sha256(canonical(result).encode()).hexdigest(),
            'DURABLE_ACK_OR_RESULT_CONFLICT')
    gateway_exited(decode(read(directory / 'gateway-exit.json'), limit=16384),
                   run['gateway_container'], run['gateway_started_at'])
    ros = events(directory / 'gateway.log', 'ROS_WAIT_RESULT_ACCEPTED')
    require(len(ros) == 1 and canonical(ros[0]) == canonical(dict(event='ROS_WAIT_RESULT_ACCEPTED',
            workflow_id=journal['ros_workflow'], step_id=journal['ros_step'], status='SUCCEEDED',
            output=dict(action='WAIT', duration_seconds=1, reason='DELAY'))), 'ACTUAL_ROS_RESULT_UNVERIFIED')
    observer = events(directory / 'agent-observer.log', 'OWNED_WAIT_AGENT_')
    launch = events(directory / 'agent-launch.log', 'OWNED_WAIT_AGENT_')
    require([row['event'] for row in observer] == ['OWNED_WAIT_AGENT_OBSERVED', 'OWNED_WAIT_AGENT_EXIT_CONFIRMED']
            and [row['event'] for row in launch] == ['OWNED_WAIT_AGENT_LAUNCHED', 'OWNED_WAIT_AGENT_REAPED'],
            'AGENT_EXIT_EVIDENCE_MISSING')
    for row in observer + launch:
        require((row['pid'], row['start']) == (run['agent']['pid'], run['agent']['start']), 'AGENT_OWNER_CONFLICT')
    require(type(launch[-1]['exit_code']) is int and launch[-1]['exit_code'] == 0
            and launch[-1]['bounded_out'] is False, 'AGENT_EXIT_FAILED')
    return dict(event='C8_ROBOT_EVIDENCE_CORRELATED', ids=ids, robot_evidence_complete=True,
                backend_database_success_verified=False, c8_live_go=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action', required=True)
    launch = sub.add_parser('run')
    launch.add_argument('--live-approved', action='store_true', required=True)
    launch.add_argument('--ros-container', required=True)
    launch.add_argument('--gateway-container', required=True)
    launch.add_argument('--ids', type=int, nargs=3, required=True)
    launch.add_argument('--evidence-dir', required=True)
    collector = sub.add_parser('collect')
    collector.add_argument('--namespace', default=NAMESPACE)
    for name in ('evidence-dir', 'backend-command', 'backend-result', 'backend-ack', 'journal-inspection'):
        collector.add_argument('--' + name, required=True)
    args = parser.parse_args(argv)
    os.umask(0o077)
    try:
        if args.action == 'run':
            for ident in (args.ros_container, args.gateway_container):
                require(len(ident) == 64 and all(c in '0123456789abcdef' for c in ident), 'FULL_CONTAINER_ID_REQUIRED')
            require(all(0 < value <= 9223372036854775807 for value in args.ids), 'INVALID_IDS')
            previous = signal.getsignal(signal.SIGTERM)
            def terminate(_signum, _frame):
                raise KeyboardInterrupt
            signal.signal(signal.SIGTERM, terminate)
            try:
                return Run(args.evidence_dir, args.ros_container, args.gateway_container, args.ids).execute()
            finally:
                signal.signal(signal.SIGTERM, previous)
        print(json.dumps(collect(args.evidence_dir, args.backend_command, args.backend_result,
                                 args.backend_ack, args.journal_inspection, args.namespace), sort_keys=True))
        return 0
    except (OSError, ValueError, KeyError, TypeError, AttributeError, IndexError,
            OverflowError, Rejected, subprocess.SubprocessError):
        print('C8_UNVERIFIED; preserve artifacts and reconcile; no automatic retry', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
