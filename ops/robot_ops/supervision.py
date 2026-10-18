"""Single-robot passive assessment; observations never confer control authority.

No ownership lease, restart baseline, approved Gateway container identity, DDS
attestation or migration approval exists in the repository. Keep those gates
unverified rather than inventing an owner or treating a PID as permission.
"""

import json
import re
from datetime import datetime

from robot_ops.inspection import (
    CONTAINER, DOCKER_BASE, TOP_COMMAND, Inspector, MAX_INSPECTION_SECONDS,
    MAX_OUTPUT, MAX_PROCESSES, ReadOnlySystem, _unique_object, _utc_now,
    freshness_status,
)

GATEWAY_TAG = 'gfa26se22-hsmibot-gateway:mac-m4pro-local-base-01'
ROS_IMAGE_ID = 'sha256:1f21a927b827d0604fe841416ffce3b4c53f05ff858cd68a13fd6ea3c2190eae'
ROS_IMAGE_REFS = frozenset((
    'gfa26se22-hsmibot-humble:aurora930',
    'gfa26se22-hsmibot-humble@' + ROS_IMAGE_ID,
    ROS_IMAGE_ID,
))
# Never collect environment, arbitrary argv, labels, mounts, logs or credentials.
INVENTORY_FORMAT = '{"id":{{json .ID}},"name":{{json .Names}},"state":{{json .State}}}'
INVENTORY_COMMAND = DOCKER_BASE + ('container', 'ls', '--all', '--no-trunc', '--format', INVENTORY_FORMAT)
CONTAINER_FORMAT = (
    '{"id":{{json .Id}},"name":{{json .Name}},'
    '"status":{{json .State.Status}},"running":{{json .State.Running}},'
    '"image_id":{{json .Image}},"image_ref":{{json .Config.Image}},'
    '"user":{{json .Config.User}},"restarts":{{json .RestartCount}},'
    '"restart_policy":{{json .HostConfig.RestartPolicy.Name}},'
    '"exit_code":{{json .State.ExitCode}},"oom_killed":{{json .State.OOMKilled}},'
    '"started_at":{{json .State.StartedAt}},"finished_at":{{json .State.FinishedAt}}}'
)
CONTAINER_COMMAND = DOCKER_BASE + ('container', 'inspect', '--format', CONTAINER_FORMAT, CONTAINER)
IMAGE_FORMAT = ('{"id":{{json .Id}},"os":{{json .Os}},'
                '"architecture":{{json .Architecture}},"tags":{{json .RepoTags}}}')
IMAGE_COMMAND = DOCKER_BASE + ('image', 'inspect', '--format', IMAGE_FORMAT, GATEWAY_TAG)
SUPERVISION_COMMANDS = frozenset((INVENTORY_COMMAND, CONTAINER_COMMAND, IMAGE_COMMAND, TOP_COMMAND))
STATES = frozenset(('created', 'running', 'paused', 'restarting', 'removing', 'exited', 'dead'))
GATES = {
    'ownership': 'NO_AUTHORIZED_PROCESS_OWNER_OR_LEASE',
    'global_singleton': 'HOST_AND_OTHER_DDS_PARTICIPANTS_NOT_SCANNED',
    'restart_history': 'NO_DURABLE_RESTART_BASELINE',
    'runtime_configuration': 'EFFECTIVE_CONFIGURATION_NOT_ATTESTED',
    'dds_isolation': 'DDS_DOMAIN_NAMESPACE_AND_PEERS_UNVERIFIED',
    'persistence_migration': 'PERSISTENCE_BACKUP_AND_MIGRATION_UNVERIFIED',
    'resources': 'PI_MEMORY_ENFORCEMENT_UNVERIFIED',
    'backend_readiness': 'NO_AUTHENTICATED_E2E_EVIDENCE',
    'image_identity': 'DELIVERED_MANIFEST_CONFIG_MAPPING_UNVERIFIED',
}


def require(condition):
    if not condition:
        raise ValueError


def identifier(value, prefix=''):
    return isinstance(value, str) and re.fullmatch(re.escape(prefix) + '[0-9a-f]{64}', value) is not None


def record(raw):
    require(isinstance(raw, bytes) and len(raw) <= MAX_OUTPUT)
    value = json.loads(raw, object_pairs_hook=_unique_object)
    require(isinstance(value, dict))
    return value


def inventory(raw):
    require(isinstance(raw, bytes) and len(raw) <= MAX_OUTPUT)
    if not raw:
        return []
    require(raw.endswith(b'\n'))
    lines = raw.split(b'\n')[:-1]
    require(len(lines) <= MAX_PROCESSES)
    rows, ids, names = [], set(), set()
    for line in lines:
        row = record(line)
        require(set(row) == {'id', 'name', 'state'})
        require(identifier(row['id']) and isinstance(row['name'], str)
                and re.fullmatch('[a-zA-Z0-9][a-zA-Z0-9_.-]{0,254}', row['name'])
                and row['state'] in STATES)
        require(row['id'] not in ids and row['name'] not in names)
        ids.add(row['id'])
        names.add(row['name'])
        rows.append(row)
    return sorted(rows, key=lambda row: row['id'])


def container_record(raw):
    row = record(raw)
    require(set(row) == {'id', 'name', 'status', 'running', 'image_id', 'image_ref',
                        'user', 'restarts', 'restart_policy', 'exit_code', 'oom_killed',
                        'started_at', 'finished_at'})
    require(identifier(row['id']) and row['name'] == '/' + CONTAINER
            and row['status'] in STATES and type(row['running']) is bool
            and identifier(row['image_id'], 'sha256:')
            and type(row['restarts']) is int and 0 <= row['restarts'] <= 2147483647
            and type(row['exit_code']) is int and 0 <= row['exit_code'] <= 255
            and type(row['oom_killed']) is bool)
    for key in ('image_ref', 'user', 'restart_policy', 'started_at', 'finished_at'):
        require(isinstance(row[key], str) and len(row[key]) <= 512
                and all(32 <= ord(c) < 127 for c in row[key]))
    for key in ('started_at', 'finished_at'):
        require(re.fullmatch(r'[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}(?:\.[0-9]{1,9})?Z', row[key]))
        datetime.strptime(row[key][:19], '%Y-%m-%dT%H:%M:%S')
    if row['status'] == 'running':
        require(row['running'] and row['exit_code'] == 0 and not row['oom_killed'])
    if row['status'] in ('created', 'exited', 'dead'):
        require(not row['running'])
    return row


def image_record(raw):
    row = record(raw)
    require(set(row) == {'id', 'os', 'architecture', 'tags'}
            and identifier(row['id'], 'sha256:')
            and isinstance(row['os'], str) and isinstance(row['architecture'], str)
            and isinstance(row['tags'], list)
            and all(isinstance(tag, str) for tag in row['tags']))
    return row


def empty_report(utc_now=_utc_now):
    return {'schema_version': '1.0', 'report_kind': 'passive_supervision',
            'command': 'supervise', 'observed_at_utc': utc_now(),
            'overall_status': 'UNVERIFIED', 'readiness_state': 'READINESS_UNVERIFIED',
            'command_ready': False, 'control_authorized': False,
            'image_state': 'READINESS_UNVERIFIED',
            'container': None,
            'processes': {role: {'state': 'READINESS_UNVERIFIED', 'count': None,
                                  'ownership': 'UNVERIFIED', 'singleton': 'UNVERIFIED',
                                  'evidence_age_seconds': None,
                                  'scope': 'named_ros_container_only'}
                          for role in ('agent', 'gateway')},
            'findings': [], 'gates': {gate: 'UNVERIFIED' for gate in GATES},
            'actions': [], 'exit_code': 3}


def error_report(code, exit_code=64):
    report = empty_report()
    report.update(overall_status='BLOCKED', readiness_state='BLOCKED', exit_code=exit_code)
    report['findings'] = [{'check_id': 'invocation', 'status': 'BLOCKED', 'code': code,
                           'evidence_age_seconds': None}]
    return report


class SupervisionSystem(ReadOnlySystem):
    def run(self, argv, timeout):
        return self._run_allowed(argv, timeout, SUPERVISION_COMMANDS)


class Supervisor(Inspector):
    def __init__(self, root=None, system=None, **kwargs):
        super().__init__(root=root, system=system if system is not None else SupervisionSystem(), **kwargs)

    def inspect(self):
        # Reuse the bounded collector and exact process parser, not capability
        # aggregation: optional failures must not be downgraded for supervision.
        self.deadline = self.monotonic() + MAX_INSPECTION_SECONDS
        report = empty_report(self.utc_now)
        results = []

        def finding(check, status, code, age=None):
            report['findings'].append({'check_id': check, 'status': status,
                                       'code': code, 'evidence_age_seconds': age})

        def query(check, command, parser):
            result = self.command(command)
            results.append(result)
            age = self.age(result)
            if result.code != 'OK':
                # Never expose external error strings, even from injected systems.
                finding(check, 'UNVERIFIED', 'INSPECTION_UNAVAILABLE', age)
                return None
            try:
                value = parser(result.output)
            except (ValueError, TypeError, KeyError, RecursionError):
                finding(check, 'UNVERIFIED', 'MALFORMED_OR_CONTRADICTORY_EVIDENCE', age)
                return None
            if freshness_status(age) != 'PASS':
                finding(check, 'UNVERIFIED', 'STALE_OR_MISSING_OBSERVATION', age)
                return None
            finding(check, 'PASS', 'FRESH_SELECTED_METADATA', age)
            return value

        before = query('containers.before', INVENTORY_COMMAND, inventory)
        image = query('gateway.image', IMAGE_COMMAND, image_record)
        if image is not None:
            if image['os'] == 'linux' and image['architecture'] == 'arm64' and GATEWAY_TAG in image['tags']:
                report['image_state'] = 'IMAGE_READY'
            else:
                report['image_state'] = 'BLOCKED'
                finding('gateway.image_contract', 'BLOCKED', 'UNEXPECTED_IMAGE_PLATFORM_OR_TAG')

        ros = None
        if before is not None:
            expected = [row for row in before if row['name'] == CONTAINER]
            if len(before) != len(expected):
                finding('containers.singleton', 'BLOCKED', 'UNREVIEWED_ADDITIONAL_CONTAINERS')
            if not expected:
                finding('container.presence', 'BLOCKED', 'ROS_CONTAINER_MISSING')
            else:
                ros = query('container.before', CONTAINER_COMMAND, container_record)
                if ros is not None and (ros['id'] != expected[0]['id'] or ros['status'] != expected[0]['state']):
                    finding('container.consistency', 'BLOCKED', 'CONTAINER_CHANGED_DURING_INSPECTION')
                    ros = None

        if ros is not None:
            report['container'] = {
                'name': CONTAINER, 'id': ros['id'], 'state': ros['status'],
                'running': ros['running'], 'restart_count': ros['restarts'],
                'exit_code': ros['exit_code'], 'oom_killed': ros['oom_killed'],
                'expected_image_id': ros['image_id'] == ROS_IMAGE_ID,
                'expected_image_ref': ros['image_ref'] in ROS_IMAGE_REFS,
                'expected_user': ros['user'] == 'ubuntu',
                'automatic_restart_disabled': ros['restart_policy'] == 'no',
                'stability': 'UNVERIFIED',
            }
            if ros['image_id'] != ROS_IMAGE_ID or ros['image_ref'] not in ROS_IMAGE_REFS or ros['user'] != 'ubuntu':
                finding('container.configuration', 'BLOCKED', 'UNEXPECTED_IMAGE_OR_USER')
            # No auto-recovery policy is approved in 03A; observe, never change it.
            if ros['restart_policy'] != 'no':
                finding('container.restart_policy', 'BLOCKED', 'AUTOMATIC_OR_UNKNOWN_RESTART_POLICY')
            if ros['restarts'] > 0:
                finding('container.restart_history', 'BLOCKED', 'RESTART_HISTORY_REQUIRES_REVIEW')
            if ros['oom_killed'] or ros['exit_code'] != 0 or ros['status'] == 'dead':
                finding('container.failure', 'BLOCKED', 'EXIT_FAILURE_OR_OOM_OBSERVED')
            if ros['status'] == 'running' and ros['running']:
                # Inspector returns only selected PID/start ticks/state; never argv.
                observations = self.processes(ros)
                for role in report['processes']:
                    status, observed, age = observations[role]
                    count = observed['exact_argv_match_count']
                    row = report['processes'][role]
                    if count > 1:
                        row.update(state='BLOCKED', count=count, singleton='BLOCKED', evidence_age_seconds=age)
                        finding(role + '.singleton', 'BLOCKED', 'DUPLICATE_PROCESSES', age)
                    elif observed['scan_complete'] and freshness_status(age) == 'PASS':
                        row.update(count=count, state='PROCESS_RUNNING' if count else 'PROCESS_STOPPED',
                                   evidence_age_seconds=age)
                        row['singleton'] = 'PASS'  # Within this container/snapshot only.
                        row['identities'] = observed['matching_processes']
                        if count and status != 'PASS':
                            row['state'] = 'BLOCKED'
                            finding(role + '.process', 'BLOCKED', 'PROCESS_NOT_EXECUTING', age)
                        if not count:
                            finding(role + '.process', 'BLOCKED', 'PROCESS_ABSENT_IN_COMPLETE_SNAPSHOT', age)
                    else:
                        finding(role + '.process', 'UNVERIFIED', 'INCOMPLETE_OR_STALE_PROCESS_SCAN', age)
            elif ros['status'] in ('created', 'exited') and not ros['running']:
                for row in report['processes'].values():
                    row.update(state='PROCESS_STOPPED', count=0, singleton='PASS',
                               evidence_age_seconds=self.age(results[-1]))
                finding('container.state', 'BLOCKED', 'ROS_CONTAINER_STOPPED_INTENT_UNVERIFIED')
            else:
                finding('container.state', 'BLOCKED', 'UNSAFE_CONTAINER_STATE')

            after_ros = query('container.after', CONTAINER_COMMAND, container_record)
            if after_ros != ros:
                finding('container.stability', 'BLOCKED', 'CONTAINER_STABILITY_UNPROVEN')
                for row in report['processes'].values():
                    row.update(state='READINESS_UNVERIFIED', count=None, singleton='UNVERIFIED', evidence_age_seconds=None)
                    row.pop('identities', None)
            else:
                report['container']['stability'] = 'PASS'
        after = query('containers.after', INVENTORY_COMMAND, inventory)
        if before != after or before is None:
            finding('containers.stability', 'UNVERIFIED', 'INVENTORY_STABILITY_UNPROVEN')
            for row in report['processes'].values():
                row.update(state='READINESS_UNVERIFIED', count=None, singleton='UNVERIFIED', evidence_age_seconds=None)
                row.pop('identities', None)
            if report['container'] is not None:
                report['container']['stability'] = 'UNVERIFIED'
        if any(freshness_status(self.age(result)) != 'PASS' for result in results):
            finding('snapshot.freshness', 'UNVERIFIED', 'SNAPSHOT_CONTAINS_UNAVAILABLE_OR_STALE_EVIDENCE')
            # A snapshot can age while later queries run; withdraw positive
            # states rather than leaving stale counts or availability in JSON.
            report['image_state'] = 'READINESS_UNVERIFIED'
            for row in report['processes'].values():
                row.update(state='READINESS_UNVERIFIED', count=None, singleton='UNVERIFIED', evidence_age_seconds=None)
                row.pop('identities', None)
            if report['container'] is not None:
                report['container']['stability'] = 'UNVERIFIED'
        for gate, code in GATES.items():
            finding(gate, 'UNVERIFIED', code)
        if any(row['status'] == 'BLOCKED' for row in report['findings']):
            report.update(overall_status='BLOCKED', readiness_state='BLOCKED', exit_code=2)
        report['observed_at_utc'] = self.utc_now()
        return report
