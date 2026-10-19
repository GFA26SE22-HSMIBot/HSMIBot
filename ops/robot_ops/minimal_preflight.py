"""Offline consistency checks for supplied evidence, never live attestation.

No collectors, file readers, lifecycle functions, approval switches or secrets.
Even consistent supplied evidence cannot grant runtime authorization/readiness.
"""

import math
from pathlib import PurePosixPath
import re


FIELDS = {
    'ownership': ('boot_id', 'run_id', 'agent_container_id', 'agent_pid', 'agent_start_ticks',
                  'creator_owned', 'agent_count', 'gateway_count', 'agent_entrypoint'),
    'gateway': ('container_id', 'approved_container_id', 'image_id', 'approved_image_id', 'platform', 'restart_policy'),
    'legacy': ('container_id', 'reviewed_container_id', 'name', 'state', 'exclusion_reviewed'),
    'dds': ('agent_domain', 'gateway_domain', 'agent_rmw', 'gateway_rmw', 'peer_manifest_sha256', 'isolation_reviewed'),
    'storage': ('state_path', 'media_path', 'uid', 'state_mode', 'filesystem', 'state_rw', 'media_ro', 'init_migration_approved', 'backup_restore_reviewed'),
    'resources': ('mem_available_bytes', 'cpu_budget', 'pids_budget', 'memory_enforcement', 'uncapped_trial_reviewed'),
    'cleanup': ('startup_seconds', 'stop_seconds', 'creator_cleanup_reviewed', 'automatic_restart'),
    'backend': ('staging_authorized', 'staging_artifact_reviewed', 'endpoint_tls_scope_reviewed', 'durable_ack_resume_reviewed'),
}


def _id(value, image=False):
    return isinstance(value, str) and re.fullmatch(('sha256:' if image else '') + '[0-9a-f]{64}', value) is not None


def _positive(value):
    return type(value) is int and value > 0


def _number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value) and value > 0
    except OverflowError:
        return False


def _path(value):
    return (isinstance(value, str) and value.startswith('/') and not value.startswith('//') and value != '/'
            and not any(c.isspace() or ord(c) < 32 or ord(c) == 127 for c in value)
            and str(PurePosixPath(value)) == value and '..' not in PurePosixPath(value).parts)


def assess(evidence):
    """Check schema/consistency only; caller assertions are not trusted observations."""
    report = dict(report_kind='minimal_preflight_offline', overall_status='BLOCKED',
                  checks=[], command_ready=False, control_authorized=False, actions=[])
    if not isinstance(evidence, dict) or set(evidence) != {'age_seconds', *FIELDS}:
        report['checks'] = [dict(name='schema', offline_check='BLOCKED', code='EVIDENCE_SCHEMA_REJECTED')]
        return report
    age = evidence['age_seconds']
    fresh = type(age) in (int, float) and 0 <= age <= 30
    checks = {'freshness': fresh}
    for name, fields in FIELDS.items():
        row = evidence[name]
        checks[name] = isinstance(row, dict) and set(row) == set(fields)
    if not all(checks[key] for key in FIELDS):
        report['checks'] = [dict(name='schema', offline_check='BLOCKED', code='EVIDENCE_SCHEMA_REJECTED')]
        return report
    if all(checks[key] for key in FIELDS):
        own, gateway, legacy, dds, storage, resources, cleanup, backend = (evidence[key] for key in FIELDS)
        checks['ownership'] = (all(isinstance(own[key], str) and bool(own[key].strip()) for key in ('boot_id', 'run_id'))
            and _id(own['agent_container_id']) and _positive(own['agent_pid']) and _positive(own['agent_start_ticks'])
            and own['creator_owned'] is True and type(own['agent_count']) is int and own['agent_count'] == 1
            and type(own['gateway_count']) is int and own['gateway_count'] == 1
            and own['agent_entrypoint'] == 'robot_agent_wait_only_test_node')
        checks['gateway'] = (_id(gateway['container_id']) and gateway['container_id'] == gateway['approved_container_id']
            and _id(gateway['image_id'], True) and gateway['image_id'] == gateway['approved_image_id']
            and gateway['platform'] == 'linux/arm64' and gateway['restart_policy'] == 'no')
        checks['legacy'] = (_id(legacy['container_id']) and legacy['container_id'] == legacy['reviewed_container_id']
            and legacy['name'] == 'hsmibot-ros' and legacy['state'] == 'exited' and legacy['exclusion_reviewed'] is True)
        checks['dds'] = (type(dds['agent_domain']) is int and dds['agent_domain'] >= 0
            and type(dds['gateway_domain']) is int and dds['agent_domain'] == dds['gateway_domain']
            and isinstance(dds['agent_rmw'], str) and dds['agent_rmw'].startswith('rmw_')
            and dds['agent_rmw'] == dds['gateway_rmw'] and _id(dds['peer_manifest_sha256'])
            and dds['isolation_reviewed'] is True)
        paths = _path(storage['state_path']) and _path(storage['media_path'])
        separate = paths and not (PurePosixPath(storage['state_path']).is_relative_to(storage['media_path'])
                                  or PurePosixPath(storage['media_path']).is_relative_to(storage['state_path']))
        checks['storage'] = (separate and type(storage['uid']) is int and storage['uid'] == 1000
            and storage['state_mode'] == '0700' and storage['filesystem'] in ('ext4', 'xfs', 'btrfs')
            and all(storage[key] is True for key in ('state_rw', 'media_ro', 'init_migration_approved', 'backup_restore_reviewed')))
        checks['resources'] = (_positive(resources['mem_available_bytes']) and _number(resources['cpu_budget'])
            and _positive(resources['pids_budget']) and type(resources['memory_enforcement']) is bool
            and (resources['memory_enforcement'] or resources['uncapped_trial_reviewed'] is True))
        checks['cleanup'] = (_positive(cleanup['startup_seconds']) and cleanup['startup_seconds'] <= 120
            and _positive(cleanup['stop_seconds']) and cleanup['stop_seconds'] <= 60
            and cleanup['creator_cleanup_reviewed'] is True and cleanup['automatic_restart'] is False)
        checks['backend'] = all(backend[key] is True for key in FIELDS['backend'])
    report['checks'] = [dict(name=name, offline_check='PASS' if passed else 'BLOCKED',
                             code='SUPPLIED_FIELDS_CONSISTENT' if passed else 'MISSING_OR_INCONSISTENT_EVIDENCE')
                        for name, passed in checks.items()]
    if all(checks.values()):
        report['overall_status'] = 'UNVERIFIED'  # Never a live GO or approval.
    return report
