"""Supplied evidence consistency only; no live observations or approvals."""

import copy
import json
import unittest

from robot_ops.minimal_preflight import assess
from test_inspection import passive_write_guard


def evidence():
    return dict(age_seconds=0,
        ownership=dict(boot_id='offline-boot', run_id='offline-run', agent_container_id='a' * 64,
            agent_pid=123, agent_start_ticks=456, creator_owned=True, agent_count=1, gateway_count=1,
            agent_entrypoint='robot_agent_wait_only_test_node'),
        gateway=dict(container_id='b' * 64, approved_container_id='b' * 64,
            image_id='sha256:' + 'c' * 64, approved_image_id='sha256:' + 'c' * 64,
            platform='linux/arm64', restart_policy='no'),
        legacy=dict(container_id='d' * 64, reviewed_container_id='d' * 64, name='hsmibot-ros',
            state='exited', exclusion_reviewed=True),
        dds=dict(agent_domain=77, gateway_domain=77, agent_rmw='rmw_offline_fixture', gateway_rmw='rmw_offline_fixture',
            peer_manifest_sha256='e' * 64, isolation_reviewed=True),
        storage=dict(state_path='/offline/state', media_path='/offline/media', uid=1000, state_mode='0700',
            filesystem='ext4', state_rw=True, media_ro=True, init_migration_approved=True, backup_restore_reviewed=True),
        resources=dict(mem_available_bytes=1048576, cpu_budget=0.5, pids_budget=32,
            memory_enforcement=False, uncapped_trial_reviewed=True),
        cleanup=dict(startup_seconds=30, stop_seconds=15, creator_cleanup_reviewed=True, automatic_restart=False),
        backend=dict(staging_authorized=True, staging_artifact_reviewed=True,
            endpoint_tls_scope_reviewed=True, durable_ack_resume_reviewed=True))


class MinimalPreflightTests(unittest.TestCase):
    def blocked(self, value, name):
        report = assess(value)
        self.assertEqual(report['overall_status'], 'BLOCKED')
        self.assertEqual(next(row for row in report['checks'] if row['name'] == name)['offline_check'], 'BLOCKED')

    def test_consistent_fixture_never_grants_live_ready_or_authority_and_performs_no_io(self):
        value = evidence()
        before = copy.deepcopy(value)
        with passive_write_guard(self, []):
            report = assess(value)
        self.assertEqual(value, before)
        self.assertEqual(report['overall_status'], 'UNVERIFIED')
        self.assertTrue(all(row['offline_check'] == 'PASS' for row in report['checks']))
        self.assertFalse(report['command_ready'])
        self.assertFalse(report['control_authorized'])
        self.assertEqual(report['actions'], [])

    def test_schema_and_freshness_fail_closed(self):
        for value in (None, {}, dict(evidence(), unexpected=True)):
            self.assertEqual(assess(value)['overall_status'], 'BLOCKED')
        for age in (-1, 31, True, float('nan'), float('inf'), 10 ** 1000):
            value = evidence()
            value['age_seconds'] = age
            self.blocked(value, 'freshness')

    def test_normal_agent_external_ownership_and_duplicates_reject(self):
        for key, supplied in (('agent_entrypoint', 'robot_agent_node'), ('creator_owned', False),
                              ('agent_count', 2), ('gateway_count', 0), ('agent_pid', True)):
            value = evidence()
            value['ownership'][key] = supplied
            self.blocked(value, 'ownership')

    def test_gateway_identity_and_restart_drift_reject(self):
        for key, supplied in (('container_id', 'f' * 64), ('image_id', 'sha256:' + 'f' * 64),
                              ('platform', 'linux/amd64'), ('restart_policy', 'always')):
            value = evidence()
            value['gateway'][key] = supplied
            self.blocked(value, 'gateway')

    def test_legacy_requires_exact_reviewed_dormant_identity(self):
        for key, supplied in (('container_id', 'f' * 64), ('state', 'running'), ('exclusion_reviewed', False)):
            value = evidence()
            value['legacy'][key] = supplied
            self.blocked(value, 'legacy')

    def test_dds_domain_rmw_and_peer_evidence_must_agree(self):
        for key, supplied in (('gateway_domain', 78), ('gateway_rmw', 'rmw_other'), ('isolation_reviewed', False)):
            value = evidence()
            value['dds'][key] = supplied
            self.blocked(value, 'dds')

    def test_storage_overlap_permissions_and_unapproved_initialization_reject(self):
        for key, supplied in (('media_path', '/offline/state/media'), ('state_path', '/offline/../state'),
                              ('state_mode', '0755'), ('uid', 0), ('init_migration_approved', False),
                              ('media_ro', False), ('filesystem', 'overlay')):
            value = evidence()
            value['storage'][key] = supplied
            self.blocked(value, 'storage')

    def test_resources_cleanup_and_backend_require_scoped_evidence(self):
        for group, key, supplied in (('resources', 'uncapped_trial_reviewed', False),
                ('resources', 'cpu_budget', float('inf')), ('resources', 'cpu_budget', 10 ** 1000),
                ('cleanup', 'creator_cleanup_reviewed', False), ('cleanup', 'automatic_restart', True),
                ('backend', 'staging_authorized', False), ('backend', 'staging_artifact_reviewed', False)):
            value = evidence()
            value[group][key] = supplied
            self.blocked(value, group)
        value = evidence()
        value['ownership']['run_id'] = 'PRIVATE_EVIDENCE_MUST_NOT_BE_ECHOED'
        self.assertNotIn('PRIVATE_EVIDENCE', json.dumps(assess(value)))


if __name__ == '__main__':
    unittest.main()
