"""SB-01 offline safety/contract tests; no live Docker, ROS or hardware calls."""

import ast
import importlib
import io
import json
import os
from pathlib import Path
import runpy
import sys
import unittest
from unittest import mock

import test_inspection as fixtures
import test_supervision as supervision_fixtures
from robot_ops import bringup
from robot_ops import active_map
from robot_ops.__main__ import main
from robot_ops.inspection import CommandResult, InspectionError, ReadOnlySystem
from robot_ops import supervision


ROOT = Path(__file__).resolve().parents[2]
MINIMUM = {'ros_runtime', 'agent_dependencies', 'gateway_image', 'gateway', 'agent', 'backend'}
FULL = MINIMUM | {'rrc', 'lidar', 'odometry_tf', 'localization', 'navigation', 'camera',
                  'camera_media', 'arduino', 'environment', 'voice'}


class BringupTests(unittest.TestCase):
    def setUp(self):
        self.system = supervision_fixtures.System()
        self.supervisor = supervision.Supervisor(system=self.system, monotonic=lambda: 100.0)

    def call(self, *args):
        out, err = io.StringIO(), io.StringIO()
        code = main(list(args), stdout=out, stderr=err, supervisor=self.supervisor)
        return code, out.getvalue(), err.getvalue()

    def report(self, command='up', profile='full'):
        return json.loads(self.call(command, '--json', '--profile', profile)[1])

    @staticmethod
    def rows(report):
        return {row['name']: row for row in report['components']}

    def test_full_graph_covers_every_required_product_capability(self):
        report = self.report()
        selected = {step['component'] for step in report['plan']}
        self.assertEqual(selected, FULL)
        self.assertEqual(report['target_readiness'], 'FULL_READY')
        rows = self.rows(report)
        self.assertEqual(rows['face_recognition']['requirement'], 'conditional')
        self.assertEqual(rows['face_recognition']['code'], 'CONDITIONAL_DEPLOYMENT_SELECTION_UNVERIFIED')
        self.assertEqual(rows['vision']['requirement'], 'optional')

    def test_minimal_graph_has_only_wait_dependencies(self):
        report = self.report(profile='minimal')
        self.assertEqual({step['component'] for step in report['plan']}, MINIMUM)
        self.assertEqual(report['target_readiness'], 'MINIMAL_READY')
        for name, row in self.rows(report).items():
            if name not in MINIMUM:
                self.assertEqual(row['requirement'], 'excluded')
                self.assertEqual(row['status'], 'DISABLED')
        self.assertIn('rclpy/std_msgs', self.rows(report)['agent_dependencies']['environment'])
        self.assertNotIn('Nav2/action messages', self.rows(report)['agent_dependencies']['environment'])

    def test_both_graphs_are_closed_and_topologically_ordered(self):
        for profile in ('full', 'minimal'):
            seen = set()
            for step in self.report(profile=profile)['plan']:
                self.assertTrue(set(step['depends_on']) <= seen, step)
                self.assertNotIn(step['component'], seen)
                self.assertFalse(step['executes'])
                seen.add(step['component'])

    def test_gateway_precedes_agent_and_backend_in_both_profiles(self):
        for profile in ('full', 'minimal'):
            steps = [step['component'] for step in self.report(profile=profile)['plan']]
            self.assertLess(steps.index('gateway'), steps.index('agent'))
            self.assertLess(steps.index('agent'), steps.index('backend'))

    def test_default_is_full_and_minimal_alias_matches_explicit_profile(self):
        for command in ('up', 'down', 'bringup-status'):
            report = json.loads(self.call(command, '--json')[1])
            self.assertEqual(report['profile'], 'full')
            alias = json.loads(self.call(command, '--minimal', '--json')[1])
            self.assertEqual(alias['profile'], 'minimal')
            self.assertEqual(alias['components'], self.report(command, 'minimal')['components'])

    def test_unknown_profiles_reject_before_observation(self):
        for command in ('up', 'down', 'bringup-status'):
            for profile in ('stationary-observation', 'FULL', '', fixtures.SECRET):
                code, out, err = self.call(command, '--profile', profile, '--json')
                report = json.loads(out)
                self.assertEqual(code, 64)
                self.assertEqual(report['report_kind'], 'simple_bringup')
                self.assertEqual(report['blockers'], ['UNKNOWN_PROFILE'])
                self.assertNotIn(fixtures.SECRET, out + err)
        self.assertEqual(self.system.calls, [])

    def test_conflicting_profile_selectors_are_invalid(self):
        code, out, _ = self.call('up', '--minimal', '--profile', 'full', '--json')
        self.assertEqual(code, 64)
        self.assertEqual(json.loads(out)['blockers'], ['INVALID_ARGUMENTS'])
        self.assertEqual(self.system.calls, [])

    def test_error_json_retains_success_schema_without_echoing_input(self):
        expected = set(self.report())
        code, out, _ = self.call('up', '--profile', fixtures.SECRET, '--json')
        report = json.loads(out)
        self.assertEqual(code, 64)
        self.assertEqual(set(report), expected)
        self.assertIsNone(report['profile'])
        self.assertIsNone(report['target_readiness'])

    def test_api_rejects_unknown_command_and_profile_without_probes(self):
        for command, profile in (('start', 'full'), ('up', 'other')):
            with self.assertRaises(InspectionError):
                bringup.inspect(command, profile, supervisor=self.supervisor)
        self.assertEqual(self.system.calls, [])

    def test_missing_navigation_and_camera_remain_individually_unverified(self):
        rows = self.rows(self.report('bringup-status'))
        for name in ('camera', 'navigation', 'localization', 'odometry_tf'):
            self.assertEqual(rows[name]['requirement'], 'required')
            self.assertEqual(rows[name]['status'], 'UNVERIFIED')
            self.assertEqual(rows[name]['code'], 'NO_APPROVED_COMPONENT_READINESS_PROBE')
        self.assertFalse(self.report('bringup-status')['full_ready'])

    def test_stopped_ros_blocks_agent_without_saying_container_is_agent(self):
        rows = self.rows(self.report('bringup-status', 'minimal'))
        self.assertEqual(rows['ros_runtime']['code'], 'ROS_CONTAINER_NOT_RUNNING')
        self.assertEqual(rows['agent']['code'], 'AGENT_ABSENT_OR_UNSAFE')
        self.assertEqual(rows['agent']['observation_state'], 'PROCESS_STOPPED')

    def running(self, agent=True, gateway=False, duplicate=False):
        self.system.rows[0]['state'] = 'running'
        self.system.container.update(status='running', running=True, finished_at='0001-01-01T00:00:00Z')
        processes = [(1, ['sleep', 'infinity'], 'S')]
        if agent:
            processes.append((11, ['/opt/lib/robot_agent/robot_agent_node'], 'S'))
        if duplicate:
            processes.append((12, ['/opt/lib/robot_agent/robot_agent_node'], 'S'))
        if gateway:
            processes.append((13, ['/opt/lib/robot_gateway/robot_gateway_node'], 'S'))
        self.system.processes(processes)

    def test_running_container_without_agent_is_blocked(self):
        self.running(agent=False)
        rows = self.rows(self.report('bringup-status', 'minimal'))
        self.assertEqual(rows['ros_runtime']['observation_state'], 'CONTAINER_RUNNING')
        self.assertEqual(rows['agent']['status'], 'BLOCKED')

    def test_process_running_never_becomes_component_ready(self):
        self.running()
        report = self.report('bringup-status', 'minimal')
        self.assertEqual(self.rows(report)['agent']['observation_state'], 'PROCESS_RUNNING')
        self.assertEqual(self.rows(report)['agent']['status'], 'UNVERIFIED')
        self.assertFalse(report['minimal_ready'])

    def test_gateway_image_only_never_means_gateway_runtime_ready(self):
        report = self.report('bringup-status', 'minimal')
        rows = self.rows(report)
        self.assertEqual(rows['gateway_image']['observation_state'], 'IMAGE_READY')
        self.assertEqual(rows['gateway']['status'], 'UNVERIFIED')
        self.assertEqual(rows['gateway']['code'], 'SEPARATE_GATEWAY_NOT_INSPECTED_OR_ENROLLED')
        self.assertFalse(report['backend_command_ready'])

    def test_gateway_candidate_in_shared_ros_container_blocks_topology(self):
        self.running(gateway=True)
        rows = self.rows(self.report('bringup-status'))
        self.assertEqual(rows['gateway']['status'], 'BLOCKED')
        self.assertEqual(rows['gateway']['code'], 'GATEWAY_CANDIDATE_IN_SHARED_ROS_CONTAINER')

    def test_duplicate_agent_propagates_blocker_without_adoption(self):
        self.running(duplicate=True)
        report = self.report('bringup-status')
        self.assertEqual(self.rows(report)['agent']['status'], 'BLOCKED')
        self.assertIn('DUPLICATE_PROCESSES', report['blockers'])
        self.assertFalse(report['control_authorized'])

    def test_legacy_container_remains_unreviewed_without_modification(self):
        self.system.rows.append(dict(id='c' * 64, name='hsmibot-ros', state='exited'))
        report = self.report('bringup-status')
        self.assertIn('UNREVIEWED_ADDITIONAL_CONTAINERS', report['blockers'])
        self.assertEqual(self.system.rows[-1]['name'], 'hsmibot-ros')
        self.assertTrue(set(self.system.calls) <= supervision.SUPERVISION_COMMANDS)

    def test_missing_dds_and_storage_evidence_stays_unverified(self):
        report = self.report('bringup-status', 'minimal')
        gates = {gate['name']: gate for gate in report['gates']}
        self.assertEqual(gates['dds']['status'], 'UNVERIFIED')
        self.assertEqual(gates['storage']['status'], 'UNVERIFIED')
        self.assertEqual(gates['resources']['status'], 'UNVERIFIED')

    def test_backend_e2e_unknown_even_if_both_processes_exist(self):
        self.running(gateway=True)
        report = self.report('bringup-status', 'minimal')
        self.assertEqual(self.rows(report)['backend']['status'], 'UNVERIFIED')
        self.assertFalse(report['backend_command_ready'])
        self.assertFalse(report['command_ready'])

    def test_rrc_setup_is_full_blocker_without_forbidding_safe_motor_zero(self):
        full = self.report()
        self.assertIn('RRC_SERVO_INITIALIZATION_AND_MOTION_FENCE_UNVERIFIED', full['blockers'])
        self.assertIn('safe motor-zero', self.rows(full)['rrc']['shutdown'])
        minimal = self.report(profile='minimal')
        self.assertNotIn('RRC_SERVO_INITIALIZATION_AND_MOTION_FENCE_UNVERIFIED', minimal['blockers'])
        self.assertEqual(self.rows(minimal)['rrc']['status'], 'DISABLED')
        self.assertIn('ISOLATED_WAIT_DEPLOYMENT_AND_DDS_BOUNDARY_UNVERIFIED', minimal['blockers'])

    def test_up_down_are_pure_dry_run_and_never_query_system(self):
        with fixtures.passive_write_guard(self, [], readable_paths=self.map_read_paths()):
            for command in ('up', 'down'):
                report = bringup.inspect(command, supervisor=self.supervisor)
                self.assertEqual(report['exit_code'], 2)
                self.assertTrue(report['dry_run'])
                self.assertEqual(report['actions'], [])
                self.assertIsNone(report['passive_supervision'])
        self.assertEqual(self.system.calls, [])

    def test_status_has_same_passive_write_guard_as_supervision(self):
        self.running()
        with fixtures.passive_write_guard(self, [], readable_paths=self.map_read_paths()):
            report = bringup.inspect('bringup-status', supervisor=self.supervisor)
        self.assertFalse(report['dry_run'])
        self.assertEqual(report['actions'], [])
        self.assertTrue(all(path.startswith('/proc/') for path in self.system.reads))

    @staticmethod
    def map_read_paths():
        config = ROOT / active_map.CONFIG_REL
        record = json.loads(config.read_text())['active_map']
        return (config, ROOT / active_map.MAPS_REL / record['map_name'],
                ROOT / active_map.MAPS_REL / record['image_name'])

    def test_actual_status_boundary_spawns_only_existing_readonly_argv(self):
        def fake_popen(argv, **kwargs):
            result = self.system.run(argv, 1)
            self.assertFalse(kwargs['shell'])
            self.assertEqual(kwargs['env']['HOME'], '/nonexistent')
            return fixtures.PipeChild(result.output)

        with mock.patch('subprocess.Popen', side_effect=fake_popen) as popen:
            report = bringup.inspect('bringup-status')
        self.assertEqual(report['exit_code'], 2)
        self.assertTrue(popen.called)
        self.assertTrue(set(self.system.calls) <= supervision.SUPERVISION_COMMANDS)

    def test_timeout_does_not_claim_absence_or_schedule_recovery(self):
        self.system.overrides[supervision.INVENTORY_COMMAND] = CommandResult('COMMAND_TIMEOUT')
        report = self.report('bringup-status')
        self.assertEqual(self.rows(report)['agent']['observation_state'], 'READINESS_UNVERIFIED')
        self.assertEqual(report['passive_supervision']['overall_status'], 'UNVERIFIED')
        self.assertEqual(report['actions'], [])

    def test_internal_errors_redact_and_preserve_new_schema(self):
        with mock.patch.object(self.supervisor, 'inspect', side_effect=RuntimeError(fixtures.SECRET)):
            code, out, err = self.call('bringup-status', '--json')
        self.assertEqual(code, 70)
        report = json.loads(out)
        self.assertEqual(report['report_kind'], 'simple_bringup')
        self.assertFalse(report['control_authorized'])
        self.assertNotIn(fixtures.SECRET, out + err)

    def test_all_entrypoints_reject_activation_options(self):
        for command in ('up', 'down', 'bringup-status'):
            for flag in ('--start', '--stop', '--restart', '--execute', '--force', '--live', '--enable-motors', '--nav2'):
                code, out, _ = self.call(command, flag, '--json')
                self.assertEqual(code, 64)
                self.assertEqual(json.loads(out)['actions'], [])
        self.assertEqual(self.system.calls, [])

    def test_environment_cannot_arm_lifecycle(self):
        with mock.patch.dict(os.environ, {'ROBOT_OPS_LIVE': '1', 'ROBOT_PROFILE': 'minimal',
                                         'ROBOT_AUTOSTART': '1', 'ROBOT_ENABLE_MOTORS': '1'}):
            report = json.loads(self.call('up', '--json')[1])
        self.assertEqual(report['profile'], 'full')
        self.assertFalse(report['lifecycle_enabled'])
        self.assertFalse(report['control_authorized'])

    def test_imports_never_execute_io_or_import_runtime(self):
        with fixtures.passive_write_guard(self, []):
            importlib.reload(bringup)
        tree = ast.parse(Path(bringup.__file__).read_text())
        modules = [node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)]
        self.assertEqual(set(modules), {'robot_ops.inspection', 'robot_ops.supervision',
                                        'robot_ops.active_map'})
        self.assertFalse(any(isinstance(node, ast.Import) for node in ast.walk(tree)))

    def test_wrappers_route_to_same_cli_without_activation(self):
        for script, command in (('robot-up', 'up'), ('robot-down', 'down'), ('robot-status', 'bringup-status')):
            with mock.patch('robot_ops.__main__.main', return_value=2) as entry, \
                    mock.patch.object(sys, 'argv', [script, '--minimal', '--json']), \
                    mock.patch.object(sys, 'path', sys.path[:]):
                with self.assertRaises(SystemExit) as raised:
                    runpy.run_path(str(ROOT / 'scripts' / script), run_name='__main__')
            self.assertEqual(raised.exception.code, 2)
            entry.assert_called_once_with([command, '--minimal', '--json'])

    def test_json_and_human_outputs_cannot_claim_ready_or_started(self):
        for command in ('up', 'down', 'bringup-status'):
            for profile in ('full', 'minimal'):
                code, out, err = self.call(command, '--profile', profile)
                self.assertEqual(code, 2)
                self.assertIn('LIVE LIFECYCLE UNAVAILABLE', out)
                self.assertIn('FULL_READY=false; MINIMAL_READY=false; BACKEND_COMMAND_READY=false', out)
                self.assertIn('BLOCKED', err)
                report = self.report(command, profile)
                for key in ('full_ready', 'minimal_ready', 'backend_command_ready',
                            'command_ready', 'control_authorized', 'lifecycle_enabled'):
                    self.assertIs(report[key], False)

    def test_source_references_exist_and_new_files_support_python310(self):
        for component in bringup.COMPONENTS:
            for source in component['sources']:
                self.assertTrue((ROOT / source).is_file(), source)
        for relative in ('ops/robot_ops/bringup.py', 'ops/robot_ops/__main__.py',
                         'ops/tests/test_bringup.py', 'scripts/robot-up', 'scripts/robot-down', 'scripts/robot-status'):
            ast.parse((ROOT / relative).read_text(), feature_version=(3, 10))

    def test_status_keeps_original_supervision_contract_unchanged(self):
        report = self.report('bringup-status')
        passive = report['passive_supervision']
        self.assertEqual(passive['report_kind'], 'passive_supervision')
        self.assertEqual(passive['schema_version'], '1.0')
        self.assertEqual(passive['processes']['gateway']['scope'], 'named_ros_container_only')
        self.assertFalse(passive['control_authorized'])


if __name__ == '__main__':
    unittest.main()
