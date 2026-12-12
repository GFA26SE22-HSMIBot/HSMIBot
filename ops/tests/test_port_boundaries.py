"""Cross-component port boundaries, evaluated without runtime or hardware I/O."""

import ast
import importlib
import io
from pathlib import Path
import runpy
import sys
import types
import unittest
from unittest import mock

from robot_ops import active_map, bringup
from robot_ops.__main__ import main
from test_full_map_default import Action, Configuration

ROOT = Path(__file__).resolve().parents[2]


class PortBoundaryTests(unittest.TestCase):
    def test_minimal_prerequisites_never_reference_full_agent_or_hardware(self):
        report = bringup.inspect('up', 'minimal')
        rows = {row['name']: row for row in report['components']}
        self.assertEqual({step['component'] for step in report['plan']},
                         {'ros_runtime', 'agent_dependencies', 'transport', 'agent', 'backend'})
        seen = set()
        for step in report['plan']:
            self.assertLessEqual(set(step['depends_on']), seen)
            self.assertFalse(step['executes'])
            seen.add(step['component'])
        sources = {path for name in seen for path in rows[name]['sources']}
        self.assertIn('ros2_ws/src/robot_agent/robot_agent/wait_only_test_node.py', sources)
        for path in sources:
            self.assertFalse(any(part in path for part in (
                'agent_node.py', '/navigation/', '/adapters/', '/world_model',
                '/robot_gateway/', '/driver/', 'gateway.Dockerfile')))
        self.assertEqual(rows['transport']['status'], 'BLOCKED')
        self.assertEqual(rows['transport']['source_audit'], 'NOT_IMPLEMENTED')

    def test_operations_do_not_import_legacy_transport_or_new_live_execution(self):
        files = sorted((ROOT / 'ops/robot_ops').glob('*.py'))
        for path in files:
            tree = ast.parse(path.read_text())
            for node in ast.walk(tree):
                imported = ([alias.name for alias in node.names] if isinstance(node, ast.Import)
                            else [node.module or ''] if isinstance(node, ast.ImportFrom) else [])
                for name in imported:
                    self.assertFalse(name.startswith(('robot_gateway', 'websockets', 'paho',
                                                      'gateway_g4', 'gateway_staging', 'g4_one_shot')), path)
            # Imports themselves must be passive, including stationary_runtime.
            with mock.patch('subprocess.Popen', side_effect=AssertionError('runtime forbidden')):
                importlib.import_module('robot_ops.' + path.stem)

    def test_unimplemented_transport_cannot_be_armed_by_up_or_down(self):
        with mock.patch('subprocess.Popen', side_effect=AssertionError('runtime forbidden')):
            for command in ('up', 'down'):
                for profile in ('full', 'minimal'):
                    report = bringup.inspect(command, profile)
                    self.assertIn('MQTT_TRANSPORT_NOT_IMPLEMENTED', report['blockers'])
                    self.assertEqual(report['actions'], [])
                    self.assertEqual(report['overall_status'], 'BLOCKED')
                    for key in ('full_ready', 'minimal_ready', 'control_authorized',
                                'command_ready', 'backend_command_ready', 'lifecycle_enabled'):
                        self.assertFalse(report[key])
                    self.assertEqual(main([command, '--profile', profile, '--execute', '--json'],
                                          stdout=io.StringIO(), stderr=io.StringIO()), 64)

    def test_stationary_launch_graph_has_only_sensor_odometry_and_tf_nodes(self):
        exports = {
            'launch': {'LaunchDescription': Action},
            'launch.actions': {name: Action for name in ('DeclareLaunchArgument',
                'IncludeLaunchDescription', 'TimerAction', 'ExecuteProcess')},
            'launch.conditions': {'IfCondition': Action},
            'launch.launch_description_sources': {'PythonLaunchDescriptionSource': Action},
            'launch.substitutions': {'LaunchConfiguration': Configuration, 'PathJoinSubstitution': Action},
            'launch_ros.actions': {'Node': Action},
            'launch_ros.substitutions': {'FindPackageShare': Action},
            'nav2_common.launch': {'ReplaceString': Action},
        }
        modules = {}
        for name, values in exports.items():
            modules[name] = types.ModuleType(name)
            modules[name].__dict__.update(values)
        path = ROOT / 'ros2_ws/src/bringup/launch/hsmibot_stationary.launch.py'
        with mock.patch.dict(sys.modules, modules), \
                mock.patch('subprocess.Popen', side_effect=AssertionError('runtime forbidden')):
            graph = runpy.run_path(str(path))['generate_launch_description']()
        actions = list(graph.args[0])
        for action in actions[:]:
            actions.extend(action.kwargs.get('actions', []))
        nodes = [action for action in actions if 'package' in action.kwargs]
        self.assertEqual({node.kwargs['package'] for node in nodes},
                         {'tf2_ros', 'sllidar_ros2', 'rf2o_laser_odometry', 'robot_localization'})
        processes = [action.kwargs['cmd'] for action in actions if 'cmd' in action.kwargs]
        self.assertEqual(len(processes), 1)
        self.assertTrue(processes[0][2].endswith('/vision/scripts/vision_worker.py'))
        includes = [action for action in actions if 'launch_arguments' in action.kwargs]
        self.assertEqual(len(includes), 1)  # Aurora930, no composed base or navigation launch.

    def test_canonical_and_backup_map_yaml_resolve_to_separate_pgm_files(self):
        canonical = active_map.inspect(ROOT)
        self.assertEqual(canonical['status'], 'REGISTERED')
        measured = active_map.fingerprint(ROOT, canonical['map_name'])
        self.assertEqual(canonical['image_sha256'], measured['image_sha256'])
        self.assertTrue((ROOT / active_map.MAPS_REL / measured['image_name']).read_bytes().startswith(b'P5'))
        for name in ('map_apartment_20261104', 'map_classroom_3_20261023', 'map_classroom_2'):
            measured = active_map.fingerprint(ROOT, name + '.yaml')
            self.assertEqual(measured['image_name'], name + '.pgm')
            self.assertTrue((ROOT / active_map.MAPS_REL / measured['image_name']).read_bytes().startswith(b'P5'))


if __name__ == '__main__':
    unittest.main()
