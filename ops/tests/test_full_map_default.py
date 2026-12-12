"""Exercise map selection and the Nav2 include chain with ROS API doubles only."""

import contextlib
import io
import json
import os
from pathlib import Path
import runpy
import sys
import tempfile
import types
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_ops import active_map, bringup
from robot_ops.__main__ import main

ROOT = Path(__file__).resolve().parents[2]
NAV = ROOT / 'ros2_ws/src/navigation'
NEW_MAP = 'map_apartment_20261104.yaml'
REGISTERED_MAP = json.loads((ROOT / active_map.CONFIG_REL).read_text())['active_map']


class Action:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


class Configuration:
    def __init__(self, name, default=None):
        self.name, self.default = name, default

    def perform(self, context):
        return context.get(self.name, self.default)


def evaluate(value, context):
    return value.perform(context) if isinstance(value, Configuration) else value


@contextlib.contextmanager
def fake_ros():
    """No ROS installation, node construction, subprocesses or Docker required."""
    modules = {}
    exports = {
        'launch': {'Action': Action, 'LaunchDescription': Action, 'LaunchService': Action},
        'launch.actions': {name: Action for name in (
            'DeclareLaunchArgument', 'IncludeLaunchDescription', 'OpaqueFunction',
            'GroupAction', 'SetEnvironmentVariable')},
        'launch.launch_description_sources': {'PythonLaunchDescriptionSource': Action},
        'launch.substitutions': {'LaunchConfiguration': Configuration, 'PythonExpression': Action},
        'launch.conditions': {'UnlessCondition': Action},
        'launch.events': {'Shutdown': Action},
        'launch.logging': {'get_logger': lambda name: mock.Mock()},
        'launch.utilities': {
            'normalize_to_list_of_substitutions': lambda value: [value],
            'perform_substitutions': lambda context, values: ''.join(str(evaluate(v, context)) for v in values)},
        'launch_ros.actions': {'Node': Action, 'LoadComposableNodes': Action},
        'launch_ros.descriptions': {'ComposableNode': Action},
        'launch_ros.actions.load_composable_nodes': {
            'get_composable_node_load_request': mock.Mock(side_effect=AssertionError('requires Humble converter test'))},
        'launch_ros.ros_adapters': {'get_ros_node': mock.Mock(side_effect=AssertionError('ROS runtime forbidden'))},
        'composition_interfaces.srv': {'LoadNode': types.SimpleNamespace(Request=types.SimpleNamespace),
                                       'ListNodes': types.SimpleNamespace(Request=types.SimpleNamespace)},
        'ament_index_python.packages': {'get_package_share_directory': lambda name: str(NAV)},
    }
    for name, attributes in exports.items():
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        modules[name] = module
    with mock.patch.dict(sys.modules, modules):
        yield


class FullMapDefaultTests(unittest.TestCase):
    def test_full_cli_and_human_plan_select_verified_new_map_without_runtime(self):
        output = io.StringIO()
        with mock.patch('subprocess.Popen', side_effect=AssertionError('runtime forbidden')):
            self.assertEqual(main(['up', '--json'], stdout=output, stderr=io.StringIO()), 2)
        report = json.loads(output.getvalue())
        localization = next(row for row in report['components'] if row['name'] == 'localization')
        selection = localization['map_selection']
        self.assertEqual(selection, active_map.inspect(ROOT))
        self.assertEqual(selection['status'], 'REGISTERED')
        self.assertEqual(selection['docker_map_path'], active_map.DOCKER_MAPS_DIR + '/' + REGISTERED_MAP['map_name'])
        self.assertEqual(report['actions'], [])
        self.assertFalse(report['full_ready'])
        self.assertFalse(report['control_authorized'])
        human = io.StringIO()
        main(['up'], stdout=human, stderr=io.StringIO())
        self.assertIn(selection['docker_map_path'], human.getvalue())

    def test_minimal_does_not_even_read_map_or_initialize_navigation(self):
        with mock.patch.object(active_map, 'inspect', side_effect=AssertionError('no map in MINIMAL')), \
                mock.patch('subprocess.Popen', side_effect=AssertionError('no runtime in MINIMAL')):
            output = io.StringIO()
            self.assertEqual(main(['up', '--minimal', '--json'], stdout=output, stderr=io.StringIO()), 2)
        report = json.loads(output.getvalue())
        for row in report['components']:
            self.assertNotIn('map_selection', row)
            if row['name'] in ('localization', 'navigation'):
                self.assertEqual(row['status'], 'DISABLED')
        self.assertFalse({'localization', 'navigation'} & {row['component'] for row in report['plan']})
        self.assertEqual(report['actions'], [])

    def test_bad_registry_blocks_full_without_fallback_or_false_ready(self):
        with mock.patch.object(active_map, 'inspect', return_value={
                'status': 'BLOCKED', 'code': 'ACTIVE_MAP_CHANGED', 'docker_map_path': None}):
            report = bringup.inspect('up')
        self.assertIn('ACTIVE_MAP_CHANGED', report['blockers'])
        self.assertFalse(report['full_ready'])
        self.assertEqual(report['actions'], [])

    def load_launch(self):
        with fake_ros():
            return runpy.run_path(str(NAV / 'launch/hsmibot_registered_map.launch.py'))

    def invoke(self, launch, context=None):
        # Project the existing workspace bind onto local files, preserving all
        # relative paths; production constants are checked separately below.
        function = launch['_verify_map']
        with mock.patch.dict(function.__globals__, {
                'MAP_ROOT': ROOT / active_map.MAPS_REL, 'NAVIGATION_ROOT': NAV,
                'MAP_CONFIG': ROOT / active_map.CONFIG_REL}):
            return function(context or dict(map_yaml='', map_yaml_sha256='', map_image_sha256=''))

    def test_default_flows_once_through_bringup_to_map_server_and_amcl(self):
        launch = self.load_launch()
        self.assertEqual(str(launch['MAP_ROOT']), active_map.DOCKER_MAPS_DIR)
        self.assertEqual(str(launch['MAP_CONFIG']),
                         '/home/ubuntu/ros2_ws/src/navigation/config/active-map.json')
        includes = self.invoke(launch)
        self.assertEqual(len(includes), 1)
        include = includes[0]
        self.assertEqual(include.args[0].args[0], str(NAV / 'launch/include/bringup.launch.py'))
        arguments = dict(include.kwargs['launch_arguments'])
        arguments = {key: evaluate(value, {}) for key, value in arguments.items()}
        self.assertEqual(arguments['map'], str(ROOT / active_map.MAPS_REL / REGISTERED_MAP['map_name']))
        self.assertEqual(arguments['autostart'], 'false')
        with fake_ros(), mock.patch.dict(os.environ, {'need_compile': 'False'}):
            source = runpy.run_path(str(NAV / 'launch/include/bringup.launch.py'))
            actions = source['launch_setup'](arguments)
            for action in actions:
                if action.args and isinstance(action.args[0], str) and 'default_value' in action.kwargs:
                    arguments.setdefault(action.args[0], action.kwargs['default_value'])
            group = next(action for action in actions if action.args and isinstance(action.args[0], list))
            assemble = group.args[0][0]
            self.assertIs(assemble.kwargs['function'], source['_assemble'])
            children = source['_assemble'](arguments, str(NAV))
            self.assertEqual(len(children), 2)  # one container, one loader for both groups
            self.assertEqual(children[0].kwargs['executable'], 'component_container_isolated')
            nodes = children[1].descriptions
        components = {node.kwargs['name']: node for node in nodes}
        self.assertEqual(len(components), 11)
        self.assertTrue({'map_server', 'amcl', 'lifecycle_manager_localization',
                         'controller_server', 'bt_navigator', 'lifecycle_manager_navigation'} <= set(components))
        params = components['map_server'].kwargs['parameters'][-1]
        self.assertEqual(evaluate(params['yaml_filename'], arguments), arguments['map'])
        lifecycle = components['lifecycle_manager_localization'].kwargs['parameters'][0]
        self.assertEqual(evaluate(lifecycle['autostart'], arguments), 'false')
        lifecycle = components['lifecycle_manager_navigation'].kwargs['parameters'][0]
        self.assertEqual(evaluate(lifecycle['autostart'], arguments), 'false')

    def test_partial_override_never_uses_default_hashes(self):
        launch = self.load_launch()
        for key in ('map_yaml', 'map_yaml_sha256', 'map_image_sha256'):
            context = dict(map_yaml='', map_yaml_sha256='', map_image_sha256='')
            context[key] = 'untrusted'
            with self.subTest(key=key), self.assertRaisesRegex(RuntimeError, 'ACTIVE_MAP_VERIFICATION_FAILED'):
                self.invoke(launch, context)

    def test_full_follows_the_hash_pinned_registry_and_refuses_explicit_overrides(self):
        launch = self.load_launch()
        function = launch['_verify_map']
        source = ROOT / active_map.MAPS_REL
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            maps = root / 'maps'
            maps.mkdir()
            image = maps / 'home_20261110.pgm'
            image.write_bytes((source / 'map_apartment_20261104.pgm').read_bytes())
            yaml_path = maps / 'home_20261110.yaml'
            yaml_path.write_text((source / NEW_MAP).read_text().replace('map_apartment_20261104.pgm', image.name))
            config = root / 'active-map.json'
            hashes = dict(yaml_sha256=active_map.sha256_file(yaml_path), image_sha256=active_map.sha256_file(image))
            config.write_text(json.dumps(dict(schema_version='1.0', active_map=dict(
                map_name=yaml_path.name, image_name=image.name, **hashes))))
            context = dict(map_yaml='', map_yaml_sha256='', map_image_sha256='', full_navigation='true')
            with mock.patch.dict(function.__globals__, {'MAP_ROOT': maps, 'MAP_CONFIG': config}):
                include, = function(context)
                arguments = {key: evaluate(value, {}) for key, value in dict(include.kwargs['launch_arguments']).items()}
                self.assertEqual(arguments['map'], str(yaml_path))
                override = dict(context, map_yaml=str(yaml_path), map_yaml_sha256=hashes['yaml_sha256'],
                                map_image_sha256=hashes['image_sha256'])
                with self.assertRaisesRegex(RuntimeError, 'FULL requires the registered active map'):
                    function(override)
                self.assertEqual(len(function(dict(override, full_navigation='false'))), 1)
                # Right after Apply Map START is moved aside: FULL still comes up with AMCL unseeded; a START
                # recorded for another map is INVALID (unseeded, admission fails closed) and start_pose:=true aborts.
                start = root / 'start-pose.json'
                with mock.patch.dict(function.__globals__, {
                        'START_POSE_CONFIG': start, 'PARAMS_FILE': NAV / 'config/nav2_params.yaml'}), \
                        mock.patch.object(launch['seeded_params'], '__defaults__', (directory,)):
                    for record in (None, dict(schema_version='1.0', map_name=NEW_MAP, endpoint_key='START',
                                              x=1.2, y=-2.3, yaw=0.0)):
                        if record is not None:
                            start.write_text(json.dumps(record))
                        with self.subTest(record=record), contextlib.redirect_stdout(io.StringIO()) as out:
                            include, = function(dict(context, autostart='true', start_pose='auto'))
                        params_file = evaluate(dict(include.kwargs['launch_arguments'])['params_file'], {})
                        import yaml
                        amcl = yaml.safe_load(Path(params_file).read_text())['amcl']['ros__parameters']
                        self.assertIs(amcl['set_initial_pose'], False)
                        self.assertIn('START_POSE_UNCONFIGURED' if record is None else 'START_POSE_INVALID',
                                      out.getvalue())
                    with self.assertRaisesRegex(RuntimeError, 'START_POSE_VERIFICATION_FAILED'):
                        function(dict(context, start_pose='true'))
                data = image.read_bytes()
                image.write_bytes(data[:-1] + bytes([data[-1] ^ 1]))
                with self.assertRaisesRegex(RuntimeError, 'ACTIVE_MAP_VERIFICATION_FAILED'):
                    function(context)

    def test_missing_or_tampered_runtime_files_abort_before_including_nav2(self):
        launch = self.load_launch()
        function = launch['_verify_map']
        context = dict(map_yaml='', map_yaml_sha256='', map_image_sha256='')
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / 'active-map.json'
            maps = root / 'maps'
            maps.mkdir()
            original = json.loads((ROOT / active_map.CONFIG_REL).read_text())
            map_name, image_name = REGISTERED_MAP['map_name'], REGISTERED_MAP['image_name']
            for filename in (map_name, image_name):
                (maps / filename).write_bytes((ROOT / active_map.MAPS_REL / filename).read_bytes())
            config.write_text(json.dumps(original))
            with mock.patch.dict(function.__globals__, {'MAP_ROOT': maps, 'MAP_CONFIG': config}):
                self.assertEqual(len(function(context)), 1)
                for corruption in ('missing_registry', 'invalid_registry', 'missing_image', 'changed_image', 'changed_yaml'):
                    with self.subTest(corruption=corruption):
                        config.write_text(json.dumps(original))
                        for filename in (map_name, image_name):
                            (maps / filename).write_bytes((ROOT / active_map.MAPS_REL / filename).read_bytes())
                        if corruption == 'missing_registry':
                            config.unlink()
                        elif corruption == 'invalid_registry':
                            config.write_text('{"schema_version":"1.0","active_map":null}')
                        elif corruption == 'missing_image':
                            (maps / image_name).unlink()
                        elif corruption == 'changed_image':
                            (maps / image_name).write_bytes(b'corrupt')
                        else:
                            (maps / map_name).write_text('image: legacy.pgm')
                        with self.assertRaisesRegex(RuntimeError, 'ACTIVE_MAP_VERIFICATION_FAILED'):
                            function(context)

    def test_workspace_and_package_install_preserve_yaml_image_pair_and_registry(self):
        import yaml
        path = ROOT / active_map.MAPS_REL / REGISTERED_MAP['map_name']
        image = path.parent / yaml.safe_load(path.read_bytes())['image']
        self.assertEqual(image.name, REGISTERED_MAP['image_name'])
        self.assertTrue(image.is_file())
        # Execute only setuptools metadata with setup() replaced; no build/ROS.
        for package, expected in (
                ('slam', {'maps/' + path.name, 'maps/' + image.name}),
                ('navigation', {'config/active-map.json'})):
            package_root = ROOT / 'ros2_ws/src' / package
            with mock.patch('setuptools.setup') as setup, \
                    mock.patch('glob.glob', side_effect=lambda pattern: [
                        str(item.relative_to(package_root)) for item in package_root.glob(pattern)]):
                runpy.run_path(str(package_root / 'setup.py'))
            data = setup.call_args.kwargs['data_files']
            installed = {filename for _, filenames in data for filename in filenames}
            self.assertTrue(expected <= installed, expected - installed)


if __name__ == '__main__':
    unittest.main()
