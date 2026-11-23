"""T04 costmap/footprint/velocity audit: pure YAML/source checks and opt-in profile selection. No ROS."""

import ast
import math
import os
from pathlib import Path
import runpy
import tempfile
import unittest
from unittest import mock

import yaml

from test_full_map_default import NAV, ROOT, evaluate, fake_ros

SRC = ROOT / 'ros2_ws/src'
PARAMS = NAV / 'config/nav2_params.yaml'
DWB = NAV / 'config/nav2_controller_dwb.yaml'
HALF_LENGTH, HALF_WIDTH = 0.15, 0.125  # physical 0.30 x 0.25 m, centred on base_footprint
CIRCUMSCRIBED = math.hypot(HALF_LENGTH, HALF_WIDTH)


def load():
    return yaml.safe_load(PARAMS.read_text()), yaml.safe_load(DWB.read_text())


def costmaps(params):
    return {name: params[name][name]['ros__parameters'] for name in ('local_costmap', 'global_costmap')}


def launch():
    with fake_ros():
        return runpy.run_path(str(NAV / 'launch/hsmibot_registered_map.launch.py'))


class DefaultConfigurationTests(unittest.TestCase):
    def setUp(self):
        self.params, self.dwb = load()
        self.follow = self.dwb['controller_server']['ros__parameters']['FollowPath']

    def test_footprint_is_the_physical_rectangle_centred_on_base_footprint(self):
        expected = [[HALF_LENGTH, HALF_WIDTH], [HALF_LENGTH, -HALF_WIDTH],
                    [-HALF_LENGTH, -HALF_WIDTH], [-HALF_LENGTH, HALF_WIDTH]]
        for name, costmap in costmaps(self.params).items():
            with self.subTest(costmap=name):
                self.assertEqual(yaml.safe_load(costmap['footprint']), expected)
                self.assertEqual(costmap['robot_base_frame'], 'base_footprint')
                self.assertNotIn('robot_radius', costmap)

    def test_default_inflation_covers_the_circumscribed_radius(self):
        self.assertAlmostEqual(CIRCUMSCRIBED, 0.1953, places=4)
        for name, costmap in costmaps(self.params).items():
            inflation = costmap['inflation_layer']
            with self.subTest(costmap=name):
                self.assertEqual((inflation['inflation_radius'], inflation['cost_scaling_factor']), (0.22, 2.5))
                self.assertGreaterEqual(inflation['inflation_radius'], CIRCUMSCRIBED)

    def test_default_inflation_covers_the_collision_stop_zone(self):
        # Turning in place sweeps the stop zone's circumscribed circle; thinner inflation lets the planner park the
        # robot where its final turn trips the stop zone (Mission 34 at EP_PN2_02).
        points = self.params['collision_monitor']['ros__parameters']['stop_zone']['points']
        stop_radius = max(math.hypot(x, y) for x, y in zip(points[::2], points[1::2]))
        self.assertAlmostEqual(stop_radius, math.hypot(0.165, 0.14), places=4)
        for name, costmap in costmaps(self.params).items():
            with self.subTest(costmap=name):
                self.assertGreaterEqual(costmap['inflation_layer']['inflation_radius'], stop_radius)

    def test_default_dwb_speed_stays_at_the_mqtt_contract_and_under_the_smoother(self):
        smoother = self.params['velocity_smoother']['ros__parameters']
        self.assertEqual((self.follow['max_vel_x'], self.follow['max_speed_xy']), (0.2, 0.2))
        self.assertLessEqual(self.follow['max_vel_x'], 0.20)
        self.assertLessEqual(self.follow['max_speed_xy'], 0.20)
        self.assertLessEqual(self.follow['max_vel_x'], smoother['max_velocity'][0])
        self.assertLessEqual(self.follow['max_vel_theta'], smoother['max_velocity'][2])
        self.assertEqual(self.follow['max_vel_y'], 0.0)
        self.assertEqual(smoother['max_velocity'], [0.50, 0.0, 0.80])

    def test_dwb_never_samples_a_command_inside_the_motor_deadband(self):
        # Humble KinematicParameters::isValidSpeed rejects a sample only when |v_xy| < min_speed_xy AND
        # |theta| < min_speed_theta; both must be set or slow turns in place stay valid.
        follow = self.follow

        def valid(x, theta):
            return not (abs(x) < follow['min_speed_xy'] and abs(theta) < follow['min_speed_theta'])

        self.assertEqual((follow['min_speed_xy'], follow['min_speed_theta']), (0.05, 0.2))
        for theta in (0.02, 0.06, 0.1, 0.15):
            self.assertFalse(valid(0.0, theta))
        self.assertTrue(valid(0.0, 0.2))
        self.assertTrue(valid(0.05, 0.0))
        self.assertLess(follow['min_speed_xy'], follow['max_speed_xy'])
        self.assertLess(follow['min_speed_theta'], follow['max_vel_theta'])

    def test_bridge_gateway_and_contract_defaults_are_unchanged(self):
        bridge = (SRC / 'driver/controller/controller/minimal_motor_bridge.py').read_text()
        self.assertIn("os.environ.get('HSMIBOT_MAX_LINEAR_SPEED', '0.20')", bridge)
        self.assertIn('0.05 <= max_linear_speed <= 0.5', bridge)
        gate = ast.parse((SRC / 'driver/controller/controller/navigation_gate.py').read_text())
        init = next(node for node in ast.walk(gate) if isinstance(node, ast.FunctionDef) and node.name == '__init__')
        defaults = dict(zip([a.arg for a in init.args.args][-len(init.args.defaults):], init.args.defaults))
        self.assertEqual(defaults['max_linear_speed'].value, 0.2)
        gateway = (SRC / 'robot_mqtt_gateway/robot_mqtt_gateway/full_ros.py').read_text()
        # The Gateway reads the ceiling through the one shared rule rather than its own copy of the
        # environment lookup, so what it enforces is exactly what telemetry reports to the Backend.
        self.assertIn('self.max_linear_speed = full_protocol.max_linear_speed()', gateway)
        self.assertNotIn("os.environ.get('HSMIBOT_MAX_LINEAR_SPEED'", gateway)
        protocol = (SRC / 'robot_mqtt_gateway/robot_mqtt_gateway/full_protocol.py').read_text()
        self.assertIn("raw = (os.environ if environ is None else environ).get('HSMIBOT_MAX_LINEAR_SPEED')", protocol)
        self.assertIn('TELEOP_DEFAULT_LINEAR_SPEED = 0.20', protocol)
        self.assertIn('TELEOP_LINEAR_FLOOR <= value <= TELEOP_LINEAR_CEILING', protocol)
        self.assertIn("speed = value.get('max_speed', 0.2)", protocol)
        self.assertIn('not 0 < speed <= 0.2', protocol)
        self.assertIn("abs(linear['x']) > 0.5 or abs(angular['z']) > TELEOP_MAX_ANGULAR_SPEED", protocol)

    def test_collision_monitor_is_configured_around_the_footprint(self):
        monitor = self.params['collision_monitor']['ros__parameters']
        self.assertEqual((monitor['cmd_vel_in_topic'], monitor['cmd_vel_out_topic']),
                         ('/full/cmd_vel_smoothed', '/full/cmd_vel_safe'))
        self.assertEqual(monitor['base_frame_id'], 'base_footprint')
        self.assertEqual(monitor['polygons'], ['stop_zone', 'slowdown_zone'])
        stop, slow = monitor['stop_zone'], monitor['slowdown_zone']
        self.assertEqual((stop['action_type'], slow['action_type']), ('stop', 'slowdown'))
        self.assertTrue(stop['enabled'])
        self.assertTrue(slow['enabled'])
        self.assertEqual(slow['slowdown_ratio'], 0.4)
        for zone, margin in ((stop, 0.015), (slow, 0.33)):
            xs, ys = zone['points'][0::2], zone['points'][1::2]
            self.assertAlmostEqual(max(xs), HALF_LENGTH + margin)
            self.assertAlmostEqual(max(ys), HALF_WIDTH + margin)
            self.assertAlmostEqual(min(xs), -(HALF_LENGTH + margin))
            self.assertAlmostEqual(min(ys), -(HALF_WIDTH + margin))
        self.assertEqual(monitor['scan']['topic'], '/scan_raw')

    def test_lidar_mount_and_base_link_transforms_are_as_documented(self):
        source = (SRC / 'bringup/launch/hsmibot_stationary.launch.py').read_text()
        self.assertIn("'--x', '0', '--y', '0', '--z', '0.07'", source)
        self.assertIn("'--x', '-0.025', '--y', '0', '--z', '0.25'", source)

    def test_audit_document_lists_every_layer(self):
        text = (ROOT / 'docs/navigation-tuning-t04.md').read_text()
        for needle in ('max_vel_x', 'max_speed_xy', 'max_vel_theta', 'max_velocity', 'slowdown_ratio',
                       'HSMIBOT_MAX_LINEAR_SPEED', 'NavigationGate', 'max_speed', '0.5', 'inflation_radius',
                       'NOT verified', 'narrow_passage', 'speed_0_30'):
            self.assertIn(needle, text)


class UnknownSpaceTests(unittest.TestCase):
    """Multi-Map: map UNKNOWN cells stay NO_INFORMATION in the global costmap and the planner never uses them."""

    def setUp(self):
        self.params, _ = load()
        self.global_costmap = costmaps(self.params)['global_costmap']
        self.local_costmap = costmaps(self.params)['local_costmap']

    def test_planner_never_plans_through_unknown(self):
        planner = self.params['planner_server']['ros__parameters']
        self.assertEqual(planner['planner_plugins'], ['GridBased'])
        self.assertEqual(planner['GridBased']['plugin'], 'nav2_navfn_planner/NavfnPlanner')
        self.assertIs(planner['GridBased']['allow_unknown'], False)

    def test_global_static_layer_keeps_unknown_as_no_information(self):
        costmap = self.global_costmap
        self.assertEqual(costmap['plugins'][0], 'static_layer')
        self.assertEqual(costmap['static_layer']['plugin'], 'nav2_costmap_2d::StaticLayer')
        # Humble StaticLayer::interpretValue: value == unknown_cost_value -> NO_INFORMATION only when tracking
        # unknown space (FREE_SPACE otherwise); >= lethal_cost_threshold -> LETHAL; trinary -> FREE_SPACE.
        self.assertIs(costmap['track_unknown_space'], True)
        self.assertIs(costmap['trinary_costmap'], True)
        self.assertEqual(costmap['unknown_cost_value'], 255)  # OccupancyGrid -1 read as an unsigned byte
        self.assertEqual(costmap['lethal_cost_threshold'], 100)
        self.assertNotIn('use_maximum', costmap)
        self.assertNotIn('use_maximum', costmap['static_layer'])

    def test_local_costmap_has_no_static_map_layer(self):
        self.assertEqual(self.local_costmap['plugins'], ['voxel_layer', 'inflation_layer'])
        self.assertIs(self.local_costmap['rolling_window'], True)

    def test_profiles_never_touch_unknown_handling(self):
        source = launch()
        result = source['costmap_params'](self.params, 'narrow_passage')
        for key in ('track_unknown_space', 'trinary_costmap', 'unknown_cost_value', 'lethal_cost_threshold'):
            self.assertEqual(costmaps(result)['global_costmap'][key], self.global_costmap[key])
        self.assertEqual(result['planner_server'], self.params['planner_server'])

    def test_saved_and_official_thresholds_and_document(self):
        official = yaml.safe_load((ROOT / 'ros2_ws/src/slam/maps/map_apartment_20261104.yaml').read_text())
        self.assertEqual((official['free_thresh'], official['occupied_thresh'], official['negate']), (0.25, 0.65, 0))
        gateway = (SRC / 'robot_mqtt_gateway/robot_mqtt_gateway/mapping.py').read_text()
        self.assertIn("'occupied_thresh: 0.65\\nfree_thresh: 0.196\\n'", gateway)
        text = (ROOT / 'docs/navigation-tuning-t04.md').read_text()
        for needle in ('allow_unknown: false', 'track_unknown_space', 'free_thresh', '0.196', '0.25', '205',
                       'not a geofence', 'occupied_thresh', 'negate', 'origin', 'NO_INFORMATION'):
            self.assertIn(needle, text)


class ProfileTests(unittest.TestCase):
    def setUp(self):
        self.launch = launch()
        self.params, self.dwb = load()
        self.before = (PARAMS.read_bytes(), DWB.read_bytes())
        self.addCleanup(lambda: self.assertEqual((PARAMS.read_bytes(), DWB.read_bytes()), self.before))

    def select(self, costmap='', speed='', **env):
        return self.launch['select_profiles'](costmap, speed, env)

    def test_profiles_are_off_by_default(self):
        self.assertEqual(self.select(), ('default', 'default'))
        self.assertEqual(self.launch['costmap_params'](self.params, 'default'), self.params)
        self.assertEqual(self.launch['controller_params'](self.dwb, 'default'), self.dwb)

    def test_narrow_passage_profile_values(self):
        self.assertEqual(self.select('narrow_passage'), ('narrow_passage', 'default'))
        self.assertEqual(self.select(HSMIBOT_COSTMAP_PROFILE='narrow_passage'), ('narrow_passage', 'default'))
        result = self.launch['costmap_params'](self.params, 'narrow_passage')
        for name, costmap in costmaps(result).items():
            with self.subTest(costmap=name):
                self.assertEqual(costmap['inflation_layer']['inflation_radius'], 0.20)
                self.assertEqual(costmap['inflation_layer']['cost_scaling_factor'], 8.0)
                self.assertGreaterEqual(costmap['inflation_layer']['inflation_radius'], CIRCUMSCRIBED)
                self.assertEqual(costmap['footprint'], costmaps(self.params)[name]['footprint'])
        for name in ('local_costmap', 'global_costmap'):
            result[name][name]['ros__parameters']['inflation_layer'] = \
                self.params[name][name]['ros__parameters']['inflation_layer']
        self.assertEqual(result, self.params, 'nothing else changes')
        self.assertEqual(costmaps(self.params)['local_costmap']['inflation_layer']['inflation_radius'], 0.22)

    def test_speed_profile_requires_the_bridge_limit(self):
        for env in ({}, dict(HSMIBOT_MAX_LINEAR_SPEED='0.20'), dict(HSMIBOT_MAX_LINEAR_SPEED='0.299'),
                    dict(HSMIBOT_MAX_LINEAR_SPEED='0.6'), dict(HSMIBOT_MAX_LINEAR_SPEED='fast'),
                    dict(HSMIBOT_MAX_LINEAR_SPEED='nan')):
            with self.subTest(env=env), self.assertRaisesRegex(RuntimeError, 'HSMIBOT_SPEED_PROFILE_REJECTED'):
                self.select(speed='speed_0_30', **env)
        self.assertEqual(self.select(speed='speed_0_30', HSMIBOT_MAX_LINEAR_SPEED='0.30'), ('default', 'speed_0_30'))
        self.assertEqual(self.select(HSMIBOT_SPEED_PROFILE='speed_0_30', HSMIBOT_MAX_LINEAR_SPEED='0.35'),
                         ('default', 'speed_0_30'))
        # The bridge limit alone never selects the faster DWB profile.
        self.assertEqual(self.select(HSMIBOT_MAX_LINEAR_SPEED='0.30'), ('default', 'default'))
        result = self.launch['controller_params'](self.dwb, 'speed_0_30')
        follow = result['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual((follow['max_vel_x'], follow['max_speed_xy']), (0.30, 0.30))
        smoother = self.params['velocity_smoother']['ros__parameters']['max_velocity'][0]
        self.assertLessEqual(follow['max_vel_x'], smoother)
        self.assertEqual(self.dwb['controller_server']['ros__parameters']['FollowPath']['max_vel_x'], 0.2)

    def test_unknown_profiles_fail_closed(self):
        for kwargs in (dict(costmap='wide'), dict(speed='0.30'), dict(HSMIBOT_COSTMAP_PROFILE='narrow'),
                       dict(HSMIBOT_SPEED_PROFILE='fast')):
            with self.subTest(kwargs=kwargs), self.assertRaisesRegex(RuntimeError, 'PROFILE_REJECTED'):
                self.select(**kwargs)

    def test_launch_argument_wins_over_environment(self):
        self.assertEqual(self.select('default', HSMIBOT_COSTMAP_PROFILE='narrow_passage'), ('default', 'default'))


class LaunchWiringTests(unittest.TestCase):
    def invoke(self, env, **flags):
        source = launch()
        function = source['_verify_map']
        context = dict(map_yaml='', map_yaml_sha256='', map_image_sha256='', **flags)
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(function.__globals__, {
                'MAP_ROOT': ROOT / 'ros2_ws/src/slam/maps', 'NAVIGATION_ROOT': NAV,
                'MAP_CONFIG': NAV / 'config/active-map.json', 'PARAMS_FILE': PARAMS,
                'START_POSE_CONFIG': NAV / 'config/missing-start-pose.json'}), \
                mock.patch.object(source['_private_yaml'], '__defaults__', (directory,)), \
                mock.patch.dict(os.environ, env, clear=False):
            for key in ('HSMIBOT_COSTMAP_PROFILE', 'HSMIBOT_SPEED_PROFILE', 'HSMIBOT_MAX_LINEAR_SPEED'):
                if key not in env:
                    os.environ.pop(key, None)
            include = function(context)[0]
            arguments = {key: evaluate(value, {}) for key, value in dict(include.kwargs['launch_arguments']).items()}
            params = yaml.safe_load(Path(arguments['params_file']).read_text())
            controller = (yaml.safe_load(Path(arguments['controller_params_file']).read_text())
                          if arguments['controller_params_file'] else None)
        return arguments, params, controller

    def test_default_launch_keeps_the_shipped_files(self):
        arguments, params, controller = self.invoke({})
        self.assertEqual(arguments['params_file'], str(PARAMS))
        self.assertEqual(arguments['controller_params_file'], '')
        self.assertIsNone(controller)

    def test_selected_profiles_reach_private_copies(self):
        arguments, params, controller = self.invoke(
            dict(HSMIBOT_MAX_LINEAR_SPEED='0.30'), costmap_profile='narrow_passage', speed_profile='speed_0_30')
        self.assertNotEqual(arguments['params_file'], str(PARAMS))
        for costmap in costmaps(params).values():
            self.assertEqual(costmap['inflation_layer']['inflation_radius'], 0.20)
        self.assertEqual(controller['controller_server']['ros__parameters']['FollowPath']['max_vel_x'], 0.30)

    def test_unbacked_speed_profile_aborts_the_launch(self):
        with self.assertRaisesRegex(RuntimeError, 'HSMIBOT_SPEED_PROFILE_REJECTED'):
            self.invoke(dict(HSMIBOT_SPEED_PROFILE='speed_0_30', HSMIBOT_MAX_LINEAR_SPEED='0.20'))

    def test_navigation_base_uses_the_override_only_when_given(self):
        with fake_ros():
            base = runpy.run_path(str(NAV / 'launch/include/navigation_base.launch.py'))
        context = dict(use_teb='false', full_navigation='true', params_file=str(PARAMS))
        def controller(**extra):
            nodes = base['composable_nodes'](dict(context, **extra))
            return next(n for n in nodes if n.kwargs['name'] == 'controller_server').kwargs['parameters']
        self.assertTrue(controller()[0].endswith('config/nav2_controller_dwb.yaml'))
        self.assertEqual(controller(controller_params_file='/tmp/private.yaml'), ['/tmp/private.yaml'])
        with self.assertRaisesRegex(RuntimeError, 'REQUIRES_DWB'):
            controller(use_teb='true', controller_params_file='/tmp/private.yaml')


if __name__ == '__main__':
    unittest.main()
