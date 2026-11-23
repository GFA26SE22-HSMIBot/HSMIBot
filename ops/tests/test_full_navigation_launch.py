"""Evaluate FULL Nav2 remaps without importing ROS or starting any processes."""

import os
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import yaml

from test_full_map_default import fake_ros, NAV


class FullNavigationLaunchTests(unittest.TestCase):
    def components(self, enabled):
        with fake_ros(), patch.dict(os.environ, {'need_compile': 'False'}):
            launch = runpy.run_path(str(NAV / 'launch/include/navigation_base.launch.py'))
            nodes = launch['composable_nodes'](dict(full_navigation=enabled, use_namespace='false'))
        return {node.kwargs['name']: node.kwargs for node in nodes}

    def test_full_velocity_chain_and_private_action_are_connected(self):
        nodes = self.components('true')
        for name in ('controller_server', 'behavior_server'):
            self.assertIn(('cmd_vel', '/full/cmd_vel_nav'), nodes[name]['remappings'])
        self.assertIn(('cmd_vel', '/full/cmd_vel_nav'), nodes['velocity_smoother']['remappings'])
        self.assertIn(('cmd_vel_smoothed', '/full/cmd_vel_smoothed'), nodes['velocity_smoother']['remappings'])
        self.assertEqual(nodes['collision_monitor']['package'], 'nav2_collision_monitor')
        self.assertEqual(nodes['collision_monitor']['plugin'], 'nav2_collision_monitor::CollisionMonitor')
        self.assertIn(('navigate_to_pose', '/full/navigate_to_pose'), nodes['bt_navigator']['remappings'])
        self.assertIn(('speed_limit', '/full/speed_limit'), nodes['controller_server']['remappings'])
        self.assertIn(('navigate_through_poses', '/full/disabled_navigate_through_poses'), nodes['bt_navigator']['remappings'])

    def test_hidden_action_endpoints_and_goal_pose_are_remapped(self):
        remaps = self.components('true')['bt_navigator']['remappings']
        for endpoint in ('send_goal', 'cancel_goal', 'get_result', 'feedback', 'status'):
            self.assertIn(('navigate_to_pose/_action/' + endpoint, '/full/navigate_to_pose/_action/' + endpoint), remaps)
            self.assertIn(('navigate_through_poses/_action/' + endpoint,
                           '/full/disabled_navigate_through_poses/_action/' + endpoint), remaps)
        self.assertIn(('goal_pose', '/full/disabled_goal_pose'), remaps)

    def test_default_navigation_remaps_unchanged(self):
        nodes = self.components('false')
        self.assertIn(('cmd_vel_smoothed', 'cmd_vel'), nodes['velocity_smoother']['remappings'])
        self.assertNotIn('collision_monitor', nodes)
        self.assertNotIn(('cmd_vel', '/full/cmd_vel_nav'), nodes['behavior_server']['remappings'])
        self.assertFalse(any('_action' in key or key == 'goal_pose'
                             for key, _ in nodes['bt_navigator']['remappings']))
        self.assertEqual(len(nodes['bt_navigator']['parameters']), 1)

    def test_full_tree_has_no_recovery_that_silences_the_velocity_stream(self):
        pi = [p for p in self.components('true')['bt_navigator']['parameters'] if isinstance(p, dict)]
        self.assertEqual(pi, [{'default_nav_to_pose_bt_xml':
                               '/home/ubuntu/ros2_ws/src/navigation/config/navigate_to_pose_no_wait.xml'}])
        with patch.dict(os.environ, {'HSMIBOT_ROS_ROOT': str(NAV.parents[1])}):
            overrides = [p for p in self.components('true')['bt_navigator']['parameters'] if isinstance(p, dict)]
        self.assertEqual(len(overrides), 1)
        path = Path(overrides[0]['default_nav_to_pose_bt_xml'])
        self.assertEqual(path, NAV / 'config/navigate_to_pose_no_wait.xml')
        tree = ET.parse(path).getroot()
        tags = [element.tag for element in tree.iter()]
        self.assertNotIn('Wait', tags)
        recoveries = tree.find('.//RoundRobin[@name="RecoveryActions"]')
        # Local clear only — wiping the global costmap erased LiDAR people marks mid-replan.
        self.assertEqual([child.tag for child in recoveries], ['ClearEntireCostmap', 'BackUp', 'Spin'])
        self.assertEqual(
            recoveries.find('ClearEntireCostmap').get('service_name'),
            'local_costmap/clear_entirely_local_costmap',
        )
        self.assertEqual(recoveries.find('Spin').get('spin_dist'), '0.785')
        self.assertIsNone(tree.find('.//ClearEntireCostmap[@service_name="global_costmap/clear_entirely_global_costmap"]'))
        self.assertEqual(tree.find('.//FollowPath').get('controller_id'), 'FollowPath')
        self.assertEqual(tree.find('.//ComputePathToPose').get('planner_id'), 'GridBased')
        self.assertEqual(tree.find('.//RecoveryNode[@name="NavigateRecovery"]').get('number_of_retries'), '6')
        # Every BT node used must already be loaded by bt_navigator.
        loaded = yaml.safe_load((NAV / 'config/nav2_params.yaml').read_bytes())['bt_navigator']['ros__parameters']['plugin_lib_names']
        for plugin in ('nav2_spin_action_bt_node', 'nav2_back_up_action_bt_node', 'nav2_clear_costmap_service_bt_node',
                       'nav2_recovery_node_bt_node', 'nav2_round_robin_node_bt_node', 'nav2_goal_updated_condition_bt_node'):
            self.assertIn(plugin, loaded)

    def test_no_new_odometry_ekf_or_tf_components(self):
        nodes = self.components('true')
        self.assertEqual(set(nodes), {'controller_server', 'smoother_server', 'planner_server',
            'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother',
            'collision_monitor', 'lifecycle_manager_navigation'})

    def test_humble_collision_zones_cover_all_sides_with_braking_reserve(self):
        params = yaml.safe_load((NAV / 'config/nav2_params.yaml').read_bytes())['collision_monitor']['ros__parameters']
        self.assertEqual(params['cmd_vel_in_topic'], '/full/cmd_vel_smoothed')
        self.assertEqual(params['cmd_vel_out_topic'], '/full/cmd_vel_safe')
        self.assertEqual(params['scan']['topic'], '/scan_raw')
        self.assertAlmostEqual(params['source_timeout'], 0.35)
        self.assertGreater(params['source_timeout'], 2 / 6.8)
        self.assertLess(params['source_timeout'], 3 / 6.8)
        self.assertNotIn('min_points', str(params))
        self.assertTrue(params['stop_zone']['enabled'])
        self.assertTrue(params['slowdown_zone']['enabled'])
        for name, clearance in (('stop_zone', 0.015), ('slowdown_zone', 0.33)):
            zone = params[name]
            self.assertEqual(zone['max_points'], 0)  # Humble triggers at points_inside > max_points.
            points = list(zip(zone['points'][::2], zone['points'][1::2]))
            self.assertEqual(len(points), 4)
            self.assertEqual({round(abs(x), 3) for x, _ in points}, {round(0.15 + clearance, 3)})
            self.assertEqual({round(abs(y), 3) for _, y in points}, {round(0.125 + clearance, 3)})
        self.assertEqual(params['slowdown_zone']['slowdown_ratio'], 0.4)

    def test_zone_contract_stops_and_scales_holonomic_xy_and_yaw(self):
        params = yaml.safe_load((NAV / 'config/nav2_params.yaml').read_bytes())['collision_monitor']['ros__parameters']

        def inside(zone, point):
            values = params[zone]['points']
            xs, ys = values[::2], values[1::2]
            return min(xs) < point[0] < max(xs) and min(ys) < point[1] < max(ys)

        velocity = (0.2, -0.1, 0.5)
        ratio = params['slowdown_zone']['slowdown_ratio']
        def configured_action(point):
            if params['stop_zone']['enabled'] and inside('stop_zone', point):
                return (0.0, 0.0, 0.0)
            if params['slowdown_zone']['enabled'] and inside('slowdown_zone', point):
                return tuple(round(value * ratio, 3) for value in velocity)
            return velocity

        self.assertTrue(inside('stop_zone', (0.16, 0.0)))
        self.assertEqual(configured_action((0.16, 0.0)), (0.0, 0.0, 0.0))
        self.assertFalse(inside('stop_zone', (0.20, 0.0)))
        self.assertTrue(inside('slowdown_zone', (0.30, 0.0)))
        self.assertEqual(configured_action((0.30, 0.0)), tuple(round(v * ratio, 3) for v in velocity))
        for point in ((-0.16, 0.0), (0.0, 0.135), (0.0, -0.135)):
            self.assertTrue(inside('stop_zone', point))

    def test_real_and_full_sim_bridges_have_no_smoothed_velocity_subscription(self):
        paths = [
            NAV.parent / 'driver/controller/controller/minimal_motor_bridge.py',
            NAV.parent / 'simulations/hsmibot_gazebo/hsmibot_gazebo/sim_motor_bridge.py',
        ]
        for path in paths:
            source = path.read_text()
            with self.subTest(path=path):
                self.assertIn("create_subscription(Twist, '/full/cmd_vel_safe'", source)
                self.assertNotIn("create_subscription(Twist, '/full/cmd_vel_smoothed'", source)
                self.assertIn("lookup_transform('base_footprint', scan.frame", source)
                self.assertIn("lookup_transform('odom', 'base_footprint'", source)
                self.assertTrue('scan.fresh(' in source or 'scan.unready_reason(' in source)

    def test_real_bridge_requires_the_launched_lidar_as_sole_scan_publisher(self):
        bridge = (NAV.parent / 'driver/controller/controller/minimal_motor_bridge.py').read_text()
        lidar = (NAV.parent / 'bringup/launch/hsmibot_stationary.launch.py').read_text()
        self.assertIn("('/scan_raw', 'hsmibot_sllidar', False)", bridge)
        self.assertIn('one_owner(node, topic, owner, subscriptions)', bridge)
        self.assertIn("name='hsmibot_sllidar'", lidar)
        self.assertIn("remappings=[('scan', '/scan_raw')]", lidar)

    def test_invalid_full_flag_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'INVALID_FULL_NAVIGATION_FLAG'):
            self.components('yes')
