"""Evaluate FULL Nav2 remaps without importing ROS or starting any processes."""

import os
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch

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
        self.assertNotIn(('cmd_vel', '/full/cmd_vel_nav'), nodes['behavior_server']['remappings'])
        self.assertFalse(any('_action' in key or key == 'goal_pose'
                             for key, _ in nodes['bt_navigator']['remappings']))

    def test_no_new_odometry_ekf_or_tf_components(self):
        nodes = self.components('true')
        self.assertEqual(set(nodes), {'controller_server', 'smoother_server', 'planner_server',
            'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother',
            'lifecycle_manager_navigation'})

    def test_invalid_full_flag_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'INVALID_FULL_NAVIGATION_FLAG'):
            self.components('yes')
