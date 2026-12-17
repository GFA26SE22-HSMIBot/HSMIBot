"""Multi-zone routes and zone rules on the FULL Gateway: offline, no ROS runtime, Nav2, devices or sockets."""

import json
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml

from helpers import Clock, ROOT, command

sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_agent'))

from robot_mqtt_gateway import full_protocol, full_ros
from robot_mqtt_gateway.full_ros import FullRos
from robot_mqtt_gateway.protocol import VALIDATOR, Rejected, validate as wait_validate
from robot_mqtt_gateway.speed_policy import SpeedPolicy, distance

PERSON = dict(timeout_seconds=3, min_confidence=0.6, max_age_seconds=2, capture_seconds=3)
SQUARE = [[2.0, -1.0], [4.0, -1.0], [4.0, 1.0], [2.0, 1.0]]


def zone(max_speed=0.15, polygon=SQUARE, max_angular=0.5):
    return dict(max_speed=max_speed, max_angular=max_angular, polygon=[list(p) for p in polygon])


def patrol_input(count=3, **changes):
    value = dict(waypoints=[dict(x=1.0 + i, y=2.0, yaw=0.5, media_id=40 + i) for i in range(count)],
                 leg_timeout_seconds=30, max_speed=0.2, frame_id='map', sensors=['SMOKE'], person=dict(PERSON))
    value.update(changes)
    return value


class SpeedPolicyTests(unittest.TestCase):
    def test_distance_is_zero_inside_and_euclidean_outside(self):
        square = [tuple(p) for p in SQUARE]
        self.assertEqual(distance((3.0, 0.0), square), 0.0)
        self.assertAlmostEqual(distance((1.5, 0.0), square), 0.5)
        self.assertAlmostEqual(distance((5.0, 2.0), square), 2 ** 0.5)

    def test_footprint_margin_engages_before_the_centre_enters_and_hysteresis_holds_on_exit(self):
        policy = SpeedPolicy(full_protocol.speed_zones([zone()]))
        self.assertEqual(policy.limit(0.2, (1.0, 0.0)), 0.2, 'normal outside the zone')
        self.assertEqual(policy.limit(0.2, (1.75, 0.0)), 0.15, 'footprint + tolerance (0.30 m) touches the zone')
        self.assertEqual(policy.limit(0.2, (3.0, 0.0)), 0.15, 'mid-segment inside, no waypoint involved')
        self.assertEqual(policy.limit(0.2, (4.35, 0.0)), 0.15, 'still within margin + hysteresis on the way out')
        self.assertEqual(policy.limit(0.2, (4.45, 0.0)), 0.2, 'released only once clearly outside')
        self.assertEqual(policy.limit(0.2, (4.35, 0.0)), 0.2, 're-entry needs the plain margin again')

    def test_lowest_limit_wins_and_never_raises_the_command_speed(self):
        other = [[3.0, -1.0], [6.0, -1.0], [6.0, 1.0], [3.0, 1.0]]
        policy = SpeedPolicy(full_protocol.speed_zones([zone(0.15), zone(0.1, other)]))
        self.assertEqual(policy.limit(0.2, (3.5, 0.0)), 0.1)
        self.assertEqual(SpeedPolicy(full_protocol.speed_zones([zone(0.15)])).limit(0.1, (3.0, 0.0)), 0.1)

    def test_no_pose_applies_every_zone(self):
        policy = SpeedPolicy(full_protocol.speed_zones([zone(0.15), zone(0.12, [[10, 10], [11, 10], [11, 11]])]))
        self.assertEqual(policy.limit(0.2, None), 0.12)
        self.assertEqual(policy.limit(0.2, (float('nan'), 0.0)), 0.12)

    def test_zone_angular_limit_follows_the_same_pose_rules_as_linear(self):
        policy = SpeedPolicy(full_protocol.speed_zones([zone(0.15, max_angular=0.3)]))
        self.assertEqual(policy.limits(0.2, 0.5, (1.0, 0.0)), (0.2, 0.5))
        self.assertEqual(policy.limits(0.2, 0.5, (3.0, 0.0)), (0.15, 0.3))
        self.assertEqual(policy.limits(0.2, 0.4, (3.0, 0.0)), (0.15, 0.3))


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.base = command(Clock())

    def move(self, **changes):
        value = dict(x=3.0, y=0.0, yaw=0.0, timeout_seconds=60, frame_id='map', max_speed=0.2)
        value.update(changes)
        return dict(self.base, stepType='NAVIGATE', action='MOVE_TO_POINT', input=value)

    def test_speed_zones_travel_in_move_and_patrol_commands_and_match_the_shared_schema(self):
        move = self.move(speed_zones=[zone()])
        self.assertEqual(full_protocol.validate(move, 'COMMAND'), move)
        self.assertIsNone(next(VALIDATOR.iter_errors(move), None))
        patrol = dict(self.base, stepType='NAVIGATE', action='PATROL_ZONE',
                      input=patrol_input(return_to_start=False, speed_zones=[zone()] * 8))
        self.assertEqual(full_protocol.validate(patrol, 'COMMAND'), patrol)
        self.assertIsNone(next(VALIDATOR.iter_errors(patrol), None))

    def test_invalid_speed_zones_are_rejected(self):
        bad = ([], [zone()] * 9, [zone(0)], [zone(0.26)], [zone(max_angular=0)], [zone(polygon=SQUARE[:2])],
               [zone(polygon=SQUARE * 3)], [zone(polygon=[[0, 0], [1, 1], [2, 2]])], [dict(zone(), extra=1)],
               [zone(polygon=[[0, 0], [1, 'x'], [2, 0]])], [zone(polygon=[[0, 0, 0], [1, 0, 0], [1, 1, 0]])], 'x')
        for value in bad:
            with self.subTest(value=value), self.assertRaises(Rejected):
                full_protocol.validate(self.move(speed_zones=value), 'COMMAND')

    def test_a_zone_may_rotate_slower_than_the_static_ceiling(self):
        for angular in (0.1, 0.4, 0.49, 0.5):
            with self.subTest(angular=angular):
                self.assertEqual(full_protocol.speed_zones([zone(max_angular=angular)])[0]['max_angular'], angular)

    def test_optional_command_max_angular_is_accepted_and_out_of_range_is_rejected(self):
        value = full_protocol.parameters(dict(x=3.0, y=0.0, yaw=0.0, timeout_seconds=60, max_speed=0.25, max_angular=0.3))
        self.assertEqual(value['max_angular'], 0.3)
        self.assertEqual(value['max_speed'], 0.25)
        for angular in (0, 0.51, True, '0.3', float('nan')):
            with self.subTest(angular=angular), self.assertRaises(Rejected):
                full_protocol.parameters(dict(x=3.0, y=0.0, yaw=0.0, timeout_seconds=60, max_angular=angular))

    def test_return_to_start_controls_only_the_way_back(self):
        points = patrol_input(3)['waypoints']
        self.assertEqual(full_protocol.patrol_route(patrol_input(3)), points)
        self.assertEqual(full_protocol.patrol_route(patrol_input(3, return_to_start=True)), points + points[:1])
        self.assertEqual(full_protocol.patrol_route(patrol_input(3, return_to_start=False)), points)
        self.assertEqual(full_protocol.patrol_seconds(patrol_input(3)), 3 * 30 + 3 * 53)
        for value in (1, 'false', None):
            with self.subTest(value=value), self.assertRaises(Rejected):
                full_protocol.patrol_parameters(patrol_input(return_to_start=value))

    def test_full_wait_accepts_up_to_an_hour_and_the_wait_only_profile_stays_at_one_second(self):
        for seconds in (1, 5, 3600):
            value = dict(self.base, input={'duration_seconds': seconds})
            self.assertEqual(full_protocol.validate(value, 'COMMAND'), value)
            self.assertEqual(full_protocol.action(value).seconds(value['input']), seconds + 2)
            result = full_protocol.message(value, 'STEP_RESULT', status='SUCCEEDED',
                                           output={'duration_seconds': seconds}, error=None)
            self.assertIsNone(next(VALIDATOR.iter_errors(result), None))
        for seconds in (0, 3601, 1.5, True):
            with self.subTest(seconds=seconds), self.assertRaises(Rejected):
                full_protocol.validate(dict(self.base, input={'duration_seconds': seconds}), 'COMMAND')
        with self.assertRaises(Rejected):
            wait_validate(dict(self.base, input={'duration_seconds': 2}), 'COMMAND')
        self.assertEqual(wait_validate(self.base, 'COMMAND'), self.base)

    def test_retired_zigzag_and_wall_following_patrols_never_reach_the_full_gateway(self):
        for pattern in ('ZIGZAG', 'WALL_FOLLOWING'):
            with self.subTest(pattern=pattern), self.assertRaises(Rejected):
                full_protocol.patrol_parameters(patrol_input(path_pattern=pattern))
        package = ROOT / 'ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway'
        for source in package.glob('*.py'):
            text = source.read_text().lower()
            self.assertNotIn('zigzag', text, source.name)
            self.assertNotIn('wall_following', text, source.name)

    def test_the_static_angular_ceiling_matches_the_nav2_parameters(self):
        config = ROOT / 'ros2_ws/src/navigation/config'
        dwb = yaml.safe_load((config / 'nav2_controller_dwb.yaml').read_text())
        params = yaml.safe_load((config / 'nav2_params.yaml').read_text())
        theta = dwb['controller_server']['ros__parameters']['FollowPath']['max_vel_theta']
        spin = params['behavior_server']['ros__parameters']['max_rotational_vel']
        self.assertLessEqual(max(theta, spin), full_protocol.NAV_MAX_ANGULAR_SPEED)
        self.assertEqual(full_protocol.NAV_MAX_ANGULAR_SPEED, 0.5, 'Backend restricted angular maximum')


class FullRosPolicyTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.publishers = {}
        self.node.create_publisher.side_effect = lambda _type, topic, _depth: self.publishers.setdefault(topic, Mock())
        self.node.create_subscription.side_effect = lambda *_args: None
        self.release = threading.Event()
        self.addCleanup(self.release.set)
        self.adapter = Mock()
        self.adapter.has_active_goal.return_value = True
        self.adapter.move_to_point.side_effect = lambda **_: self.release.wait(2) and SimpleNamespace(success=True)
        self.position = None
        self.localization = SimpleNamespace(pose=lambda: self.position)
        self.configuration = SimpleNamespace(gate=threading.RLock(), syncing=False, world_model=object(),
                                             navigation_permitted=lambda _params: True)
        self.ros = FullRos(self.node, SimpleNamespace, self.adapter, localization=self.localization,
                           configuration=self.configuration)
        self.ros.ready = lambda: True
        self.ros.effects_ready = lambda: True

    def move(self, **changes):
        params = full_protocol.parameters(dict(x=6.0, y=0.0, yaw=0.0, timeout_seconds=60, frame_id='map',
                                               max_speed=0.2, speed_zones=[zone()], **changes))
        return dict(workflow_id='mission-2', step_id='step-3', type='NAVIGATE', action='MOVE_TO_POINT', params=params)

    def wait_for_goal(self):
        for _ in range(200):
            if self.adapter.move_to_point.called:
                return self.adapter.move_to_point.call_args.kwargs
            threading.Event().wait(0.01)
        self.fail('no goal')

    def leases(self):
        return [json.loads(call.args[0].data) for call in self.publishers['/full/execution_lease'].publish.call_args_list]

    def test_the_goal_never_carries_zones_and_starts_at_the_limit_of_the_current_pose(self):
        self.position = (3.0, 0.0)
        self.ros.dispatch(self.move())
        goal = self.wait_for_goal()
        self.assertNotIn('speed_zones', goal)
        self.assertEqual(goal['max_speed'], 0.15)

    def test_each_lease_tick_follows_the_pose_through_the_zone(self):
        self.position = (0.0, 0.0)
        self.ros.dispatch(self.move())
        self.assertEqual(self.wait_for_goal()['max_speed'], 0.2)
        self.ros.renew('step-3', 10)
        self.adapter.set_speed_limit.assert_not_called()
        self.position = (2.5, 0.0)
        self.ros.renew('step-3', 10)
        self.adapter.set_speed_limit.assert_called_once_with(0.15)
        self.ros.renew('step-3', 10)
        self.assertEqual(self.adapter.set_speed_limit.call_count, 1, 'published only on change')
        self.position = (5.0, 0.0)
        self.ros.renew('step-3', 10)
        self.assertEqual(self.adapter.set_speed_limit.call_args.args, (0.2,))
        self.assertTrue(self.leases()[-1].get('execution'), 'motor lease kept while limits change')

    def test_losing_the_pose_falls_back_to_the_most_restrictive_limit(self):
        self.position = (0.0, 0.0)
        self.ros.dispatch(self.move())
        self.wait_for_goal()
        self.position = None
        self.ros.renew('step-3', 10)
        self.adapter.set_speed_limit.assert_called_once_with(0.15)

    def test_a_limit_that_cannot_be_published_revokes_motor_authority(self):
        self.position = (0.0, 0.0)
        self.ros.dispatch(self.move())
        self.wait_for_goal()
        self.adapter.set_speed_limit.side_effect = RuntimeError('publisher gone')
        self.position = (3.0, 0.0)
        self.ros.renew('step-3', 10)
        self.assertEqual(self.leases()[-1], {})
        self.assertIsNone(self.ros.active)

    def test_an_adapter_without_runtime_limits_refuses_zones_at_admission(self):
        del self.adapter.set_speed_limit
        with self.assertRaises(RuntimeError):
            self.ros.dispatch(self.move())
        self.adapter.move_to_point.assert_not_called()

    def test_a_plain_goal_is_unchanged(self):
        params = full_protocol.parameters(dict(x=6.0, y=0.0, yaw=0.0, timeout_seconds=60, frame_id='map', max_speed=0.1))
        self.ros.dispatch(dict(workflow_id='mission-2', step_id='step-3', type='NAVIGATE', action='MOVE_TO_POINT',
                               params=params))
        self.assertEqual(self.wait_for_goal(), params)
        self.ros.renew('step-3', 10)
        self.adapter.set_speed_limit.assert_not_called()
        self.adapter.set_angular_limit.assert_not_called()

    def test_the_goal_never_carries_max_angular_and_applies_it_on_the_adapter(self):
        params = full_protocol.parameters(dict(x=6.0, y=0.0, yaw=0.0, timeout_seconds=60, frame_id='map',
                                               max_speed=0.2, max_angular=0.3))
        self.ros.dispatch(dict(workflow_id='mission-2', step_id='step-3', type='NAVIGATE', action='MOVE_TO_POINT',
                               params=params))
        goal = self.wait_for_goal()
        self.assertNotIn('max_angular', goal)
        self.adapter.set_angular_limit.assert_called_with(0.3)

    def test_entering_a_zone_lowers_rotation_and_leaving_restores_the_command_ceiling(self):
        self.position = (0.0, 0.0)
        params = full_protocol.parameters(dict(x=6.0, y=0.0, yaw=0.0, timeout_seconds=60, frame_id='map',
                                               max_speed=0.2, max_angular=0.5,
                                               speed_zones=[zone(max_angular=0.3)]))
        self.ros.dispatch(dict(workflow_id='mission-2', step_id='step-3', type='NAVIGATE', action='MOVE_TO_POINT',
                               params=params))
        self.wait_for_goal()
        self.position = (2.5, 0.0)
        self.ros.renew('step-3', 10)
        self.adapter.set_angular_limit.assert_called_with(0.3)
        self.position = (5.0, 0.0)
        self.ros.renew('step-3', 10)
        self.assertEqual(self.adapter.set_angular_limit.call_args.args, (0.5,))

    def test_an_adapter_without_angular_limits_refuses_a_slow_rotation_command(self):
        del self.adapter.set_angular_limit
        params = full_protocol.parameters(dict(x=6.0, y=0.0, yaw=0.0, timeout_seconds=60, frame_id='map',
                                               max_speed=0.2, max_angular=0.3))
        with self.assertRaises(RuntimeError):
            self.ros.dispatch(dict(workflow_id='mission-2', step_id='step-3', type='NAVIGATE', action='MOVE_TO_POINT',
                                   params=params))
        self.adapter.move_to_point.assert_not_called()

    def test_consecutive_patrols_do_not_revisit_the_first_endpoint(self):
        self.adapter.move_to_point.side_effect = None
        self.adapter.move_to_point.return_value = SimpleNamespace(success=True)
        self.adapter.has_active_goal.return_value = False
        request = dict(workflow_id='mission-2', step_id='step-4', type='NAVIGATE', action='PATROL_ZONE',
                       params=full_protocol.patrol_parameters(patrol_input(2, return_to_start=False)))
        self.ros.dispatch(request)
        result = None
        for _ in range(20):
            if self.ros.execution.thread is not None:
                self.ros.execution.thread.join(2)
            result = self.ros.poll()
            local = self.ros.local
            if local is not None:
                self.ros.effect_result = dict(workflow_id=local['workflow_id'], step_id=local['step_id'],
                                              status='FAILED', output={}, error='SENSOR_TIMEOUT')
                result = self.ros.poll()
            if result is not None:
                break
        self.assertEqual(result['status'], 'SUCCEEDED')
        self.assertEqual([call.kwargs['x'] for call in self.adapter.move_to_point.call_args_list], [1.0, 2.0])
        self.assertEqual(len(result['output']['stops']), 2)

    def test_wait_runs_for_its_own_duration(self):
        now = [100.0]
        with patch.object(full_ros.time, 'monotonic', lambda: now[0]):
            self.ros.dispatch(dict(workflow_id='mission-2', step_id='step-5', type='CONDITION', action='WAIT',
                                   params={'duration_seconds': 3}))
            now[0] = 102.9
            self.assertIsNone(self.ros.poll())
            now[0] = 103.0
            result = self.ros.poll()
        self.assertEqual(result['output'], dict(action='WAIT', duration_seconds=3, reason='DELAY'))
        self.adapter.move_to_point.assert_not_called()


if __name__ == '__main__':
    unittest.main()
