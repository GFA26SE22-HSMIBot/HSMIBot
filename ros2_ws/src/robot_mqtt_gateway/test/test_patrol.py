"""FULL profile PATROL_ZONE: offline, no ROS runtime, Nav2, devices or sockets."""

from dataclasses import replace
from datetime import datetime, timezone
import json
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from helpers import Clock, GatewayCase, ROOT, command

sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_agent'))
sys.path.insert(0, str(ROOT / 'ros2_ws/src/driver/controller'))

from controller.navigation_gate import NavigationGate
from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.full_ros import EFFECT_CANCEL, EFFECT_REQUEST, EFFECT_RESULT, FullRos
from robot_mqtt_gateway.protocol import VALIDATOR, Rejected, canonical, validate as wait_validate

PERSON = dict(timeout_seconds=3, min_confidence=0.6, max_age_seconds=2, capture_seconds=3)


def patrol_input(count=2, **changes):
    value = dict(waypoints=[dict(x=1.0 + i, y=2.0, yaw=0.5, media_id=40 + i) for i in range(count)],
                 leg_timeout_seconds=30, max_speed=0.15, frame_id='map', sensors=['SMOKE', 'TEMPERATURE'],
                 person=dict(PERSON))
    value.update(changes)
    return value


def dwell_input(count=2, dwell=5, **changes):
    """The dwell-only form: no sensors, no person check, no reserved images."""
    value = dict(waypoints=[dict(x=1.0 + i, y=2.0, yaw=0.5) for i in range(count)],
                 leg_timeout_seconds=30, max_speed=0.15, frame_id='map', dwell_seconds=dwell)
    value.update(changes)
    return value


def stop(smoke=412, temperature=31.46, persons=0, media_id=None, status='REACHED'):
    return dict(smoke=smoke, temperature=temperature, humidity=None, air_quality_raw=None, person_count=persons,
                media_id=media_id, status=status)


def skipped_stop():
    return stop(None, None, None, None, status='SKIPPED_BLOCKED')


def environment_raw():
    return dict(action='READ_ENVIRONMENT', sensors=['SMOKE', 'TEMPERATURE'], sample_count=1, sample_interval_ms=500,
                smoke=412, temperature=31.456, air_quality_raw=230, arduino_uptime_ms=99)


def vision_raw(media_id=None):
    """The effects agent's PERSON_DETECTION output; a person comes with its BEST_SHOT upload."""
    detections = [dict(confidence=0.91, bbox=[1, 2, 3, 4])] if media_id else []
    evidence = None if media_id is None else dict(capture_mode='BEST_SHOT', face_status='USABLE_FACE', frames=9,
        media=[dict(media_id=media_id, size_bytes=51234, face_count=1, face_score=0.81234)])
    return dict(action='ANALYZE_VISION', mode='PERSON_DETECTION', person_count=len(detections), detections=detections,
                image_width=640, image_height=480, model='yolo', source_topic='/x', published_at_unix_ms=1,
                inference_ms=5, pipeline_ms=9, evidence=evidence)


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.wait = command(Clock())

    def cmd(self, value):
        return dict(self.wait, stepType='NAVIGATE', action='PATROL_ZONE', input=value)

    def test_the_largest_patrol_command_matches_the_shared_schema_and_fits_a_workflow(self):
        value = self.cmd(patrol_input(16))
        self.assertEqual(full_protocol.validate(value, 'COMMAND'), value)
        self.assertIsNone(next(VALIDATOR.iter_errors(value), None))
        workflow = dict(schemaVersion=2, type='WORKFLOW', robotId='hsmibot', missionId=2, commands=[value])
        self.assertIsNone(next(VALIDATOR.iter_errors(workflow), None))
        self.assertEqual(full_protocol.workflow_commands(workflow), [value])
        with self.assertRaises(Rejected):
            wait_validate(value)

    def test_invalid_patrol_inputs_are_rejected(self):
        point = patrol_input(1)['waypoints'][0]
        bad = (dict(waypoints=[]), dict(waypoints=patrol_input(17)['waypoints']),
               dict(waypoints=[point, dict(point, x=5.0)]),                      # one image per stop
               dict(waypoints=[dict(point, yaw=4.0)]), dict(waypoints=[dict(point, x=True)]),
               dict(waypoints=[dict(point, media_id=0)]), dict(waypoints=[dict(point, extra=1)]),
               dict(waypoints=[{k: v for k, v in point.items() if k != 'media_id'}]),
               dict(leg_timeout_seconds=121), dict(leg_timeout_seconds=1.5), dict(max_speed=0), dict(max_speed=0.21),
               dict(frame_id='odom'), dict(sensors=[]), dict(sensors=['SMOKE', 'SMOKE']),
               dict(person=dict(PERSON, timeout_seconds=31)), dict(person=dict(PERSON, capture_seconds=11)),
               dict(person=dict(PERSON, min_confidence=1.5)), dict(person=dict(PERSON, extra=1)), dict(extra=1))
        for changes in bad:
            with self.subTest(changes=changes), self.assertRaises(Rejected):
                full_protocol.validate(self.cmd(patrol_input(1, **changes)), 'COMMAND')
        with self.assertRaises(Rejected):
            full_protocol.validate(self.cmd({k: v for k, v in patrol_input().items() if k != 'person'}), 'COMMAND')

    def test_budget_covers_waypoint_legs_and_every_stop_by_default(self):
        self.assertEqual(full_protocol.patrol_effect_seconds(patrol_input()), (5, 48))
        self.assertEqual(full_protocol.patrol_seconds(patrol_input(3)), 3 * 30 + 3 * 53)
        self.assertEqual(full_protocol.patrol_seconds(patrol_input(1)), 30 + 53)  # nothing to return to

    def test_success_output_matches_the_schema_and_its_rules(self):
        good = dict(action='PATROL_ZONE', person_detected=True, stops=[stop(), stop(persons=1, media_id=41),
                                                                         stop(None, None, None, None)])
        full_protocol.patrol_output(good)
        message = full_protocol.message(self.cmd(patrol_input(3)), 'STEP_RESULT', status='SUCCEEDED', output=good,
                                        error=None)
        self.assertIsNone(next(VALIDATOR.iter_errors(message), None))
        bad = (dict(good, person_detected=False), dict(good, stops=[]), dict(good, stops=[stop()] * 17),
               dict(good, stops=[stop(persons=0, media_id=41)]), dict(good, stops=[stop(smoke=70000)]),
               dict(good, stops=[dict(stop(), extra=1)]), dict(good, extra=1), dict(good, action='MOVE_TO_POINT'))
        for value in bad:
            with self.subTest(value=value), self.assertRaises(Rejected):
                full_protocol.patrol_output(value)


class DwellProtocolTests(unittest.TestCase):
    def setUp(self):
        self.wait = command(Clock())

    def cmd(self, value):
        return dict(self.wait, stepType='NAVIGATE', action='PATROL_ZONE', input=value)

    def test_dwell_only_patrol_matches_the_schema_and_budgets_legs_plus_dwell(self):
        value = self.cmd(dwell_input(16, return_to_start=False))
        self.assertEqual(full_protocol.validate(value, 'COMMAND'), value)
        self.assertIsNone(next(VALIDATOR.iter_errors(value), None))
        self.assertEqual(full_protocol.patrol_seconds(dwell_input(3)), 3 * 30 + 3 * 5)
        self.assertEqual(full_protocol.patrol_seconds(dwell_input(3, return_to_start=True)), 4 * 30 + 3 * 5)
        self.assertEqual(full_protocol.patrol_seconds(dwell_input(2, dwell=0)), 2 * 30)

    def test_dwell_only_rejects_mixed_or_out_of_range_inputs(self):
        point = dwell_input(1)['waypoints'][0]
        bad = (dict(dwell_seconds=31), dict(dwell_seconds=-1), dict(dwell_seconds=2.5), dict(dwell_seconds=True),
               dict(sensors=['SMOKE']), dict(person=dict(PERSON)), dict(waypoints=[dict(point, media_id=40)]),
               dict(extra=1))
        for changes in bad:
            with self.subTest(changes=changes), self.assertRaises(Rejected):
                full_protocol.validate(self.cmd(dwell_input(1, **changes)), 'COMMAND')


class FullRosPatrolTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.publishers = {}
        self.node.create_publisher.side_effect = lambda _type, topic, _depth: self.publishers.setdefault(topic, Mock())
        self.callbacks = {}
        self.node.create_subscription.side_effect = lambda _type, topic, cb, _depth: self.callbacks.setdefault(topic, cb)
        self.adapter = Mock()
        # A bare Mock answers truthily; navigation admission reads this as a goal still
        # running, so every case states the real answer.
        self.adapter.has_active_goal.return_value = False
        self.adapter.move_to_point.return_value = SimpleNamespace(success=True)
        self.forbidden = set()
        self.configuration = SimpleNamespace(gate=threading.RLock(), syncing=False, world_model=object(),
                                             navigation_permitted=lambda leg: leg['x'] not in self.forbidden)
        self.ros = FullRos(self.node, SimpleNamespace, self.adapter, localization=Mock(), configuration=self.configuration)
        self.is_ready = self.effects_ok = True
        self.ros.ready = lambda: self.is_ready
        self.ros.effects_ready = lambda: self.effects_ok
        self.request = dict(workflow_id='mission-2', step_id='step-3', type='NAVIGATE', action='PATROL_ZONE',
                            params=full_protocol.patrol_parameters(patrol_input(2)))

    def sent(self, topic=EFFECT_REQUEST):
        return [json.loads(call.args[0].data) for call in self.publishers[topic].publish.call_args_list]

    def leases(self):
        return [json.loads(call.args[0].data) for call in self.publishers['/full/execution_lease'].publish.call_args_list]

    def arrive(self):
        self.ros.execution.thread.join(2)
        return self.ros.poll()

    def deliver(self, output, status='SUCCEEDED'):
        request = self.sent()[-1]
        self.callbacks[EFFECT_RESULT](SimpleNamespace(data=json.dumps(dict(
            workflow_id=request['workflow_id'], step_id=request['step_id'], status=status, output=output,
            error=None if status == 'SUCCEEDED' else 'SENSOR_TIMEOUT'))))
        return self.ros.poll()

    def visit(self, media_id=None):
        """Drive the current leg to its Endpoint and answer both stop effects."""
        self.assertIsNone(self.arrive())
        self.assertIsNone(self.deliver(environment_raw()))
        return self.deliver(vision_raw(media_id))

    def blocking_leg(self):
        release = threading.Event()
        self.adapter.move_to_point.side_effect = lambda **_: release.wait(2) and SimpleNamespace(success=True)
        self.addCleanup(release.set)
        return release

    def test_endpoints_are_patrolled_in_order_and_robot_stays_at_last_by_default(self):
        self.ros.dispatch(self.request)
        self.assertEqual(self.adapter.move_to_point.call_args.kwargs,
                         dict(x=1.0, y=2.0, yaw=0.5, timeout_seconds=30, frame_id='map', max_speed=0.15))
        self.assertIsNone(self.arrive())
        self.assertEqual(self.leases()[-1], {}, 'no motor authority while standing at an Endpoint')
        environment = self.sent()[-1]
        self.assertEqual(environment, dict(workflow_id='mission-2', step_id='step-3:stop0:READ_ENVIRONMENT',
                                           type='SENSE_AND_DETECT', action='READ_ENVIRONMENT',
                                           params=dict(sensors=['SMOKE', 'TEMPERATURE'], sample_interval_ms=500)))
        self.assertFalse(self.ros.idle())
        self.assertIsNone(self.deliver(environment_raw()))
        vision = self.sent()[-1]
        self.assertEqual(vision['step_id'], 'step-3:stop0:ANALYZE_VISION')
        self.assertEqual(vision['params'], dict(mode='PERSON_DETECTION', timeout_seconds=3, min_confidence=0.6,
                                                max_age_seconds=2, on_detect=dict(capture_mode='BEST_SHOT',
                                                duration_seconds=3, max_images=1, media_ids=[40])))
        self.assertIsNone(self.deliver(vision_raw()))
        result = self.visit(media_id=41)
        self.assertEqual([call.kwargs['x'] for call in self.adapter.move_to_point.call_args_list], [1.0, 2.0])
        self.assertEqual(result, dict(workflow_id='mission-2', step_id='step-3', status='SUCCEEDED', error=None,
                                      output=dict(action='PATROL_ZONE', person_detected=True,
                                                  stops=[dict(stop(), air_quality_raw=230),
                                                         dict(stop(persons=1, media_id=41), air_quality_raw=230)])))
        full_protocol.patrol_output(result['output'])
        self.assertEqual(len(self.sent()), 4)
        self.assertTrue(self.ros.idle())

    def test_a_single_endpoint_is_visited_once(self):
        self.ros.dispatch(dict(self.request, params=full_protocol.patrol_parameters(patrol_input(1))))
        result = self.visit()
        self.assertEqual(result['status'], 'SUCCEEDED')
        self.assertEqual(result['output']['person_detected'], False)
        self.adapter.move_to_point.assert_called_once()

    def test_a_failed_or_lost_read_loses_only_that_reading(self):
        self.ros.dispatch(self.request)
        self.arrive()
        self.assertIsNone(self.deliver(None, status='FAILED'))
        self.assertIsNone(self.ros.poll())
        self.ros.local_started -= 48  # the person check never answered within its budget
        self.assertIsNone(self.ros.poll())
        self.assertEqual(self.sent(EFFECT_CANCEL)[-1], dict(workflow_id='mission-2', step_id='step-3:stop0:ANALYZE_VISION'))
        late = dict(workflow_id='mission-2', step_id='step-3:stop0:ANALYZE_VISION', status='SUCCEEDED',
                    output=vision_raw(40), error=None)
        self.callbacks[EFFECT_RESULT](SimpleNamespace(data=json.dumps(late)))
        self.assertIsNone(self.ros.effect_result, 'a late answer is not the next read')
        result = self.visit()
        self.assertEqual(result['output']['stops'][0], stop(None, None, None, None))

    def _expire_blocked_wait(self):
        self.assertIsNotNone(self.ros.obstacle)
        self.assertIsNotNone(self.ros.obstacle.wait_until)
        self.ros.obstacle.wait_until = 0

    def _drive_blocked_attempts(self, attempts, end_pose):
        """Consume one Nav2 abort + wait/retry cycle; set end_pose before the final classify."""
        for i in range(attempts):
            if i + 1 == attempts:
                self.ros._pose = lambda end_pose=end_pose: end_pose
            outcome = self.arrive()
            if outcome is not None:
                return outcome
            if self.ros.obstacle is not None and self.ros.obstacle.wait_until is not None:
                self._expire_blocked_wait()
                outcome = self.ros.poll()
                if outcome is not None:
                    return outcome
        return None

    def test_a_failed_leg_is_skipped_after_blocked_wait_and_patrol_continues(self):
        self.ros._pose = lambda: (0.0, 0.0)
        fails = [SimpleNamespace(success=False, timed_out=False) for _ in range(1 + full_protocol.BLOCKED_MAX_RETRIES)]
        self.adapter.move_to_point.side_effect = [SimpleNamespace(success=True)] + fails + [SimpleNamespace(success=True)]
        request = dict(self.request, params=dict(self.request['params'], return_to_start=True))
        self.ros.dispatch(request)
        self.assertIsNone(self.visit())
        # Moved while blocked → PATH_BLOCKED → skip second Endpoint, then return-to-start.
        self.assertIsNone(self._drive_blocked_attempts(1 + full_protocol.BLOCKED_MAX_RETRIES, (0.5, 0.0)))
        result = self.arrive()
        self.assertEqual(result['status'], 'SUCCEEDED')
        self.assertEqual(result['error'], None)
        self.assertEqual(result['output']['stops'], [dict(stop(), air_quality_raw=230), skipped_stop()])
        full_protocol.patrol_output(result['output'])
        self.assertFalse(self.ros.faulted)
        self.assertIsNone(self.ros.patrol)

    def test_all_legs_blocked_fails_with_patrol_all_blocked(self):
        self.ros._pose = lambda: (0.0, 0.0)
        self.adapter.move_to_point.side_effect = [
            SimpleNamespace(success=False, timed_out=False)
            for _ in range(2 * (1 + full_protocol.BLOCKED_MAX_RETRIES))
        ]
        self.ros.dispatch(dict(self.request, params=full_protocol.patrol_parameters(patrol_input(2, return_to_start=False))))
        self.assertIsNone(self._drive_blocked_attempts(1 + full_protocol.BLOCKED_MAX_RETRIES, (0.4, 0.0)))
        self.ros._pose = lambda: (0.4, 0.0)
        result = self._drive_blocked_attempts(1 + full_protocol.BLOCKED_MAX_RETRIES, (0.8, 0.0))
        self.assertEqual((result['status'], result['error']), ('FAILED', full_protocol.PATROL_ALL_BLOCKED))
        self.assertFalse(self.ros.faulted)

    def test_stuck_leg_fails_patrol_and_latches(self):
        self.ros._pose = lambda: (1.0, 2.0)
        self.adapter.move_to_point.side_effect = [
            SimpleNamespace(success=True),
            *[SimpleNamespace(success=False, timed_out=False) for _ in range(1 + full_protocol.BLOCKED_MAX_RETRIES)],
        ]
        self.ros.dispatch(self.request)
        self.assertIsNone(self.visit())
        result = self._drive_blocked_attempts(1 + full_protocol.BLOCKED_MAX_RETRIES, (1.0, 2.0))
        self.assertEqual((result['status'], result['error']), ('FAILED', full_protocol.STUCK_NO_ESCAPE))
        self.assertTrue(self.ros.faulted)

    def test_admission_checks_every_leg_and_the_effects_agent(self):
        self.forbidden.add(2.0)
        with self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
            self.ros.dispatch(self.request)
        self.forbidden.clear()
        self.effects_ok = False
        with self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
            self.ros.dispatch(self.request)
        self.adapter.move_to_point.assert_not_called()
        self.assertIsNone(self.ros.patrol)

    def test_a_leg_that_is_no_longer_permitted_fails_before_moving(self):
        self.ros.dispatch(self.request)
        self.forbidden.add(2.0)
        result = self.visit()
        self.assertEqual((result['status'], result['error']), ('FAILED', 'PATROL_NAVIGATION_NOT_READY'))
        self.adapter.move_to_point.assert_called_once()
        self.assertFalse(self.ros.faulted)

    def test_backend_cancel_at_a_stop_stops_the_read_and_ignores_its_late_result(self):
        self.ros.dispatch(self.request)
        self.arrive()
        self.ros.cancel('step-3')
        self.assertEqual(self.sent(EFFECT_CANCEL)[-1], dict(workflow_id='mission-2', step_id='step-3:stop0:READ_ENVIRONMENT'))
        self.assertTrue(self.ros.idle())
        self.assertIsNone(self.deliver(environment_raw()))
        self.adapter.move_to_point.assert_called_once()

    def test_backend_cancel_while_driving_zeroes_the_lease_and_stops_nav2(self):
        release = self.blocking_leg()
        self.adapter.cancel_current_goal.return_value = SimpleNamespace(success=True)
        self.ros.dispatch(self.request)
        self.ros.cancel('step-3')
        self.assertEqual(self.leases()[-1], {})
        self.assertIsNone(self.ros.patrol)
        release.set()
        self.ros.execution.thread.join(2)
        self.assertIsNone(self.ros.poll())

    def test_the_motor_lease_is_renewed_only_while_driving_a_leg(self):
        self.adapter.has_active_goal.return_value = True
        release = self.blocking_leg()
        self.ros.dispatch(self.request)
        self.ros.renew('step-3', 5)
        self.assertEqual(self.leases()[-1]['execution'], self.ros.session + ':step-3:leg0')
        release.set()
        self.arrive()
        count = len(self.leases())
        self.ros.renew('step-3', 5)
        self.assertEqual(len(self.leases()), count, 'standing at an Endpoint')
        self.assertIsNotNone(self.ros.patrol)

    def test_every_leg_rearms_the_real_motor_gate_after_the_stop_released_it(self):
        now = [100.0]
        output = []
        gate = NavigationGate(lambda *v: output.append(v), clock=lambda: now[0])
        self.publishers['/full/execution_lease'].publish.side_effect = lambda message: gate.lease(
            json.loads(message.data))

        def drive():
            with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=now[0]):
                self.ros.renew('step-3', 5)
            output.clear()
            gate.velocity(0.1, 0.0, 0.3)
            return output

        self.adapter.has_active_goal.return_value = True
        release = self.blocking_leg()
        self.ros.dispatch(self.request)
        self.assertEqual(drive(), [(0.1, 0.0, 0.3)], 'first leg drives')
        release.set()
        self.arrive()
        self.assertIsNone(gate.execution, 'no motor authority at the stop')
        self.deliver(environment_raw())
        release = self.blocking_leg()
        self.assertIsNone(self.deliver(vision_raw()))
        now[0] += 1.0
        self.assertEqual(drive(), [(0.1, 0.0, 0.3)], 'second leg drives again')
        self.assertFalse(gate.faulted)
        release.set()

    def test_losing_readiness_while_driving_fails_the_patrol_at_once(self):
        self.blocking_leg()
        self.ros.dispatch(self.request)
        self.is_ready = False
        self.ros.renew('step-3', 5)
        self.assertEqual(self.leases()[-1], {})
        result = self.ros.poll()
        self.assertEqual((result['status'], result['error']), ('FAILED', 'PATROL_NAVIGATION_NOT_READY'))
        self.assertTrue(self.ros.faulted)
        self.assertIsNone(self.ros.poll())

    def test_nothing_else_runs_and_sync_cannot_apply_during_a_patrol(self):
        self.ros.dispatch(self.request)
        self.arrive()
        self.assertFalse(self.ros.idle())
        self.assertFalse(self.ros.local_ready('wait'))
        with self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
            self.ros.dispatch(dict(self.request, step_id='step-4', action='MOVE_TO_POINT',
                                   params=dict(x=1.0, y=1.0, yaw=0.0, timeout_seconds=5, frame_id='map', max_speed=0.1)))
        with self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
            self.ros.dispatch(dict(self.request, step_id='step-4', type='CONDITION', action='WAIT', params={}))

    def test_an_engine_failure_at_a_stop_abandons_the_read_without_a_navigation_fault(self):
        self.ros.dispatch(self.request)
        self.arrive()
        self.ros.stop('step-3', fault=True)
        self.assertEqual(self.sent(EFFECT_CANCEL)[-1]['step_id'], 'step-3:stop0:READ_ENVIRONMENT')
        self.assertFalse(self.ros.faulted)
        self.assertTrue(self.ros.idle())


class EngineTests(GatewayCase):
    def setUp(self):
        super().setUp()
        self.config = replace(self.config, profile='full_navigation')
        self.ros.faulted = False
        self.ros.stops, self.ros.leases, self.ros.result = [], [], None
        self.ros.effects_ok = True
        self.ros.stop = lambda step=None, fault=False: self.ros.stops.append((step, fault))
        self.ros.renew = lambda *args: self.ros.leases.append(args)
        self.ros.poll = lambda: self.ros.result
        self.ros.local_ready = lambda kind: kind == 'wait' or self.ros.effects_ok
        self.ros.effects_ready = lambda: self.ros.effects_ok
        self.engine = FullEngine(self.config, self.journal, self.transport, self.ros, self.authority,
                                 clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        self.seconds = full_protocol.patrol_seconds(patrol_input())
        self.cmd = command(self.clock, stepType='NAVIGATE', action='PATROL_ZONE', input=patrol_input(),
                           expiresAt=self.expires(self.seconds + 10))

    def expires(self, seconds):
        return datetime.fromtimestamp(self.clock.wall + seconds, timezone.utc).isoformat().replace('+00:00', 'Z')

    def stored(self):
        return json.loads(self.journal.get(1)['result'])

    def result(self, output, status='SUCCEEDED', error=None):
        request = self.ros.requests[-1]
        return dict(workflow_id=request['workflow_id'], step_id=request['step_id'], status=status, output=output, error=error)

    def test_patrol_needs_a_deadline_covering_every_leg_and_stop(self):
        self.assertEqual(self.seconds, 2 * 30 + 2 * 53)
        self.cmd = dict(self.cmd, expiresAt=self.expires(self.seconds))
        self.receive()
        self.engine.tick()
        self.assertEqual(self.stored()['error'], 'INSUFFICIENT_EXECUTION_DEADLINE')
        self.assertFalse(self.ros.requests)

    def test_patrol_waits_for_the_effects_agent_then_renews_the_lease_like_navigation(self):
        self.ros.effects_ok = False
        self.receive()
        self.engine.tick()
        self.assertFalse(self.ros.requests)
        self.ros.effects_ok = True
        self.engine.tick()
        request = self.ros.requests[0]
        self.assertEqual((request['type'], request['action'], request['params']), ('NAVIGATE', 'PATROL_ZONE', patrol_input()))
        self.engine.tick()
        self.assertEqual(self.ros.leases[-1][0], request['step_id'])

    def test_patrol_result_is_stored_schema_valid(self):
        self.dispatch()
        output = dict(action='PATROL_ZONE', person_detected=True, stops=[stop(persons=1, media_id=40), stop()])
        self.ros.result = self.result(output)
        self.engine.tick()
        stored = self.stored()
        self.assertEqual((stored['status'], stored['output']), ('SUCCEEDED', output))
        self.assertIsNone(next(VALIDATOR.iter_errors(stored), None))

    def test_unusable_patrol_output_fails_the_step(self):
        self.dispatch()
        self.ros.result = self.result(dict(action='PATROL_ZONE', person_detected=False, stops=[stop(media_id=40)]))
        self.engine.tick()
        self.assertEqual(self.stored()['error'], 'INVALID_EFFECT_RESULT')

    def test_patrol_timeout_fails_the_step_as_navigation(self):
        self.dispatch()
        self.clock.advance(self.seconds + 0.01)
        self.engine.tick()
        self.assertEqual(self.stored()['error'], 'NAVIGATION_EXECUTION_TIMEOUT')
        self.assertEqual(self.ros.stops[-1], (self.ros.requests[0]['step_id'], True))

    def test_effects_agent_loss_fails_the_patrol(self):
        self.dispatch()
        self.ros.effects_ok = False
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.clock.advance(1.0)
        self.engine.tick()
        self.assertEqual(self.stored()['error'], 'ROS_GRAPH_ISOLATION_LOST')

    def test_dwell_only_patrol_survives_effects_agent_loss(self):
        dwell = dwell_input()
        self.seconds = full_protocol.patrol_seconds(dwell)
        self.cmd = command(self.clock, stepType='NAVIGATE', action='PATROL_ZONE', input=dwell,
                           expiresAt=self.expires(self.seconds + 10))
        self.receive()
        self.engine.tick()
        self.assertTrue(self.ros.requests)
        self.ros.effects_ok = False
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.assertIsNone(self.journal.get(1).get('result'))



class FullRosDwellPatrolTests(unittest.TestCase):
    arrive, leases = FullRosPatrolTests.arrive, FullRosPatrolTests.leases

    def setUp(self):
        FullRosPatrolTests.setUp(self)
        self.now = [1000.0]
        clock = patch('robot_mqtt_gateway.full_ros.time.monotonic', side_effect=lambda: self.now[0])
        clock.start()
        self.addCleanup(clock.stop)
        self.request = dict(self.request, params=full_protocol.patrol_parameters(dwell_input(2)))

    def test_each_stop_is_a_plain_dwell_without_effects(self):
        self.effects_ok = False  # the effects agent is not needed at all
        self.ros.dispatch(self.request)
        self.assertIsNone(self.arrive())
        self.assertEqual(self.leases()[-1], {}, 'no motor authority while standing at an Endpoint')
        self.assertIsNone(self.ros.poll(), 'still dwelling')
        self.assertEqual(self.adapter.move_to_point.call_count, 1)
        self.now[0] += 5
        self.assertIsNone(self.ros.poll())  # dwell over: the next leg starts
        self.assertIsNone(self.arrive())
        self.now[0] += 5
        result = self.ros.poll()  # final dwell completes at the last Endpoint
        self.assertIsNone(self.ros.poll())
        self.assertEqual([call.kwargs['x'] for call in self.adapter.move_to_point.call_args_list], [1.0, 2.0])
        empty = stop(None, None, None, None)
        self.assertEqual(result, dict(workflow_id='mission-2', step_id='step-3', status='SUCCEEDED', error=None,
                                      output=dict(action='PATROL_ZONE', person_detected=False, stops=[empty, empty])))
        full_protocol.patrol_output(result['output'])
        self.assertNotIn(EFFECT_REQUEST, {k for k, v in self.publishers.items() if v.publish.called})
        self.assertTrue(self.ros.idle())

    def test_backend_cancel_while_dwelling_ends_the_patrol_without_moving_on(self):
        self.ros.dispatch(self.request)
        self.assertIsNone(self.arrive())
        self.ros.stop('step-3')
        self.assertIsNone(self.ros.patrol)
        self.now[0] += 60
        self.assertIsNone(self.ros.poll())
        self.assertEqual(self.adapter.move_to_point.call_count, 1)


if __name__ == '__main__':
    unittest.main()
