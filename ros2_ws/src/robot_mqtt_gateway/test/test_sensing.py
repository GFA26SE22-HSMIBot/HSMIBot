"""FULL profile WAIT and non-motion effects: offline, no ROS runtime, devices or sockets."""

from dataclasses import replace
import json
import sys
from types import SimpleNamespace
import unittest
import threading
from unittest.mock import Mock, patch

from helpers import GatewayCase, ROOT, command

sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_agent'))

from robot_agent.effects_agent import admission_error
from robot_agent.models import StepRequest
from robot_mqtt_gateway import full_protocol, full_ros
from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.full_ros import EFFECT_REQUEST, EFFECT_RESULT, EFFECTS_NODE, FullRos
from robot_mqtt_gateway.protocol import VALIDATOR, Rejected, canonical

ENVIRONMENT = dict(sensors=['SMOKE', 'TEMPERATURE'], duration_seconds=5, sample_interval_ms=500)


def raw_environment():
    return dict(action='READ_ENVIRONMENT', sensors=['SMOKE', 'TEMPERATURE'], sample_count=11, duration_seconds=5,
                sample_interval_ms=500, smoke=412, temperature=31.456, air_quality_raw=230, arduino_uptime_ms=99)


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        from helpers import Clock
        self.wait = command(Clock())

    def cmd(self, step_type, action, value):
        return dict(self.wait, stepType=step_type, action=action, input=value)

    def test_each_effect_command_matches_the_shared_schema(self):
        for value in (self.cmd('SENSE_AND_DETECT', 'READ_ENVIRONMENT', ENVIRONMENT),
                      self.cmd('SENSE_AND_DETECT', 'READ_ENVIRONMENT', dict(sensors=['AIR_QUALITY'], sample_interval_ms=100)),
                      self.cmd('SENSE_AND_DETECT', 'ANALYZE_VISION', dict(mode='FACE_RECOGNITION', timeout_seconds=30)),
                      self.cmd('SENSE_AND_DETECT', 'ANALYZE_VISION', dict(mode='PERSON_DETECTION', timeout_seconds=5,
                                                                         min_confidence=0.4, max_age_seconds=2)),
                      self.cmd('EXECUTE_ACTION', 'PLAY_AUDIO', dict(mode='TTS', content='Moving forward'))):
            with self.subTest(action=value['action']):
                self.assertEqual(full_protocol.validate(value, 'COMMAND'), value)
                self.assertIsNone(next(VALIDATOR.iter_errors(value), None))

    def test_invalid_effect_inputs_are_rejected(self):
        bad = (('SENSE_AND_DETECT', 'READ_ENVIRONMENT', dict(sensors=[], sample_interval_ms=500)),
               ('SENSE_AND_DETECT', 'READ_ENVIRONMENT', dict(sensors=['SMOKE', 'SMOKE'], sample_interval_ms=500)),
               ('SENSE_AND_DETECT', 'READ_ENVIRONMENT', dict(sensors=[{'x': 1}], sample_interval_ms=500)),
               ('SENSE_AND_DETECT', 'READ_ENVIRONMENT', dict(sensors=['SMOKE'], sample_interval_ms=99)),
               ('SENSE_AND_DETECT', 'READ_ENVIRONMENT', dict(sensors=['SMOKE'], sample_interval_ms=500, duration_seconds=61)),
               ('SENSE_AND_DETECT', 'READ_ENVIRONMENT', dict(sensors=['SMOKE'], sample_interval_ms=True)),
               ('SENSE_AND_DETECT', 'ANALYZE_VISION', dict(mode='MOTION', timeout_seconds=5, min_confidence=0.5)),
               ('SENSE_AND_DETECT', 'ANALYZE_VISION', dict(mode='PERSON_DETECTION', timeout_seconds=31)),
               ('SENSE_AND_DETECT', 'ANALYZE_VISION', dict(mode='X', timeout_seconds=5)),
               ('EXECUTE_ACTION', 'PLAY_AUDIO', dict(mode='SIREN', content='x')),
               ('EXECUTE_ACTION', 'PLAY_AUDIO', dict(mode='TTS', content='   ')),
               ('EXECUTE_ACTION', 'PLAY_AUDIO', dict(mode='TTS', content='x' * 201)),
               ('EXECUTE_ACTION', 'CAPTURE_MEDIA', dict(mode='SNAPSHOT')))
        for step_type, action, value in bad:
            with self.subTest(action=action, value=value), self.assertRaises(Rejected):
                full_protocol.validate(self.cmd(step_type, action, value), 'COMMAND')

    def test_compact_outputs_are_bounded_and_schema_valid(self):
        env = self.cmd('SENSE_AND_DETECT', 'READ_ENVIRONMENT', ENVIRONMENT)
        out = full_protocol.compact(env, raw_environment())
        self.assertEqual(out, dict(action='READ_ENVIRONMENT', sensors=['SMOKE', 'TEMPERATURE'], sample_count=11,
                                   smoke=412, temperature=31.46, humidity=None, air_quality_raw=230))
        person = self.cmd('SENSE_AND_DETECT', 'ANALYZE_VISION', dict(mode='PERSON_DETECTION', timeout_seconds=5))
        detections = [dict(confidence=0.5 + i / 1000, bbox=[0, 0, 10, 10]) for i in range(200)]
        out = full_protocol.compact(person, dict(action='ANALYZE_VISION', mode='PERSON_DETECTION',
                                                 person_count=200, detections=detections, image_width=640))
        self.assertEqual((out['detected'], out['count'], out['max_confidence']), (True, 200, 0.7))
        face = self.cmd('SENSE_AND_DETECT', 'ANALYZE_VISION', dict(mode='FACE_RECOGNITION', timeout_seconds=5))
        out = full_protocol.compact(face, dict(action='ANALYZE_VISION', mode='FACE_RECOGNITION', face_count=1,
                                               recognition_status='UNKNOWN', person_id=None, unknown_person_detected=True,
                                               max_cosine=0.2))
        self.assertEqual((out['recognition_status'], out['unknown_person'], out['max_confidence']), ('UNKNOWN', True, None))
        motion = self.cmd('SENSE_AND_DETECT', 'ANALYZE_VISION', dict(mode='MOTION', timeout_seconds=5))
        self.assertIsNone(full_protocol.compact(motion, dict(action='ANALYZE_VISION', mode='MOTION',
                                                             motion_detected=None, analysis_ready=False))['detected'])
        audio = self.cmd('EXECUTE_ACTION', 'PLAY_AUDIO', dict(mode='TTS', content='Moving forward'))
        out = full_protocol.compact(audio, dict(action='PLAY_AUDIO', mode='TTS', backend='WONDERECHO_PRESET',
                                                content='Moving forward', request_sent=True))
        self.assertEqual(out, dict(action='PLAY_AUDIO', mode='TTS', backend='WONDERECHO_PRESET'))
        for value, cmd in ((dict(action='ANALYZE_VISION', mode='MOTION', motion_detected=True), person),
                           (dict(action='ANALYZE_VISION', mode='PERSON_DETECTION', person_count=True, detections=[]), person),
                           (dict(sensors=['CO2'], sample_count=1), env), (dict(backend='SPEAKER'), audio), ([], audio)):
            with self.subTest(value=value), self.assertRaises(Rejected):
                full_protocol.compact(cmd, value)

    def test_capture_media_command_and_success_match_the_shared_schema(self):
        snapshot = self.cmd('EXECUTE_ACTION', 'CAPTURE_MEDIA', dict(mode='SNAPSHOT', media_id=41))
        video = self.cmd('EXECUTE_ACTION', 'CAPTURE_MEDIA', dict(mode='VIDEO', media_id=42, duration_seconds=15))
        for value in (snapshot, video):
            self.assertEqual(full_protocol.validate(value, 'COMMAND'), value)
            self.assertIsNone(next(VALIDATOR.iter_errors(value), None))
        self.assertEqual(full_protocol.action(snapshot).seconds(snapshot['input']), 45)
        self.assertEqual(full_protocol.action(video).seconds(video['input']), 90)
        for bad in (dict(mode='STREAM', media_id=1), dict(mode='SNAPSHOT', media_id=0), dict(mode='SNAPSHOT', media_id=True),
                    dict(mode='SNAPSHOT', media_id=1, duration_seconds=3), dict(mode='VIDEO', media_id=1),
                    dict(mode='VIDEO', media_id=1, duration_seconds=16), dict(mode='VIDEO', media_id=1, duration_seconds=2.5),
                    dict(mode='SNAPSHOT', media_id=1, storage_required=True)):
            with self.subTest(bad=bad), self.assertRaises(Rejected):
                full_protocol.validate(self.cmd('EXECUTE_ACTION', 'CAPTURE_MEDIA', bad), 'COMMAND')
        raw = dict(action='CAPTURE_MEDIA', mode='VIDEO', media_id=42, mime_type='video/webm', size_bytes=2_400_000,
                   duration_seconds=14.9333, upload_status='AVAILABLE')
        out = full_protocol.compact(video, raw)
        self.assertEqual(out, dict(raw, duration_seconds=14.93))
        message = full_protocol.message(video, 'STEP_RESULT', status='SUCCEEDED', output=out, error=None)
        self.assertIsNone(next(VALIDATOR.iter_errors(message), None))
        still = full_protocol.compact(snapshot, dict(action='CAPTURE_MEDIA', mode='SNAPSHOT', media_id=41, mime_type='image/jpeg',
                                                     size_bytes=48211, duration_seconds=None, upload_status='AVAILABLE',
                                                     file_path='/home/ubuntu/ros2_ws/media/x.jpg'))
        self.assertNotIn('file_path', still)
        self.assertIsNone(next(VALIDATOR.iter_errors(full_protocol.message(
            snapshot, 'STEP_RESULT', status='SUCCEEDED', output=still, error=None)), None))
        for wrong in (dict(raw, media_id=43), dict(raw, mode='SNAPSHOT'), dict(raw, mime_type='image/jpeg'),
                      dict(raw, upload_status='FAILED'), dict(raw, size_bytes=26214401)):
            with self.subTest(wrong=wrong), self.assertRaises(Rejected):
                full_protocol.compact(video, wrong)

    def test_success_messages_validate_against_the_schema(self):
        env = self.cmd('SENSE_AND_DETECT', 'READ_ENVIRONMENT', ENVIRONMENT)
        message = full_protocol.message(env, 'STEP_RESULT', status='SUCCEEDED',
                                        output=full_protocol.compact(env, raw_environment()), error=None)
        self.assertIsNone(next(VALIDATOR.iter_errors(message), None))
        with self.assertRaises(Rejected):
            full_protocol.message(env, 'STEP_RESULT', status='SUCCEEDED', output=raw_environment(), error=None)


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

    def result(self, output, status='SUCCEEDED', error=None):
        request = self.ros.requests[-1]
        return dict(workflow_id=request['workflow_id'], step_id=request['step_id'], status=status, output=output, error=error)

    def stored(self):
        return json.loads(self.journal.get(1)['result'])

    def test_wait_runs_on_the_full_gateway_without_a_backend_lease(self):
        self.cmd = command(self.clock)
        request = self.dispatch()
        self.assertEqual((request['type'], request['action'], request['params']), ('CONDITION', 'WAIT', {'duration_seconds': 1}))
        self.clock.advance(1.0)
        self.ros.result = self.result(dict(action='WAIT', duration_seconds=1, reason='DELAY'))
        self.engine.tick()
        self.assertEqual(self.stored()['output'], {'duration_seconds': 1})
        self.assertFalse(self.ros.leases)

    def test_environment_effect_needs_no_renewal_and_stores_a_compact_schema_valid_result(self):
        self.cmd = command(self.clock, stepType='SENSE_AND_DETECT', action='READ_ENVIRONMENT', input=ENVIRONMENT)
        request = self.dispatch()
        self.assertEqual((request['type'], request['action'], request['params']), ('SENSE_AND_DETECT', 'READ_ENVIRONMENT', ENVIRONMENT))
        self.clock.advance(3.0)  # longer than the 2 s navigation lease, with no Backend duplicate
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.ros.result = self.result(raw_environment())
        self.engine.tick()
        stored = self.stored()
        self.assertEqual(stored['output']['smoke'], 412)
        self.assertIsNone(next(VALIDATOR.iter_errors(stored), None))
        self.assertFalse(self.ros.leases)

    def test_effect_execution_timeout_and_garbage_output_fail_the_step(self):
        self.cmd = command(self.clock, stepType='SENSE_AND_DETECT', action='ANALYZE_VISION',
                           input=dict(mode='MOTION', timeout_seconds=2))
        self.dispatch()
        self.clock.advance(4.01)
        self.engine.tick()
        self.assertEqual(self.stored()['error'], 'EXECUTION_TIMEOUT')
        self.assertEqual(self.ros.stops[-1][0], self.ros.requests[-1]['step_id'])

    def test_capture_media_effect_passes_media_id_and_stores_only_the_compact_result(self):
        params = dict(mode='SNAPSHOT', media_id=41)
        self.cmd = command(self.clock, stepType='EXECUTE_ACTION', action='CAPTURE_MEDIA', input=params,
                           expiresAt=self.expires(60))
        request = self.dispatch()
        self.assertEqual((request['type'], request['action'], request['params']), ('EXECUTE_ACTION', 'CAPTURE_MEDIA', params))
        self.ros.result = self.result(dict(action='CAPTURE_MEDIA', mode='SNAPSHOT', media_id=41, mime_type='image/jpeg',
                                           size_bytes=48211, duration_seconds=None, upload_status='AVAILABLE',
                                           file_path='/tmp/x.jpg', width=640, height=480))
        self.engine.tick()
        stored = self.stored()
        self.assertEqual(stored['output'], dict(action='CAPTURE_MEDIA', mode='SNAPSHOT', media_id=41, mime_type='image/jpeg',
                                                size_bytes=48211, duration_seconds=None, upload_status='AVAILABLE'))
        self.assertIsNone(next(VALIDATOR.iter_errors(stored), None))

    def test_capture_media_needs_a_deadline_covering_capture_and_upload(self):
        self.cmd = command(self.clock, stepType='EXECUTE_ACTION', action='CAPTURE_MEDIA',
                           input=dict(mode='VIDEO', media_id=42, duration_seconds=15))  # default 30 s expiry < 90 s
        self.receive()
        self.engine.tick()
        self.assertEqual(self.stored()['error'], 'INSUFFICIENT_EXECUTION_DEADLINE')
        self.assertFalse(self.ros.requests)

    def expires(self, seconds):
        from datetime import datetime, timezone
        return datetime.fromtimestamp(self.clock.wall + seconds, timezone.utc).isoformat().replace('+00:00', 'Z')

    def test_unusable_effect_output_becomes_a_failure_not_a_crash(self):
        self.cmd = command(self.clock, stepType='EXECUTE_ACTION', action='PLAY_AUDIO', input=dict(mode='TTS', content='Hello'))
        self.dispatch()
        self.ros.result = self.result(dict(action='PLAY_AUDIO', blob='x' * 5000))
        self.engine.tick()
        self.assertEqual(self.stored()['error'], 'INVALID_EFFECT_RESULT')

    def test_effects_agent_loss_while_in_flight_fails_the_effect(self):
        self.cmd = command(self.clock, stepType='EXECUTE_ACTION', action='PLAY_AUDIO', input=dict(mode='TTS', content='Hello'))
        self.dispatch()
        self.ros.effects_ok = False
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.clock.advance(1.0)
        self.engine.tick()
        self.assertEqual(self.stored()['error'], 'ROS_GRAPH_ISOLATION_LOST')

    def test_effect_is_not_dispatched_without_an_admitted_effects_agent(self):
        self.ros.effects_ok = False
        self.cmd = command(self.clock, stepType='EXECUTE_ACTION', action='PLAY_AUDIO', input=dict(mode='TTS', content='Hello'))
        self.receive()
        self.engine.tick()
        self.assertFalse(self.ros.requests)
        self.assertEqual(self.journal.get(1)['state'], 'RECEIVED')


class FullRosEffectsTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.publishers = {}
        self.node.create_publisher.side_effect = lambda _type, topic, _depth: self.publishers.setdefault(topic, Mock())
        self.callbacks = {}
        self.node.create_subscription.side_effect = lambda _type, topic, cb, _depth: self.callbacks.setdefault(topic, cb)
        self.nodes = [('robot_mqtt_gateway_full', '/'), (EFFECTS_NODE, '/')]
        self.node.get_node_names_and_namespaces.side_effect = lambda: self.nodes
        info = lambda name: SimpleNamespace(node_name=name, node_namespace='/')
        self.pubs = {EFFECT_REQUEST: [info('robot_mqtt_gateway_full')], EFFECT_RESULT: [info(EFFECTS_NODE)]}
        self.subs = {EFFECT_REQUEST: [info(EFFECTS_NODE)], EFFECT_RESULT: [info('robot_mqtt_gateway_full')]}
        self.node.get_publishers_info_by_topic.side_effect = lambda topic: self.pubs.get(topic, [])
        self.node.get_subscriptions_info_by_topic.side_effect = lambda topic: self.subs.get(topic, [])
        self.effect_topics = [(EFFECT_RESULT, ['std_msgs/msg/String'])]
        self.node.get_publisher_names_and_types_by_node.side_effect = lambda name, ns: self.effect_topics
        self.ros = FullRos(self.node, SimpleNamespace, Mock(), localization=Mock(), configuration=SimpleNamespace(gate=threading.RLock(), syncing=False, world_model=object(), navigation_permitted=lambda _: True))
        self.request = dict(workflow_id='mission-2', step_id='step-3', type='SENSE_AND_DETECT',
                            action='READ_ENVIRONMENT', params=ENVIRONMENT)

    def deliver(self, value):
        self.callbacks[EFFECT_RESULT](SimpleNamespace(data=json.dumps(value)))

    def test_exact_effects_graph_is_admitted(self):
        self.assertTrue(self.ros.effects_ready())
        self.assertTrue(self.ros.local_ready('effect'))

    def test_extra_participants_or_effects_node_writing_other_topics_block(self):
        checks = (lambda: self.nodes.append((EFFECTS_NODE, '/')),
                  lambda: self.pubs[EFFECT_RESULT].append(SimpleNamespace(node_name='teleop', node_namespace='/')),
                  lambda: self.subs[EFFECT_REQUEST].append(SimpleNamespace(node_name='spy', node_namespace='/')),
                  lambda: self.effect_topics.append(('/cmd_vel', ['geometry_msgs/msg/Twist'])),
                  lambda: self.effect_topics.append(('/full/execution_lease', ['std_msgs/msg/String'])))
        for change in checks:
            self.setUp()
            change()
            self.assertFalse(self.ros.effects_ready())
        self.setUp()
        self.nodes.remove((EFFECTS_NODE, '/'))
        self.assertFalse(self.ros.local_ready('effect'))
        self.assertTrue(self.ros.local_ready('wait'))

    def test_effect_request_is_published_and_only_its_own_result_is_accepted(self):
        self.ros.dispatch(self.request)
        sent = json.loads(self.publishers[EFFECT_REQUEST].publish.call_args.args[0].data)
        self.assertEqual(sent, self.request)
        self.publishers['/full/execution_lease'].publish.assert_not_called()
        self.assertIsNone(self.ros.poll())
        self.deliver(dict(workflow_id='mission-2', step_id='other', status='SUCCEEDED', output={}, error=None))
        self.deliver(dict(workflow_id='other', step_id='step-3', status='SUCCEEDED', output={}, error=None))
        self.assertIsNone(self.ros.poll())
        mine = dict(workflow_id='mission-2', step_id='step-3', status='SUCCEEDED', output=raw_environment(), error=None)
        self.deliver(mine)
        self.deliver(dict(mine, status='FAILED'))
        self.assertEqual(self.ros.poll(), mine)
        self.assertIsNone(self.ros.poll())
        self.assertTrue(self.ros.local_ready('effect'))

    def test_local_wait_completes_after_one_second_without_ros_traffic(self):
        with patch.object(full_ros.time, 'monotonic', return_value=100.0):
            self.ros.dispatch(dict(self.request, type='CONDITION', action='WAIT', params={'duration_seconds': 1}))
        with patch.object(full_ros.time, 'monotonic', return_value=100.9):
            self.assertIsNone(self.ros.poll())
        with patch.object(full_ros.time, 'monotonic', return_value=101.0):
            self.assertEqual(self.ros.poll()['output'], dict(action='WAIT', duration_seconds=1, reason='DELAY'))
        self.publishers[EFFECT_REQUEST].publish.assert_not_called()

    def test_effect_failure_never_latches_navigation_and_blocks_overlap(self):
        self.ros.dispatch(self.request)
        with self.assertRaises(RuntimeError):
            self.ros.dispatch(dict(self.request, step_id='step-4'))
        self.assertFalse(self.ros.idle())
        self.ros.stop('step-3', fault=True)
        self.assertFalse(self.ros.faulted)
        self.publishers['/full/execution_lease'].publish.assert_not_called()
        self.assertTrue(self.ros.local_ready('effect'))
        self.ros.dispatch(dict(self.request, step_id='step-5'))
        self.ros.cancel('step-5')
        self.deliver(dict(workflow_id='mission-2', step_id='step-5', status='SUCCEEDED', output={}, error=None))
        self.assertIsNone(self.ros.poll())


class EffectsAgentAdmissionTests(unittest.TestCase):
    def request(self, step_type, action, **extra):
        payload = dict(workflow_id='mission-2', step_id='step-3', type=step_type, action=action, params={}, **extra)
        return payload, StepRequest.from_dict(payload)

    def test_only_the_three_non_motion_effects_are_admitted(self):
        for step_type, action in (('SENSE_AND_DETECT', 'READ_ENVIRONMENT'), ('SENSE_AND_DETECT', 'ANALYZE_VISION'),
                                  ('EXECUTE_ACTION', 'PLAY_AUDIO')):
            self.assertIsNone(admission_error(*self.request(step_type, action)))
        for step_type, action in (('NAVIGATE', 'MOVE_TO_POINT'), ('NAVIGATE', 'PATROL_ZONE'), ('EXECUTE_ACTION', 'CAPTURE_MEDIA'),
                                  ('CONDITION', 'WAIT'), ('COMMUNICATE', 'RECEIVE_COMMAND')):
            self.assertEqual(admission_error(*self.request(step_type, action)), 'EFFECT_ACTION_REJECTED')
        self.assertEqual(admission_error(*self.request('EXECUTE_ACTION', 'PLAY_AUDIO', extra=1)), 'EFFECT_PAYLOAD_FIELDS_REJECTED')

    def test_capture_media_is_admitted_only_in_its_backend_reserved_upload_form(self):
        def request(params):
            payload = dict(workflow_id='mission-2', step_id='step-3', type='EXECUTE_ACTION', action='CAPTURE_MEDIA', params=params)
            return payload, StepRequest.from_dict(payload)
        self.assertIsNone(admission_error(*request(dict(mode='SNAPSHOT', media_id=41))))
        for params in ({}, dict(mode='STREAM'), dict(mode='SNAPSHOT')):
            self.assertEqual(admission_error(*request(params)), 'EFFECT_ACTION_REJECTED')


if __name__ == '__main__':
    unittest.main()
