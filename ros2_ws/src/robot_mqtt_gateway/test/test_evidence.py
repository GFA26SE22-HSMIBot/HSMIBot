"""PERSON_DETECTION on_detect over MQTT v2: admission, deadline, compact evidence, effect cancel; offline."""

from dataclasses import replace
import json
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from helpers import GatewayCase, ROOT, command

sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_agent'))

from robot_agent.effects_agent import cancelled_step
from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.full_ros import EFFECT_CANCEL, EFFECT_REQUEST, EFFECT_RESULT, EFFECTS_NODE, FullRos
from robot_mqtt_gateway.protocol import VALIDATOR, Rejected

ON_DETECT = dict(capture_mode='BEST_SHOT', duration_seconds=4, max_images=3, media_ids=[71, 72, 73])
DETECT = dict(mode='PERSON_DETECTION', timeout_seconds=15, min_confidence=0.5, on_detect=ON_DETECT)
EVIDENCE = dict(capture_mode='BEST_SHOT', face_status='USABLE_FACE', frames=12,
                media=[dict(media_id=72, size_bytes=51234, face_count=1, face_score=0.8612),
                       dict(media_id=71, size_bytes=49876, face_count=1, face_score=0.4)])


def raw_person(count, evidence):
    detections = [dict(class_id=0, **{'class': 'person'}, confidence=0.88, bbox=[1, 2, 30, 90])] * count
    return dict(action='ANALYZE_VISION', mode='PERSON_DETECTION', person_count=count, detections=detections,
                image_width=640, image_height=480, model='yolo26n_ncnn', evidence=evidence)


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        from helpers import Clock
        self.wait = command(Clock())

    def cmd(self, value):
        return dict(self.wait, stepType='SENSE_AND_DETECT', action='ANALYZE_VISION', input=value)

    def test_on_detect_command_matches_the_shared_schema_and_budget(self):
        value = self.cmd(DETECT)
        self.assertEqual(full_protocol.validate(value, 'COMMAND'), value)
        self.assertIsNone(next(VALIDATOR.iter_errors(value), None))
        self.assertEqual(full_protocol.action(value).seconds(value['input']), 15 + 2 + 4 + 40)
        plain = self.cmd(dict(mode='PERSON_DETECTION', timeout_seconds=15))
        self.assertEqual(full_protocol.action(plain).seconds(plain['input']), 17)

    def test_invalid_on_detect_is_rejected_before_dispatch(self):
        bad = (dict(DETECT, mode='FACE_DETECTION', min_confidence=0.5), dict(DETECT, mode='MOTION', min_confidence=None),
               dict(DETECT, on_detect=dict(ON_DETECT, capture_mode='BURST')),
               dict(DETECT, on_detect=dict(ON_DETECT, duration_seconds=11)),
               dict(DETECT, on_detect=dict(ON_DETECT, max_images=4, media_ids=[1, 2, 3, 4])),
               dict(DETECT, on_detect=dict(ON_DETECT, media_ids=[71, 72])),
               dict(DETECT, on_detect=dict(ON_DETECT, media_ids=[71, 71, 72])),
               dict(DETECT, on_detect=dict(ON_DETECT, media_ids=[71, 72, 0])),
               dict(DETECT, on_detect=dict(ON_DETECT, upload=True)), dict(DETECT, on_detect=None))
        for value in bad:
            value = {k: v for k, v in value.items() if v is not None or k == 'on_detect'}
            with self.subTest(value=value), self.assertRaises(Rejected):
                full_protocol.validate(self.cmd(value), 'COMMAND')

    def test_compact_evidence_references_only_reserved_media_and_validates(self):
        cmd = self.cmd(DETECT)
        out = full_protocol.compact(cmd, raw_person(2, EVIDENCE))
        self.assertEqual(out['evidence']['media'][0], dict(media_id=72, size_bytes=51234, face_count=1, face_score=0.86))
        self.assertEqual((out['detected'], out['count'], out['recognition_status']), (True, 2, None))
        message = full_protocol.message(cmd, 'STEP_RESULT', status='SUCCEEDED', output=out, error=None)
        self.assertIsNone(next(VALIDATOR.iter_errors(message), None))
        nobody = full_protocol.compact(cmd, raw_person(0, None))
        self.assertEqual((nobody['detected'], nobody['evidence']), (False, None))
        self.assertIsNone(next(VALIDATOR.iter_errors(full_protocol.message(
            cmd, 'STEP_RESULT', status='SUCCEEDED', output=nobody, error=None)), None))
        foreign = dict(EVIDENCE, media=[dict(EVIDENCE['media'][0], media_id=99)])
        too_many = dict(EVIDENCE, media=EVIDENCE['media'] * 2)
        for raw in (raw_person(1, foreign), raw_person(1, too_many), raw_person(1, None),
                    raw_person(0, EVIDENCE), raw_person(1, dict(EVIDENCE, face_status='KNOWN')),
                    raw_person(1, dict(EVIDENCE, media=[])), raw_person(1, dict(EVIDENCE, capture_mode='BURST'))):
            with self.subTest(raw=raw['evidence']), self.assertRaises(Rejected):
                full_protocol.compact(cmd, raw)

    def test_command_without_on_detect_never_carries_evidence(self):
        plain = self.cmd(dict(mode='PERSON_DETECTION', timeout_seconds=5))
        out = full_protocol.compact(plain, raw_person(1, EVIDENCE))
        self.assertNotIn('evidence', out)

    def test_effect_cancel_message_is_parsed_strictly(self):
        self.assertEqual(cancelled_step('{"workflow_id":"m","step_id":"s-1"}'), 's-1')
        for raw in ('', 'null', '[]', '{"step_id":7}', '{"step_id":""}', None):
            self.assertIsNone(cancelled_step(raw))


class FullRosCancelTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.publishers = {}
        self.node.create_publisher.side_effect = lambda _type, topic, _depth: self.publishers.setdefault(topic, Mock())
        self.callbacks = {}
        self.node.create_subscription.side_effect = lambda _type, topic, cb, _depth: self.callbacks.setdefault(topic, cb)
        self.node.get_node_names_and_namespaces.side_effect = lambda: [('robot_mqtt_gateway_full', '/'),
                                                                       (EFFECTS_NODE, '/')]
        info = lambda name: SimpleNamespace(node_name=name, node_namespace='/')
        pubs = {EFFECT_REQUEST: [info('robot_mqtt_gateway_full')], EFFECT_RESULT: [info(EFFECTS_NODE)]}
        subs = {EFFECT_REQUEST: [info(EFFECTS_NODE)], EFFECT_RESULT: [info('robot_mqtt_gateway_full')]}
        self.node.get_publishers_info_by_topic.side_effect = lambda topic: pubs.get(topic, [])
        self.node.get_subscriptions_info_by_topic.side_effect = lambda topic: subs.get(topic, [])
        self.node.get_publisher_names_and_types_by_node.side_effect = lambda name, ns: [
            (EFFECT_RESULT, ['std_msgs/msg/String'])]
        configuration = SimpleNamespace(gate=threading.RLock(), syncing=False, world_model=object(),
                                        navigation_permitted=lambda _: True)
        self.ros = FullRos(self.node, SimpleNamespace, Mock(), localization=Mock(), configuration=configuration)
        self.request = dict(workflow_id='mission-2', step_id='step-3', type='SENSE_AND_DETECT',
                            action='ANALYZE_VISION', params=DETECT)

    def sent(self):
        return [json.loads(call.args[0].data) for call in self.publishers[EFFECT_CANCEL].publish.call_args_list]

    def test_backend_cancel_asks_the_effects_agent_to_stop_the_capture(self):
        self.ros.dispatch(self.request)
        self.ros.cancel('step-3')
        self.assertEqual(self.sent(), [dict(workflow_id='mission-2', step_id='step-3')])
        self.callbacks[EFFECT_RESULT](SimpleNamespace(data=json.dumps(dict(
            workflow_id='mission-2', step_id='step-3', status='SUCCEEDED', output={}, error=None))))
        self.assertIsNone(self.ros.poll(), 'a late result after cancel stays unowned')

    def test_execution_timeout_stop_also_cancels_but_wait_and_completion_do_not(self):
        self.ros.dispatch(self.request)
        self.ros.stop('step-3', fault=True)
        self.assertEqual(len(self.sent()), 1)
        self.ros.dispatch(dict(self.request, step_id='step-4'))
        self.callbacks[EFFECT_RESULT](SimpleNamespace(data=json.dumps(dict(
            workflow_id='mission-2', step_id='step-4', status='SUCCEEDED', output={}, error=None))))
        self.assertIsNotNone(self.ros.poll())
        self.ros.stop('step-4', fault=True)
        self.ros.dispatch(dict(self.request, step_id='wait', type='CONDITION', action='WAIT',
                               params={'duration_seconds': 1}))
        self.ros.cancel('wait')
        self.assertEqual(len(self.sent()), 1)


class EngineTests(GatewayCase):
    def setUp(self):
        super().setUp()
        self.config = replace(self.config, profile='full_navigation')
        self.ros.faulted = False
        self.ros.stops, self.ros.result, self.ros.cancels = [], None, []
        self.ros.stop = lambda step=None, fault=False: self.ros.stops.append((step, fault))
        self.ros.cancel = lambda step: self.ros.cancels.append(step)
        self.ros.renew = lambda *args: None
        self.ros.poll = lambda: self.ros.result
        self.ros.local_ready = lambda kind: True
        self.ros.effects_ready = lambda: True
        self.engine = FullEngine(self.config, self.journal, self.transport, self.ros, self.authority,
                                 clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        self.topics = full_protocol.topics(self.config.topic_prefix)

    def expires(self, seconds):
        from datetime import datetime, timezone
        return datetime.fromtimestamp(self.clock.wall + seconds, timezone.utc).isoformat().replace('+00:00', 'Z')

    def test_capture_result_is_stored_once_and_a_duplicate_command_is_not_redispatched(self):
        self.cmd = command(self.clock, stepType='SENSE_AND_DETECT', action='ANALYZE_VISION', input=DETECT,
                           expiresAt=self.expires(90))
        request = self.dispatch()
        self.assertEqual(request['params'], DETECT)
        self.ros.result = dict(workflow_id=request['workflow_id'], step_id=request['step_id'], status='SUCCEEDED',
                               output=raw_person(1, EVIDENCE), error=None)
        self.engine.tick()
        self.ros.result = None
        stored = json.loads(self.journal.get(1)['result'])
        self.assertEqual(stored['output']['evidence']['media'][1]['media_id'], 71)
        self.assertIsNone(next(VALIDATOR.iter_errors(stored), None))
        self.receive()  # MQTT redelivery of the same commandId
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)
        self.assertEqual(json.loads(self.journal.get(1)['result']), stored)

    def test_default_expiry_cannot_cover_capture_and_upload(self):
        self.cmd = command(self.clock, stepType='SENSE_AND_DETECT', action='ANALYZE_VISION', input=DETECT)
        self.receive()
        self.engine.tick()
        self.assertEqual(json.loads(self.journal.get(1)['result'])['error'], 'INSUFFICIENT_EXECUTION_DEADLINE')
        self.assertFalse(self.ros.requests)

    def test_backend_cancel_fails_the_capture_step_as_canceled(self):
        self.cmd = command(self.clock, stepType='SENSE_AND_DETECT', action='ANALYZE_VISION', input=DETECT,
                           expiresAt=self.expires(90))
        request = self.dispatch()
        cancel = {k: self.cmd[k] for k in ('schemaVersion', 'robotId', 'commandId', 'missionId', 'missionStepId')}
        self.receive(dict(cancel, type='CANCEL'), kind='CANCEL')
        self.assertEqual(self.ros.cancels, [request['step_id']])
        self.assertEqual(json.loads(self.journal.get(1)['result'])['error'], full_protocol.CANCELED_BY_BACKEND)


if __name__ == '__main__':
    unittest.main()
