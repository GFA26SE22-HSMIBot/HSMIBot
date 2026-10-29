"""Backend schema compatibility and strict prose rules; pure offline validation."""

import copy
import json
import unittest

from helpers import ROOT, Clock, command
from robot_mqtt_gateway.protocol import (
    Rejected, SCHEMA, canonical, decode, instant, message, topics, validate,
)


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.cmd = command(Clock())

    def test_supplied_schema_and_packaged_snapshot_are_byte_identical(self):
        source = ROOT/'docs/contracts/mqtt-v2/mqtt-v2.schema.json'
        packaged = ROOT/'ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/schema/mqtt-v2.schema.json'
        self.assertEqual(source.read_bytes(), packaged.read_bytes())
        self.assertEqual(json.loads(source.read_text()), SCHEMA)

    def test_packaged_schema_is_the_backend_contract_file(self):
        backend = ROOT.parent/'BE-HSMIBot/docs/mqtt-v2.schema.json'
        if not backend.exists():
            self.skipTest('Backend checkout not beside this repository')
        packaged = ROOT/'ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/schema/mqtt-v2.schema.json'
        self.assertEqual(backend.read_bytes(), packaged.read_bytes())

    def test_v1_identity_and_other_profiles_rejected_by_wait_profile(self):
        v1 = {k: v for k, v in self.cmd.items() if k not in ('missionId', 'missionStepId')}
        v1.update(schemaVersion=1, workflowRunId=2, stepRunId=3)
        navigate = dict(self.cmd, stepType='NAVIGATE', action='MOVE_TO_POINT',
                        input=dict(x=1.0, y=2.0, yaw=0.0, timeout_seconds=10))
        cancel = {k: self.cmd[k] for k in ('schemaVersion', 'robotId', 'commandId', 'missionId', 'missionStepId')}
        for value, kind in ((v1, 'COMMAND'), (navigate, 'COMMAND'), (dict(cancel, type='CANCEL'), None)):
            with self.subTest(kind=kind, value=value), self.assertRaises(Rejected):
                validate(value, kind)

    def test_valid_command_and_all_four_exact_outbound_shapes(self):
        self.assertEqual(validate(decode(canonical(self.cmd)), 'COMMAND'), self.cmd)
        for kind, extra in (
            ('COMMAND_ACK', dict(status='RECEIVED')), ('RESULT_ACK', dict(status='ACCEPTED')),
            ('STEP_RESULT', dict(status='SUCCEEDED', output={'duration_seconds':1}, error=None)),
            ('STEP_RESULT', dict(status='FAILED', output=None, error='WAIT_FAILED'))):
            value = message(self.cmd, kind, **extra)
            self.assertEqual(value['commandId'], 1)
            self.assertEqual(value['type'], kind)

    def test_invalid_json_duplicate_keys_trailing_utf8_and_constants(self):
        for raw in (b'{', b'{} {}', b'[]', b'null', b'\xff', b'{"a":1,"a":2}',
                    b'{"a":NaN}', b'{"a":Infinity}', b' '*4097,
                    '{"x":"'+'a'*4096+'"}', '{"x":"\\ud800"}', '['*1001):
            with self.subTest(raw=str(raw)[:40]), self.assertRaises(Rejected):
                canonical(decode(raw))

    def test_unknown_fields_missing_fields_wrong_version_and_robot(self):
        for key, value in (('schemaVersion',1), ('schemaVersion', True), ('robotId','other'),
                           ('type','RUNNING'), ('extra',1)):
            with self.subTest(key=key), self.assertRaises(Rejected):
                validate(dict(self.cmd, **{key:value}))
        for key in self.cmd:
            value = dict(self.cmd)
            del value[key]
            with self.subTest(missing=key), self.assertRaises(Rejected):
                validate(value)

    def test_ids_are_lossless_positive_int64_without_coercion(self):
        for key in ('commandId','missionId','missionStepId'):
            self.assertEqual(validate(dict(self.cmd, **{key:9223372036854775807}))[key], 9223372036854775807)
            for value in (0,-1,9223372036854775808,True,'1',1.0,1.2,None):
                with self.subTest(key=key,value=value), self.assertRaises(Rejected):
                    validate(dict(self.cmd, **{key:value}))

    def test_wait_duration_exactly_one_integer_no_extra_input(self):
        for value in (0,-1,2,True,'1',1.0,1.5,None):
            with self.subTest(value=value), self.assertRaises(Rejected):
                validate(dict(self.cmd, input={'duration_seconds':value}))
        for value in ({}, {'duration_seconds':1,'reason':'DELAY'}):
            with self.assertRaises(Rejected):validate(dict(self.cmd,input=value))

    def test_hardware_and_other_condition_actions_rejected(self):
        for kind in ('NAVIGATE','EXECUTE_ACTION','COMMUNICATE','SENSE_AND_DETECT','NOTIFY','MOTOR'):
            with self.subTest(kind=kind), self.assertRaises(Rejected):
                validate(dict(self.cmd, stepType=kind))
        for action in ('CHECK_IF','MOVE_TO_POINT','CAPTURE_PHOTO','VOICE','WAIT '):
            with self.subTest(action=action), self.assertRaises(Rejected):
                validate(dict(self.cmd, action=action))

    def test_exact_topics_and_no_wildcards(self):
        self.assertEqual(topics('hsmibot/v2'), dict(COMMAND='hsmibot/v2/robots/hsmibot/commands',
            COMMAND_ACK='hsmibot/v2/robots/hsmibot/command-acks', STEP_RESULT='hsmibot/v2/robots/hsmibot/step-results',
            RESULT_ACK='hsmibot/v2/robots/hsmibot/result-acks'))
        for prefix in ('#','a/+','/a','a/','a//b','a b',''):
            with self.assertRaises(Rejected):topics(prefix)

    def test_topic_type_mismatch_is_invalid(self):
        with self.assertRaises(Rejected):validate(self.cmd, 'RESULT_ACK')

    def test_utc_expiry_validation_and_nanoseconds(self):
        self.assertEqual(instant('2026-10-24T00:00:00.123456789Z')-instant('2026-10-24T00:00:00Z'),
                         __import__('decimal').Decimal('0.123456789'))
        self.assertEqual(instant('2026-10-24T00:00:00Z'),instant('2026-10-24T00:00:00+00:00'))
        for value in ('2026-10-24','2026-13-01T00:00:00Z','2026-10-24T00:00:00+07:00',
                      '2026-10-24T00:00:00','yesterday','2026-10-24T25:00:00Z'):
            with self.subTest(value=value), self.assertRaises(Rejected):validate(dict(self.cmd,expiresAt=value))

    def test_failure_requires_null_output_and_nonblank_bounded_error(self):
        for error in ('', '  ', 'x'*257):
            with self.assertRaises(Rejected):message(self.cmd,'STEP_RESULT',status='FAILED',output=None,error=error)
        with self.assertRaises(Rejected):message(self.cmd,'STEP_RESULT',status='FAILED',output={},error='error')

    def test_no_extra_or_invented_ack_or_result_status(self):
        for kind,status in (('COMMAND_ACK','REJECTED'),('RESULT_ACK','RECEIVED'),('STEP_RESULT','CANCELED')):
            with self.assertRaises(Rejected):message(self.cmd,kind,status=status)
        with self.assertRaises(Rejected):message(self.cmd,'COMMAND_ACK',status='RECEIVED',reason='extra')
