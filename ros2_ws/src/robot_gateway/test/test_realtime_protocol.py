from copy import deepcopy
from dataclasses import replace
import json

import pytest
from jsonschema import Draft202012Validator

from robot_gateway.realtime_protocol import (
    _VALIDATOR, canonical, command_error, command_hash, envelope, loads, parse,
    ProtocolError, ros_payload, utc_timestamp, validate,
)
from realtime_helpers import command, rt_config, result


def test_machine_schema_valid():
    Draft202012Validator.check_schema(_VALIDATOR.schema)


def test_envelope_and_hash(config, tmp_path):
    cfg = rt_config(config, tmp_path)
    msg = command(cfg)
    assert parse(canonical(msg), cfg, 'session-1') == msg
    before = deepcopy(msg)
    msg['session_id'] = 'new-session'
    assert command_hash(msg) == command_hash(before)
    msg['payload']['params']['duration_seconds'] = 2
    assert command_hash(msg) != command_hash(before)


@pytest.mark.parametrize('raw', ['{', '[]', '\ud800', '{"x":1,"x":2}',
    '{"x":NaN}', '{"x":Infinity}', '[' * 50 + ']' * 50])
def test_invalid_json(config, raw):
    with pytest.raises(ProtocolError):
        validate(loads(raw))


@pytest.mark.parametrize('change', [
    {'protocol_version': 2}, {'protocol_version': True}, {'type': 'unknown'},
    {'message_id': ''}, {'message_id': '\ud800'}, {'timestamp': 'bad'},
    {'timestamp': '2026-10-16T08:00:00+07:00'}, {'expires_at': None},
    {'session_id': None}, {'extra': 'not allowed'}, {'seq': 1},
])
def test_invalid_envelope(config, tmp_path, change):
    msg = command(rt_config(config, tmp_path))
    msg.update(change)
    with pytest.raises(ProtocolError):
        validate(msg)


@pytest.mark.parametrize('field,value', [('type', None), ('params', []),
    ('workflow_id', ' trailing '), ('step_id', ''), ('params', {'x': 10**400})])
def test_invalid_request(config, tmp_path, field, value):
    msg = command(rt_config(config, tmp_path))
    msg['payload'][field] = value
    with pytest.raises(ProtocolError):
        validate(msg)


def test_direction_identity_session_and_limit(config, tmp_path):
    cfg = rt_config(config, tmp_path)
    msg = command(cfg)
    with pytest.raises(ProtocolError, match='STALE_SESSION'):
        parse(canonical(msg), cfg, 'other')
    msg['robot_id'] = 'other'
    with pytest.raises(ProtocolError, match='WRONG_IDENTITY'):
        parse(canonical(msg), cfg)
    with pytest.raises(ProtocolError):
        loads('x' * 65537)
    with pytest.raises(ProtocolError):
        loads(b'binary frame')


@pytest.mark.parametrize('kind,payload', [
    ('step.result', result()), ('step.result', result(status='FAILED', error='failure')),
    ('step.result', result(status='CANCELED')),
    ('step.result', result(workflow_id=None, step_id=None, output={}, error='bad input')),
    ('cancel.result', {'workflow_id':'run-1','step_id':'step-1','success':True,'message':'requested','data':{}}),
    ('zone.current', {'map_id':'map_classroom_2','zone_id':None,'zone_name':None,'x':1.2,'y':2.4}),
])
def test_original_ros_payload_preserved(config, kind, payload):
    assert ros_payload(kind, json.dumps(payload), config) == payload


@pytest.mark.parametrize('change', [
    {'realtime_enabled': 'true'}, {'commands_enabled': True},
    {'realtime_url': 'ws://localhost'}, {'realtime_url': 'wss://x/?token=abc'},
    {'realtime_url': 'wss://user:password@localhost'}, {'realtime_token_file': 'relative'},
    {'realtime_max_message_bytes': 65537}, {'realtime_work_queue': 257},
    {'realtime_ack_timeout': float('nan')}, {'realtime_event_attempts': 0},
])
def test_realtime_config_validation(config, change):
    with pytest.raises(ValueError):
        replace(config, **change)


def test_commands_and_realtime_off_by_default(config):
    assert not config.realtime_enabled and not config.commands_enabled
    assert not config.realtime_url and not config.realtime_token_file


def test_all_published_examples_match_machine_schema():
    from pathlib import Path
    import robot_gateway.realtime_protocol as protocol
    path=Path(protocol.__file__).parent/'protocol/realtime-v1.examples.json'
    messages=json.loads(path.read_text())['messages']
    assert {m['type'] for m in messages}==set(_VALIDATOR.schema['properties']['type']['enum'])
    for msg in messages:validate(msg)


@pytest.mark.parametrize('field', ['message_id', 'session_id', 'correlation_id', 'code'])
def test_control_identifiers_reject_trailing_newline(config, field):
    msg = envelope(config, 'error', dict(code='CONTROL_ERROR', retryable=False, ros_published=False),
                   message_id='message-1', session_id='session-1', correlation_id='command-1')
    target = msg['payload'] if field == 'code' else msg
    target[field] += '\n'
    with pytest.raises(ProtocolError):
        validate(msg)
