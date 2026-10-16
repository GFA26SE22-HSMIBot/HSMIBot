"""PROPOSED hsmibot.gateway.v1 wire contract. No ROS implementation imports."""

from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import uuid

from jsonschema import Draft202012Validator, FormatChecker


SUBPROTOCOL = 'hsmibot.gateway.v1'
STATES = ('RECEIVED', 'PUBLISH_INTENT', 'PUBLISHED', 'RESULT_OBSERVED',
          'NOT_PUBLISHED', 'DELIVERY_UNCERTAIN', 'REJECTED')
BACKEND_TYPES = {'connection.established', 'resume.accepted', 'ack',
                 'step.dispatch', 'step.cancel', 'error'}
ALLOWLIST = {
    'NAVIGATE': {'MOVE_TO_POINT', 'PATROL_ZONE', 'PATROL_ENDPOINT_GROUP', 'DOCK'},
    'SENSE_AND_DETECT': {'READ_ENVIRONMENT', 'ANALYZE_VISION'},
    'CONDITION': {'CHECK_IF', 'WAIT'},
    'COMMUNICATE': {'RECEIVE_COMMAND'},
    'EXECUTE_ACTION': {'CAPTURE_MEDIA', 'PLAY_AUDIO'},
}
_VALIDATOR = Draft202012Validator(json.loads(
    (Path(__file__).parent / 'protocol/realtime-v1.schema.json').read_text()),
    format_checker=FormatChecker())


class ProtocolError(ValueError):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


def canonical(value):
    return json.dumps(value, sort_keys=True, ensure_ascii=True,
                      separators=(',', ':'), allow_nan=False)


def utc_timestamp(seconds=None):
    return datetime.fromtimestamp(seconds, timezone.utc).isoformat().replace('+00:00', 'Z') if seconds is not None else datetime.now(timezone.utc).isoformat().replace('+00:00', 'Z')


def epoch(value):
    try:
        result = datetime.fromisoformat(value.replace('Z', '+00:00'))
        if result.utcoffset() is None or result.utcoffset().total_seconds() != 0:
            raise ValueError('UTC required')
        return result.timestamp()
    except (ValueError, TypeError, AttributeError, OverflowError) as exc:
        raise ProtocolError('INVALID_TIMESTAMP') from exc


def _object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ProtocolError('DUPLICATE_JSON_KEY')
        result[key] = value
    return result


def _tree(value, depth=0, budget=None):
    if budget is None:
        budget = [4096]
    budget[0] -= 1
    if budget[0] < 0 or depth > 16:
        raise ProtocolError('JSON_COMPLEXITY_LIMIT')
    if isinstance(value, str):
        try:
            value.encode('utf-8')
        except UnicodeError as exc:
            raise ProtocolError('INVALID_UNICODE') from exc
    elif isinstance(value, dict):
        for key, child in value.items():
            _tree(key, depth + 1, budget)
            _tree(child, depth + 1, budget)
    elif isinstance(value, list):
        for child in value:
            _tree(child, depth + 1, budget)
    elif isinstance(value, (int, float)) and not isinstance(value, bool):
        if not -2**63 <= value <= 2**63 - 1:
            raise ProtocolError('INVALID_NUMBER')


def loads(raw, limit=65536):
    if not isinstance(raw, str) or len(raw) > limit:
        raise ProtocolError('MESSAGE_SIZE_OR_TYPE')
    try:
        if len(raw.encode('utf-8')) > limit:
            raise ProtocolError('MESSAGE_SIZE_OR_TYPE')
        data = json.loads(raw, object_pairs_hook=_object,
                          parse_constant=lambda _: (_ for _ in ()).throw(ProtocolError('INVALID_NUMBER')))
        _tree(data)
        return data
    except (UnicodeError, RecursionError, OverflowError, json.JSONDecodeError) as exc:
        raise ProtocolError('INVALID_JSON') from exc


def identifier(value):
    return isinstance(value, str) and re.fullmatch(r'[A-Za-z0-9_.:-]{1,128}', value) is not None


def validate(message):
    try:
        _tree(message)
        if next(_VALIDATOR.iter_errors(message), None) is not None:
            raise ProtocolError('INVALID_ENVELOPE')
        epoch(message['timestamp'])
        if message['expires_at'] is not None:
            epoch(message['expires_at'])
        if message['type'] in ('step.dispatch', 'step.cancel'):
            if message['session_id'] is None or message['expires_at'] is None:
                raise ProtocolError('COMMAND_SESSION_OR_EXPIRY_REQUIRED')
        return message
    except (RecursionError, OverflowError) as exc:
        raise ProtocolError('INVALID_JSON') from exc


def parse(raw, config, session_id=None):
    message = validate(loads(raw, config.realtime_max_message_bytes))
    if message['robot_id'] != config.robot_id or message['type'] not in BACKEND_TYPES:
        raise ProtocolError('WRONG_IDENTITY_OR_DIRECTION')
    if session_id is not None and message['session_id'] != session_id:
        raise ProtocolError('STALE_SESSION')
    return message


def envelope(config, kind, payload, *, session_id=None, correlation_id=None,
             stream_id=None, seq=None, message_id=None, timestamp=None, expires_at=None):
    return dict(protocol_version=1, message_id=message_id or str(uuid.uuid4()),
                type=kind, robot_id=config.robot_id, session_id=session_id,
                timestamp=timestamp or utc_timestamp(), correlation_id=correlation_id,
                stream_id=stream_id, seq=seq, expires_at=expires_at, payload=payload)


def command_hash(message):
    # Session binding changes on a duplicate received after resume. All semantic
    # fields (including original timestamp/deadline/correlation) stay immutable.
    data = {k: v for k, v in message.items() if k != 'session_id'}
    return hashlib.sha256(canonical(data).encode()).hexdigest()


def command_error(message, config, now):
    if message['type'] == 'step.dispatch':
        body = message['payload']
        if body['type'].strip().upper() == 'NOTIFY' or body['action'].strip().upper() in {'LOG_EVENT', 'PUSH_ALERT'}:
            return 'BACKEND_OWNED_ACTION'
        if body['action'] not in ALLOWLIST.get(body['type'], set()):
            return 'UNSUPPORTED_ROBOT_ACTION'
    if not config.commands_enabled:
        return 'COMMANDS_DISABLED'
    sent, expiry = epoch(message['timestamp']), epoch(message['expires_at'])
    if expiry <= now:
        return 'COMMAND_EXPIRED'
    if (sent > now + config.realtime_clock_skew or expiry <= sent
            or expiry - sent > config.realtime_command_ttl
            or now - sent > config.realtime_command_ttl + config.realtime_clock_skew):
        return 'INVALID_COMMAND_DEADLINE'
    return None


def ros_payload(kind, raw, config):
    data = loads(raw, min(config.max_event_bytes, config.realtime_max_message_bytes))
    ref = {'step.result': 'stepResult', 'cancel.result': 'cancelResult',
           'zone.current': 'zone'}[kind]
    validator = Draft202012Validator({'$ref': '#/$defs/' + ref, '$defs': _VALIDATOR.schema['$defs']})
    if next(validator.iter_errors(data), None) is not None:
        raise ProtocolError('INVALID_ROS_PAYLOAD')
    return data
