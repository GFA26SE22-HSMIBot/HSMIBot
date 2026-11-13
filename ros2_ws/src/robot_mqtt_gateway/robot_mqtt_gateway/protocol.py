"""Unchanged Backend schema plus its stricter lexical/UTC prose rules."""

import hashlib
import json
from datetime import datetime, timezone
from decimal import Decimal
from pathlib import Path
import re

from jsonschema import Draft202012Validator

MAX_BYTES = 4096
COMMON = ('schemaVersion', 'robotId', 'commandId', 'missionId', 'missionStepId')
UTC_INSTANT = re.compile(r'(\d{4}-\d{2}-\d{2}[Tt]\d{2}:\d{2}:\d{2})(\.\d+)?(?:[Zz]|\+00:00)\Z')
SCHEMA = json.loads((Path(__file__).parent / 'schema/mqtt-v2.schema.json').read_text())
Draft202012Validator.check_schema(SCHEMA)
VALIDATOR = Draft202012Validator(SCHEMA)


class Rejected(Exception):
    """Only constant diagnostic codes are exposed to operational logs."""


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise Rejected('DUPLICATE_JSON_KEY')
        result[key] = value
    return result


def invalid_constant(_value):
    raise Rejected('NONFINITE_JSON')


def decode(raw, limit=MAX_BYTES):
    try:
        if isinstance(raw, str):
            raw = raw.encode('utf-8')
        if not isinstance(raw, bytes) or len(raw) > limit:
            raise Rejected('PAYLOAD_LIMIT')
        value = json.loads(raw.decode('utf-8'), object_pairs_hook=unique_object,
                           parse_constant=invalid_constant)
        if not isinstance(value, dict):
            raise Rejected('JSON_OBJECT_REQUIRED')
        return value
    except (ValueError, UnicodeError, RecursionError):
        raise Rejected('INVALID_JSON') from None


def canonical(value):
    try:
        raw = json.dumps(value, sort_keys=True, separators=(',', ':'),
                         ensure_ascii=False, allow_nan=False).encode('utf-8')
        if len(raw) > MAX_BYTES:
            raise Rejected('PAYLOAD_LIMIT')
        return raw.decode('utf-8')
    except (ValueError, UnicodeError, TypeError):
        raise Rejected('INVALID_JSON') from None


def instant(value):
    if not isinstance(value, str) or not (match := UTC_INSTANT.fullmatch(value)):
        raise Rejected('UTC_EXPIRY_REQUIRED')
    try:
        dt = datetime.strptime(match[1].upper(), '%Y-%m-%dT%H:%M:%S').replace(tzinfo=timezone.utc)
        # Preserve RFC3339 fractional seconds, including Java nanoseconds.
        return Decimal(int(dt.timestamp())) + Decimal(match[2] or '0')
    except (ValueError, OverflowError):
        raise Rejected('INVALID_EXPIRY') from None


def validate(value, expected_type=None, max_wait_seconds=1):
    """The schema allows longer WAITs; this frozen WAIT-only profile keeps max_wait_seconds=1."""
    try:
        if next(VALIDATOR.iter_errors(value), None) is not None:
            raise Rejected('SCHEMA_REJECTED')
        for key in ('schemaVersion', 'commandId', 'missionId', 'missionStepId'):
            if type(value[key]) is not int:
                raise Rejected('JSON_INTEGER_REQUIRED')
        if expected_type is not None and value['type'] != expected_type:
            raise Rejected('TOPIC_TYPE_MISMATCH')
        # The shared v2 schema also covers navigation, CANCEL and TELEMETRY; this profile is WAIT only.
        if value['type'] in ('CANCEL', 'TELEMETRY') or (value['type'] == 'COMMAND' and value['action'] != 'WAIT'):
            raise Rejected('WAIT_PROFILE_ONLY')
        if value['type'] == 'COMMAND':
            if type(value['input']['duration_seconds']) is not int:
                raise Rejected('JSON_INTEGER_REQUIRED')
            if value['input']['duration_seconds'] > max_wait_seconds:
                raise Rejected('WAIT_DURATION_UNSUPPORTED')
            instant(value['expiresAt'])
        if value['type'] == 'STEP_RESULT' and value['status'] == 'SUCCEEDED':
            if type(value['output']['duration_seconds']) is not int:
                raise Rejected('JSON_INTEGER_REQUIRED')
            if value['output']['duration_seconds'] > max_wait_seconds:
                raise Rejected('WAIT_DURATION_UNSUPPORTED')
        canonical(value)
        return value
    except (KeyError, TypeError, RecursionError):
        raise Rejected('SCHEMA_REJECTED') from None


def message(command, kind, **fields):
    return validate(dict({key: command[key] for key in COMMON}, type=kind, **fields), kind)


def fingerprint(command):
    return hashlib.sha256(canonical(command).encode()).hexdigest()


def topics(prefix):
    if (not isinstance(prefix, str) or len(prefix) > 200 or
            not re.fullmatch(r'[A-Za-z0-9_-]+(?:/[A-Za-z0-9_-]+)*', prefix)):
        raise Rejected('INVALID_TOPIC_PREFIX')
    root = prefix + '/robots/hsmibot/'
    return {kind: root + suffix for kind, suffix in (
        ('COMMAND', 'commands'), ('COMMAND_ACK', 'command-acks'),
        ('STEP_RESULT', 'step-results'), ('RESULT_ACK', 'result-acks'))}
