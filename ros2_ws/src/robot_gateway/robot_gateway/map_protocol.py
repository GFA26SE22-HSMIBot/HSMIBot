"""Opt-in extension; the M4 schema and negotiation are unchanged."""

import json
from pathlib import Path

from jsonschema import Draft202012Validator, FormatChecker

from robot_gateway.realtime_protocol import _tree, epoch, ProtocolError


SCHEMA = json.loads((Path(__file__).parent/'protocol/map-zone-v1.schema.json').read_text())
VALIDATOR = Draft202012Validator(SCHEMA, format_checker=FormatChecker())
TYPES = frozenset(SCHEMA['properties']['type']['enum'])
INBOUND = {'map.integration.ready', 'map.integration.ack', 'world.catalog.stage'}


def validate(message):
    _tree(message)
    if next(VALIDATOR.iter_errors(message), None) is not None:
        raise ProtocolError('INVALID_MAP_ENVELOPE')
    epoch(message['timestamp'])
    if message['expires_at'] is not None:
        epoch(message['expires_at'])
    if message['type'] == 'world.catalog.stage' and message['expires_at'] is None:
        raise ProtocolError('MAP_EXPIRY_REQUIRED')
    return message
