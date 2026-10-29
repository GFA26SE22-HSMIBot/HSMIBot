"""Opt-in Robot NAVIGATE proposal; canonical C8/WAIT v2 profile is separate.

Reuses the v2 envelope and ACK/failure shapes. Backend must explicitly support
the input/success shapes and renewable-command semantics before live use.
"""

import math

from robot_mqtt_gateway.protocol import (
    COMMON, Rejected, canonical, topics as wait_topics, validate as wait_validate,
)

# Only a Backend CANCEL produces this FAILED error; Backend maps it to CANCELED.
CANCELED_BY_BACKEND = 'CANCELED_BY_BACKEND'
MAX_ID = 9223372036854775807


def topics(prefix):
    value = wait_topics(prefix)
    root = value['COMMAND'].rsplit('/', 1)[0] + '/'
    value.update(CANCEL=root + 'cancels', TELEMETRY=root + 'telemetry')
    return value


def validate_cancel(value):
    # Exactly the common identity: a CANCEL can only stop, never create, an execution.
    if (not isinstance(value, dict) or set(value) != set(COMMON) | {'type'} or
            value['type'] != 'CANCEL' or value['robotId'] != 'hsmibot' or
            type(value['schemaVersion']) is not int or value['schemaVersion'] != 2):
        raise Rejected('INVALID_CANCEL')
    for key in ('commandId', 'missionId', 'missionStepId'):
        if type(value[key]) is not int or not 0 < value[key] <= MAX_ID:
            raise Rejected('JSON_INTEGER_REQUIRED')
    canonical(value)
    return value


def parameters(value):
    required = {'x', 'y', 'yaw', 'timeout_seconds'}
    if (not isinstance(value, dict) or not required <= set(value) or
            set(value) - required - {'frame_id', 'max_speed'}):
        raise Rejected('INVALID_NAVIGATION_PARAMETERS')
    for key, bound in (('x', 1000), ('y', 1000), ('yaw', math.pi)):
        number = value[key]
        if type(number) not in (int, float) or not -bound <= number <= bound:
            raise Rejected('INVALID_NAVIGATION_POSE')
    timeout = value['timeout_seconds']
    if type(timeout) is not int or not 1 <= timeout <= 120:
        raise Rejected('INVALID_NAVIGATION_TIMEOUT')
    speed = value.get('max_speed', 0.2)
    if type(speed) not in (int, float) or not 0 < speed <= 0.2:
        raise Rejected('INVALID_NAVIGATION_SPEED')
    if value.get('frame_id', 'map') != 'map':
        raise Rejected('MAP_FRAME_REQUIRED')
    canonical(value)
    return dict(value, frame_id='map', max_speed=float(speed))


def validate(value, expected_type=None):
    # Validate the entire unchanged envelope (including strict integer IDs),
    # changing only the profile-specific command and success body in a copy.
    proxy = dict(value)
    kind = value.get('type')
    if kind == 'COMMAND':
        if value.get('stepType') != 'NAVIGATE' or value.get('action') != 'MOVE_TO_POINT':
            raise Rejected('FULL_NAVIGATION_ONLY')
        parameters(value.get('input'))
        proxy.update(stepType='CONDITION', action='WAIT', input={'duration_seconds': 1})
    elif kind == 'STEP_RESULT' and value.get('status') == 'SUCCEEDED':
        if value.get('output') != {'action': 'MOVE_TO_POINT'}:
            raise Rejected('INVALID_NAVIGATION_SUCCESS')
        proxy['output'] = {'duration_seconds': 1}
    wait_validate(proxy, expected_type)
    canonical(value)
    return value


def message(command, kind, **fields):
    return validate(dict({key: command[key] for key in COMMON}, type=kind, **fields), kind)
