"""FULL Gateway profile: WAIT, MOVE_TO_POINT and the non-motion effects over the v2 envelope.

Every command keeps the strict v2 envelope (validated through the WAIT profile on a proxy copy);
only the action-specific input and success output are checked here, mirroring docs/mqtt-v2.schema.json.
"""

from collections import namedtuple
from datetime import datetime, timezone
from decimal import Decimal
import math
import os
import re

from robot_mqtt_gateway.protocol import (
    COMMON, Rejected, canonical, instant, topics as wait_topics, validate as wait_validate,
)

# Only a Backend CANCEL produces this FAILED error; Backend maps it to CANCELED.
CANCELED_BY_BACKEND = 'CANCELED_BY_BACKEND'
# Obstacle policy (MVP): temporary block wait/retry, then semantic failures distinct from generic Nav2 abort.
PATH_BLOCKED = 'PATH_BLOCKED'
PATROL_ALL_BLOCKED = 'PATROL_ALL_BLOCKED'
STUCK_NO_ESCAPE = 'STUCK_NO_ESCAPE'
BLOCKED_WAIT_SECONDS = 15
BLOCKED_MAX_RETRIES = 2
# After wait+retry, displacement below this (m) from the attempt's start pose is treated as stuck.
STUCK_DISPLACEMENT_M = 0.15
STOP_REACHED = 'REACHED'
STOP_SKIPPED_BLOCKED = 'SKIPPED_BLOCKED'
# Teleop velocity ceilings. The linear one is operational and opt-in (HSMIBOT_MAX_LINEAR_SPEED);
# the angular one is fixed, so a turn never depends on the linear profile in force.
TELEOP_LINEAR_CEILING = 0.5
TELEOP_LINEAR_FLOOR = 0.05
TELEOP_DEFAULT_LINEAR_SPEED = 0.20
TELEOP_MAX_ANGULAR_SPEED = 0.8
MAX_ID = 9223372036854775807
SENSORS = ('SMOKE', 'TEMPERATURE', 'HUMIDITY', 'AIR_QUALITY')
VISION_MODES = ('PERSON_DETECTION', 'FACE_DETECTION', 'FACE_RECOGNITION', 'MOTION')
CONFIDENCE_MODES = ('PERSON_DETECTION', 'FACE_DETECTION')
RECOGNITION = ('KNOWN', 'UNKNOWN', 'UNVERIFIED')
AUDIO_BACKENDS = ('WONDERECHO_PRESET', 'ESPEAK_NG_ALSA')
# One WORKFLOW message carries the Robot steps of a Mission (up to the next Backend CHECK_IF).
WORKFLOW_MAX_COMMANDS = 32
WORKFLOW_MAX_BYTES = 32768


def topics(prefix):
    value = wait_topics(prefix)
    root = value['COMMAND'].rsplit('/', 1)[0] + '/'
    value.update(CANCEL=root + 'cancels', TELEMETRY=root + 'telemetry', TELEOP=root + 'teleop',
                 TELEOP_ACK=root + 'teleop-acks', CONFIG_SYNC=root + 'config-sync/requests',
                 OPERATION=root + 'operations', OPERATION_ACK=root + 'operation-acks')
    return value


# docs/contracts/navigation-ops-v1.md section 2: one short-lived, non-motion localization operation.
LOCALIZATION_OPERATIONS = ('SET_INITIAL_POSE', 'CONFIRM_LOCALIZATION', 'AUTO_LOCALIZE')
# docs/contracts/mapping-studio-v1.md section 2: host requests to the Mode Manager; never motion.
MAPPING_OPERATIONS = ('START_MAPPING', 'STOP_MAPPING', 'SAVE_MAP', 'APPLY_MAP', 'ROLLBACK_MAP')
# Fire-emergency ops: EMERGENCY_PAUSE during patrol; SELECT/RETREAT require the motion lock.
EMERGENCY_OPERATIONS = ('EMERGENCY_PAUSE', 'EMERGENCY_SELECT_SAFE', 'EMERGENCY_RETREAT',
                        'RESUME_MISSION', 'EMERGENCY_UNLOCK')
OPERATIONS = LOCALIZATION_OPERATIONS + MAPPING_OPERATIONS + EMERGENCY_OPERATIONS
EMERGENCY_OPERATION_MAX_WINDOW_SECONDS = Decimal(300)
MAPPING_NAME = re.compile(r'[a-z][a-z0-9_]{2,47}')
# docs/contracts/multi-map-v1.md section 4: APPLY_MAP names any catalog map stem, pinned by its PGM hash.
CATALOG_MAP_NAME = re.compile(r'[A-Za-z][A-Za-z0-9_-]{0,63}')
IMAGE_SHA256 = re.compile(r'[0-9a-f]{64}')
OPERATION_MAX_WINDOW_SECONDS = Decimal(10)
REQUEST_ID = re.compile(r'[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}')
MAP_NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}')
OPERATION_STATUS = re.compile(r'[A-Z0-9_]{1,80}')


def _finite(value, bound):
    return type(value) in (int, float) and math.isfinite(value) and -bound <= value <= bound


def operation_identity(value):
    """(requestId, operation) when both are well formed, so even an invalid request can be ACKed."""
    if not isinstance(value, dict):
        return None
    request, operation = value.get('requestId'), value.get('operation')
    if isinstance(request, str) and REQUEST_ID.fullmatch(request) and operation in OPERATIONS:
        return request, operation
    return None


def _initial_pose_params(params):
    if not isinstance(params, dict) or set(params) != {'map', 'x', 'y', 'yaw', 'saveAsStart'}:
        return False
    identity = params['map']
    if (not isinstance(identity, dict) or
            set(identity) != {'name', 'resolution', 'originX', 'originY', 'width', 'height'}):
        return False
    return (isinstance(identity['name'], str) and MAP_NAME.fullmatch(identity['name']) is not None
            and _finite(identity['resolution'], 10) and identity['resolution'] > 0
            and _finite(identity['originX'], 10000) and _finite(identity['originY'], 10000)
            and _integer(identity['width'], 1, 100000) and _integer(identity['height'], 1, 100000)
            and _finite(params['x'], 1000) and _finite(params['y'], 1000)
            and _finite(params['yaw'], math.pi) and type(params['saveAsStart']) is bool)


def _emergency_session_params(params, extra_allowed=frozenset()):
    allowed = {'sessionId', 'missionId', 'alertId'} | set(extra_allowed)
    if not isinstance(params, dict) or not set(params) <= allowed:
        return False
    session = params.get('sessionId')
    if not isinstance(session, str) or not session or len(session) > 80:
        return False
    if 'missionId' in params and not _integer(params['missionId'], 1, MAX_ID):
        return False
    if 'alertId' in params and not _integer(params['alertId'], 1, MAX_ID):
        return False
    return True


def _emergency_pause_params(params):
    """Fire emergency pause: sessionId required; optional mission/alert/command binding."""
    allowed = {'sessionId', 'missionId', 'alertId', 'commandId', 'missionStepId',
               'pauseReason', 'checkpointVersion', 'noMission'}
    if not isinstance(params, dict) or not set(params) <= allowed:
        return False
    session = params.get('sessionId')
    if not isinstance(session, str) or not session or len(session) > 80:
        return False
    if 'missionId' in params and not _integer(params['missionId'], 1, MAX_ID):
        return False
    if 'alertId' in params and not _integer(params['alertId'], 1, MAX_ID):
        return False
    if 'commandId' in params and not _integer(params['commandId'], 1, MAX_ID):
        return False
    if 'missionStepId' in params and not _integer(params['missionStepId'], 1, MAX_ID):
        return False
    if 'checkpointVersion' in params and not _integer(params['checkpointVersion'], 1, 1000):
        return False
    if 'pauseReason' in params and not (isinstance(params['pauseReason'], str)
                                        and 1 <= len(params['pauseReason']) <= 64):
        return False
    if 'noMission' in params and type(params['noMission']) is not bool:
        return False
    return True


def _emergency_followup_params(params):
    """EMERGENCY_SELECT_SAFE / EMERGENCY_RETREAT / RESUME_MISSION / EMERGENCY_UNLOCK."""
    if not isinstance(params, dict):
        return False
    session = params.get('sessionId')
    if not isinstance(session, str) or not session or len(session) > 80:
        return False
    allowed = {'sessionId', 'missionId', 'alertId', 'commandId', 'missionStepId',
               'checkpointVersion', 'noMission', 'endpointId', 'checkpoint', 'selectedSafeEndpointId'}
    if not set(params) <= allowed:
        return False
    if 'missionId' in params and not _integer(params['missionId'], 1, MAX_ID):
        return False
    if 'alertId' in params and not _integer(params['alertId'], 1, MAX_ID):
        return False
    if 'endpointId' in params and not _integer(params['endpointId'], 1, MAX_ID):
        return False
    if 'selectedSafeEndpointId' in params and not _integer(params['selectedSafeEndpointId'], 1, MAX_ID):
        return False
    if 'checkpoint' in params and not isinstance(params['checkpoint'], dict):
        return False
    if 'noMission' in params and type(params['noMission']) is not bool:
        return False
    return True


def _emergency_select_safe_params(params):
    return _emergency_session_params(params)


def _emergency_retreat_params(params):
    extra = {'selectedSafeEndpointId', 'retreatTimeoutSeconds'}
    if not _emergency_session_params(params, extra):
        return False
    if 'selectedSafeEndpointId' in params and not _integer(params['selectedSafeEndpointId'], 1, MAX_ID):
        return False
    if 'retreatTimeoutSeconds' in params:
        if not _integer(params['retreatTimeoutSeconds'], 1, 300):
            return False
    return True


def emergency_select_detail(detail):
    """OPERATION_ACK detail for safe-point selection."""
    if not isinstance(detail, dict) or detail.get('status') not in ('SAFE_SELECTED', 'RETREAT_BLOCKED'):
        return False
    if not isinstance(detail.get('fallbackEndpointIds'), list):
        return False
    if detail.get('status') == 'SAFE_SELECTED':
        if not _integer(detail.get('selectedSafeEndpointId'), 1, MAX_ID):
            return False
    else:
        if detail.get('selectedSafeEndpointId') is not None:
            return False
    candidates = detail.get('candidates')
    if not isinstance(candidates, list) or len(candidates) > 64:
        return False
    for item in candidates:
        if not isinstance(item, dict) or 'endpointId' not in item:
            return False
        if not _integer(item.get('endpointId'), 1, MAX_ID):
            return False
        length = item.get('pathLengthM')
        if length is not None and not _number(length, 0, 1e6):
            return False
        if type(item.get('eligible')) is not bool:
            return False
        reason = item.get('rejectReason')
        if reason is not None and not (isinstance(reason, str) and 1 <= len(reason) <= 64):
            return False
    return True


def emergency_retreat_detail(detail):
    if not isinstance(detail, dict):
        return False
    status = detail.get('status')
    if status not in ('RETREAT_SUCCEEDED', 'RETREAT_FAILED', 'RETREAT_BLOCKED', 'RETREAT_TIMEOUT'):
        return False
    endpoint = detail.get('selectedSafeEndpointId')
    if endpoint is not None and not _integer(endpoint, 1, MAX_ID):
        return False
    if 'sessionId' in detail and not (isinstance(detail['sessionId'], str) and detail['sessionId']):
        return False
    return True


def emergency_paused_output(out):
    """STEP_RESULT success body when Nav2 was stopped for fire without completing the step."""
    required = {'action', 'sessionId', 'checkpoint'}
    optional = {'alertId', 'failureReason'}
    if not isinstance(out, dict) or out.get('action') != 'EMERGENCY_PAUSED':
        return False
    if not required <= set(out) or not set(out) <= required | optional:
        return False
    if not isinstance(out['sessionId'], str) or not out['sessionId'] or len(out['sessionId']) > 80:
        return False
    if 'alertId' in out and out['alertId'] is not None and not _integer(out['alertId'], 1, MAX_ID):
        return False
    if 'failureReason' in out and not (isinstance(out['failureReason'], str)
                                       and 1 <= len(out['failureReason']) <= 128):
        return False
    checkpoint = out['checkpoint']
    if not isinstance(checkpoint, dict):
        return False
    # Snapshot only: no Nav2 path / costmap. legIndex is the in-progress (incomplete) leg.
    needed = {'legIndex', 'completedStops', 'waypointCount', 'phase'}
    if not needed <= set(checkpoint):
        return False
    if not (_integer(checkpoint['legIndex'], 0, 64)
            and _integer(checkpoint['completedStops'], 0, 64)
            and _integer(checkpoint['waypointCount'], 0, 64)
            and isinstance(checkpoint['phase'], str) and checkpoint['phase'] in (
                'IDLE', 'NAVIGATING', 'DWELLING', 'EFFECT', 'NO_MISSION')):
        return False
    return True


def mission_resumed_output(out):
    """STEP_RESULT after RESUME_MISSION: session binding; step still in flight."""
    if not isinstance(out, dict) or out.get('action') != 'MISSION_RESUMED':
        return False
    allowed = {'action', 'sessionId', 'alertId'}
    if not set(out) <= allowed or 'sessionId' not in out:
        return False
    if not isinstance(out['sessionId'], str) or not out['sessionId'] or len(out['sessionId']) > 80:
        return False
    if 'alertId' in out and out['alertId'] is not None and not _integer(out['alertId'], 1, MAX_ID):
        return False
    return True


def validate_operation(value, now):
    """Strict OPERATION envelope; an expired request is never executed late."""
    required = {'schemaVersion', 'type', 'robotId', 'requestId', 'operation', 'sentAt', 'expiresAt', 'params'}
    if (not isinstance(value, dict) or set(value) != required or type(value['schemaVersion']) is not int or
            value['schemaVersion'] != 2 or value['type'] != 'OPERATION' or value['robotId'] != 'hsmibot' or
            operation_identity(value) is None):
        raise Rejected('INVALID_OPERATION')
    try:
        if not all(isinstance(value[key], str) and value[key].endswith('Z') for key in ('sentAt', 'expiresAt')):
            raise Rejected('INVALID_OPERATION')
        sent, expires = instant(value['sentAt']), instant(value['expiresAt'])
        if not isinstance(now, Decimal):
            now = Decimal(str(now))
    except (Rejected, TypeError, ValueError):
        raise Rejected('INVALID_OPERATION') from None
    max_window = (EMERGENCY_OPERATION_MAX_WINDOW_SECONDS
                  if value['operation'] in ('EMERGENCY_SELECT_SAFE', 'EMERGENCY_RETREAT', 'RESUME_MISSION')
                  else OPERATION_MAX_WINDOW_SECONDS)
    if not Decimal(0) < expires - sent <= max_window:
        raise Rejected('INVALID_OPERATION')
    params = value['params']
    if value['operation'] == 'SET_INITIAL_POSE':
        valid = _initial_pose_params(params)
    elif value['operation'] == 'SAVE_MAP':
        valid = isinstance(params, dict) and set(params) == {'name'} and isinstance(params['name'], str)
        if valid and not MAPPING_NAME.fullmatch(params['name']):
            raise Rejected('MAP_NAME_INVALID')
    elif value['operation'] == 'APPLY_MAP':
        valid = (isinstance(params, dict) and set(params) == {'name', 'imageSha256'} and
                 isinstance(params['name'], str) and isinstance(params['imageSha256'], str) and
                 IMAGE_SHA256.fullmatch(params['imageSha256']) is not None)
        if valid and not CATALOG_MAP_NAME.fullmatch(params['name']):
            raise Rejected('MAP_NAME_INVALID')
    elif value['operation'] == 'EMERGENCY_PAUSE':
        valid = _emergency_pause_params(params)
    elif value['operation'] == 'EMERGENCY_SELECT_SAFE':
        valid = _emergency_select_safe_params(params)
    elif value['operation'] == 'EMERGENCY_RETREAT':
        valid = _emergency_retreat_params(params)
    elif value['operation'] in ('RESUME_MISSION', 'EMERGENCY_UNLOCK'):
        valid = _emergency_followup_params(params)
    else:
        valid = isinstance(params, dict) and not params
    if not valid:
        raise Rejected('INVALID_OPERATION')
    canonical(value)
    if now >= expires:
        raise Rejected('REQUEST_EXPIRED')
    return value


def operation_ack(request, operation, accepted, status, observed_at, detail=None):
    if not OPERATION_STATUS.fullmatch(status):
        raise Rejected('INVALID_OPERATION_STATUS')
    ack = dict(schemaVersion=2, type='OPERATION_ACK', robotId='hsmibot', requestId=request,
               operation=operation, accepted=accepted, status=status, observedAt=observed_at)
    if detail is not None:
        if operation == 'EMERGENCY_SELECT_SAFE' and not emergency_select_detail(detail):
            raise Rejected('INVALID_OPERATION_DETAIL')
        if operation == 'EMERGENCY_RETREAT' and not emergency_retreat_detail(detail):
            raise Rejected('INVALID_OPERATION_DETAIL')
        ack['detail'] = detail
    return ack


def _utc(seconds):
    return datetime.fromtimestamp(float(seconds), timezone.utc).isoformat().replace('+00:00', 'Z')


def max_linear_speed(environ=None):
    """The operational Teleop/motor ceiling in force for this process.

    One rule, read by every component that enforces or reports the ceiling, so the Gateway, the motor
    bridge and telemetry can never disagree about what the robot will actually accept. An unset value
    keeps the 0.20 default; anything unparseable or outside [0.05, 0.50] returns 0.0, which refuses
    Teleop outright rather than silently falling back to a speed nobody asked for.
    """
    raw = (os.environ if environ is None else environ).get('HSMIBOT_MAX_LINEAR_SPEED')
    try:
        value = float(TELEOP_DEFAULT_LINEAR_SPEED if raw is None else raw)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(value) or not TELEOP_LINEAR_FLOOR <= value <= TELEOP_LINEAR_CEILING:
        return 0.0
    return value


def teleop_time_code(sent, expires, now):
    """The same 350 ms / 500 ms rules, with one code per failed comparison."""
    window_ok = expires - sent <= Decimal('0.5')
    sent_not_future = sent <= now
    not_expired = now < expires
    if not window_ok:
        code = 'INVALID_TELEOP_VALIDITY_WINDOW'
    elif not sent_not_future:
        code = 'TELEOP_CLOCK_SKEW'
    elif not not_expired:
        code = 'EXPIRED_TELEOP'
    else:
        code = None
    return code, window_ok, sent_not_future, not_expired


def validate_teleop(value, now):
    """Validate one short-lived manual velocity command; zero is an unconditional stop."""
    required = {'schemaVersion', 'type', 'robotId', 'sessionId', 'sequence', 'sentAt',
                'expiresAt', 'linear', 'angular'}
    if (not isinstance(value, dict) or set(value) != required or value.get('schemaVersion') != 2 or
            value.get('type') != 'TELEOP' or value.get('robotId') != 'hsmibot' or
            not isinstance(value.get('sessionId'), str) or not 1 <= len(value['sessionId']) <= 64 or
            type(value.get('sequence')) is not int or value['sequence'] < 0):
        raise Rejected('INVALID_TELEOP')
    try:
        sent, expires = instant(value['sentAt']), instant(value['expiresAt'])
        if not isinstance(now, Decimal):
            now = Decimal(str(now))
    except (KeyError, TypeError, ValueError):
        raise Rejected('INVALID_TELEOP_TIME') from None
    code, window_ok, sent_not_future, not_expired = teleop_time_code(sent, expires, now)
    print('TELEOP_TIME sentAt=%s expiresAt=%s piNow=%s skewSeconds=%s windowOk=%s sentNotFuture=%s notExpired=%s code=%s' % (
        value['sentAt'], value['expiresAt'], _utc(now), format(now - sent, 'f'),
        window_ok, sent_not_future, not_expired, code or 'OK'), flush=True)
    if code is not None:
        raise Rejected(code)
    linear, angular = value['linear'], value['angular']
    vector = {'x', 'y', 'z'}
    if (not isinstance(linear, dict) or not isinstance(angular, dict) or
            set(linear) != vector or set(angular) != vector):
        raise Rejected('INVALID_TELEOP_VECTOR')
    values = tuple(linear[k] for k in ('x', 'y', 'z')) + tuple(angular[k] for k in ('x', 'y', 'z'))
    if (any(type(number) not in (int, float) or not math.isfinite(number) for number in values) or
            linear['y'] != 0 or linear['z'] != 0 or angular['x'] != 0 or angular['y'] != 0 or
            abs(linear['x']) > 0.5 or abs(angular['z']) > TELEOP_MAX_ANGULAR_SPEED):
        raise Rejected('INVALID_TELEOP_VELOCITY')
    canonical(value)
    return value


def workflow_commands(value):
    """The ordered COMMANDs of a WORKFLOW message; each one is validated exactly like a single COMMAND."""
    if (not isinstance(value, dict) or set(value) != {'schemaVersion', 'type', 'robotId', 'missionId', 'commands'} or
            value['type'] != 'WORKFLOW' or value['robotId'] != 'hsmibot' or
            type(value['schemaVersion']) is not int or value['schemaVersion'] != 2 or
            type(value['missionId']) is not int or not 0 < value['missionId'] <= MAX_ID or
            not isinstance(value['commands'], list) or not 1 <= len(value['commands']) <= WORKFLOW_MAX_COMMANDS):
        raise Rejected('INVALID_WORKFLOW')
    commands = [validate(command, 'COMMAND') for command in value['commands']]
    ids = [command['commandId'] for command in commands]
    if any(command['missionId'] != value['missionId'] for command in commands) or ids != sorted(set(ids)):
        raise Rejected('INVALID_WORKFLOW')
    return commands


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


def _integer(value, low, high):
    return type(value) is int and low <= value <= high


def _number(value, low, high):
    return type(value) in (int, float) and math.isfinite(value) and low <= value <= high


def _fields(value, required, optional=(), code='INVALID_ACTION_PARAMETERS'):
    if not isinstance(value, dict) or not set(required) <= set(value) or set(value) - set(required) - set(optional):
        raise Rejected(code)


def _sensors(value):
    return (isinstance(value, list) and 1 <= len(value) <= 4 and all(v in SENSORS for v in value)
            and len(set(value)) == len(value))


# The Nav2 execution deadline of one MOVE_TO_POINT goal, measured from goal acceptance: it never
# includes the COMMAND_ACK wait or Nav2 server discovery. A PATROL_ZONE leg keeps its own, shorter
# bound because its step budget multiplies the leg timeout by every leg and stop.
NAVIGATION_MAX_TIMEOUT_SECONDS = 600
PATROL_LEG_MAX_TIMEOUT_SECONDS = 120
# WAIT runs in the Gateway without motor authority.
WAIT_MAX_SECONDS = 3600
# SPEED zones the Backend resolved for one navigation command; the Robot never sees the Zone itself.
SPEED_ZONES_MAX = 8
SPEED_ZONE_VERTICES_MAX = 8
# Static FULL angular ceiling: DWB max_vel_theta and behavior_server max_rotational_vel in the Nav2 params.
# A zone asking for less than this cannot be honoured by a speed limit, so it is refused.
NAV_MAX_ANGULAR_SPEED = 0.65


def speed_zones(value):
    """Optional speed_zones: [{max_speed, max_angular, polygon: [[x, y], ...]}] in the map frame."""
    if not isinstance(value, list) or not 1 <= len(value) <= SPEED_ZONES_MAX:
        raise Rejected('INVALID_SPEED_ZONES')
    zones = []
    for zone in value:
        _fields(zone, ('max_speed', 'max_angular', 'polygon'), (), 'INVALID_SPEED_ZONES')
        polygon = zone['polygon']
        if (not _number(zone['max_speed'], 0, 0.2) or zone['max_speed'] <= 0
                or not _number(zone['max_angular'], 0, TELEOP_MAX_ANGULAR_SPEED) or zone['max_angular'] <= 0
                or not isinstance(polygon, list) or not 3 <= len(polygon) <= SPEED_ZONE_VERTICES_MAX
                or not all(isinstance(p, list) and len(p) == 2 and all(_number(v, -1000, 1000) for v in p)
                           for p in polygon)):
            raise Rejected('INVALID_SPEED_ZONES')
        points = [(float(x), float(y)) for x, y in polygon]
        area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1]))
        if abs(area) <= 1e-9:
            raise Rejected('INVALID_SPEED_ZONES')
        if zone['max_angular'] < NAV_MAX_ANGULAR_SPEED:
            raise Rejected('SPEED_ZONE_ANGULAR_UNENFORCEABLE')
        zones.append(dict(max_speed=float(zone['max_speed']), max_angular=float(zone['max_angular']),
                          polygon=points))
    return zones


def parameters(value):
    """MOVE_TO_POINT input."""
    required = {'x', 'y', 'yaw', 'timeout_seconds'}
    if (not isinstance(value, dict) or not required <= set(value) or
            set(value) - required - {'frame_id', 'max_speed', 'speed_zones'}):
        raise Rejected('INVALID_NAVIGATION_PARAMETERS')
    if 'speed_zones' in value:
        speed_zones(value['speed_zones'])
    for key, bound in (('x', 1000), ('y', 1000), ('yaw', math.pi)):
        number = value[key]
        if type(number) not in (int, float) or not -bound <= number <= bound:
            raise Rejected('INVALID_NAVIGATION_POSE')
    timeout = value['timeout_seconds']
    if type(timeout) is not int or not 1 <= timeout <= NAVIGATION_MAX_TIMEOUT_SECONDS:
        raise Rejected('INVALID_NAVIGATION_TIMEOUT')
    speed = value.get('max_speed', 0.2)
    if type(speed) not in (int, float) or not 0 < speed <= 0.2:
        raise Rejected('INVALID_NAVIGATION_SPEED')
    if value.get('frame_id', 'map') != 'map':
        raise Rejected('MAP_FRAME_REQUIRED')
    canonical(value)
    return dict(value, frame_id='map', max_speed=float(speed))


def environment_parameters(value):
    _fields(value, ('sensors', 'sample_interval_ms'), ('duration_seconds',), 'INVALID_ENVIRONMENT_PARAMETERS')
    if (not _sensors(value['sensors']) or not _integer(value['sample_interval_ms'], 100, 10000) or
            ('duration_seconds' in value and not _integer(value['duration_seconds'], 1, 60))):
        raise Rejected('INVALID_ENVIRONMENT_PARAMETERS')
    return dict(value)


def environment_seconds(params):
    return params.get('duration_seconds', 0) + 5


EVIDENCE_MODES = ('BEST_SHOT',)
EVIDENCE_MAX_SECONDS = 10
EVIDENCE_MAX_IMAGES = 3
# Person wait, then capture window, then a bounded upload of every selected JPEG.
EVIDENCE_UPLOAD_SECONDS = 40
FACE_STATUS = ('USABLE_FACE', 'NO_USABLE_FACE', 'NOT_ASSESSED')


def _on_detect(value):
    """PERSON_DETECTION evidence: capture in the same step to the media IDs the Backend reserved."""
    _fields(value, ('capture_mode', 'duration_seconds', 'max_images', 'media_ids'), (), 'INVALID_VISION_PARAMETERS')
    ids = value['media_ids']
    return (value['capture_mode'] in EVIDENCE_MODES and _integer(value['duration_seconds'], 1, EVIDENCE_MAX_SECONDS)
            and _integer(value['max_images'], 1, EVIDENCE_MAX_IMAGES) and isinstance(ids, list)
            and len(ids) == value['max_images'] and all(_integer(i, 1, MAX_ID) for i in ids)
            and len(set(ids)) == len(ids))


def vision_parameters(value):
    _fields(value, ('mode', 'timeout_seconds'), ('min_confidence', 'max_age_seconds', 'on_detect'),
            'INVALID_VISION_PARAMETERS')
    if (value['mode'] not in VISION_MODES or not _integer(value['timeout_seconds'], 1, 30) or
            ('max_age_seconds' in value and not _integer(value['max_age_seconds'], 1, 10)) or
            ('min_confidence' in value and (value['mode'] not in CONFIDENCE_MODES or
                                            not _number(value['min_confidence'], 0, 1))) or
            ('on_detect' in value and (value['mode'] != 'PERSON_DETECTION' or not _on_detect(value['on_detect'])))):
        raise Rejected('INVALID_VISION_PARAMETERS')
    return dict(value)


def vision_seconds(params):
    evidence = params.get('on_detect')
    return params['timeout_seconds'] + 2 + (evidence['duration_seconds'] + EVIDENCE_UPLOAD_SECONDS if evidence else 0)


def audio_parameters(value):
    _fields(value, ('mode', 'content'), (), 'INVALID_AUDIO_PARAMETERS')
    content = value['content']
    if value['mode'] != 'TTS' or not isinstance(content, str) or not content.strip() or len(content) > 200:
        raise Rejected('INVALID_AUDIO_PARAMETERS')
    return dict(value)


MEDIA_MAX_BYTES = 26214400
MEDIA_VIDEO_MAX_SECONDS = 15
MEDIA_MIME = {'SNAPSHOT': ('image/jpeg',), 'VIDEO': ('video/mp4', 'video/webm')}


def media_parameters(value):
    if not isinstance(value, dict) or not isinstance(value.get('mode'), str) or value['mode'] not in MEDIA_MIME:
        raise Rejected('INVALID_MEDIA_PARAMETERS')
    video = value['mode'] == 'VIDEO'
    _fields(value, ('mode', 'media_id') + (('duration_seconds',) if video else ()), (), 'INVALID_MEDIA_PARAMETERS')
    if not _integer(value['media_id'], 1, MAX_ID) or (
            video and not _integer(value['duration_seconds'], 1, MEDIA_VIDEO_MAX_SECONDS)):
        raise Rejected('INVALID_MEDIA_PARAMETERS')
    return dict(value)


def media_seconds(params):
    # Capture plus a bounded upload with retries; the Backend uses the same budget.
    return params['duration_seconds'] + 75 if params['mode'] == 'VIDEO' else 45


def environment_output(out):
    _fields(out, ('action', 'sensors', 'sample_count', 'smoke', 'temperature', 'humidity', 'air_quality_raw'),
            code='INVALID_ENVIRONMENT_SUCCESS')
    if not (out['action'] == 'READ_ENVIRONMENT' and _sensors(out['sensors']) and _integer(out['sample_count'], 1, 601)
            and (out['smoke'] is None or _integer(out['smoke'], 0, 65535))
            and (out['temperature'] is None or _number(out['temperature'], -50, 150))
            and (out['humidity'] is None or _number(out['humidity'], 0, 100))
            and (out['air_quality_raw'] is None or _integer(out['air_quality_raw'], 0, 65535))):
        raise Rejected('INVALID_ENVIRONMENT_SUCCESS')


def _evidence(value):
    if value is None:
        return True
    if not isinstance(value, dict) or set(value) != {'capture_mode', 'face_status', 'frames', 'media'}:
        return False
    media = value['media']
    if not (value['capture_mode'] in EVIDENCE_MODES and value['face_status'] in FACE_STATUS
            and _integer(value['frames'], 1, 1000) and isinstance(media, list)
            and 1 <= len(media) <= EVIDENCE_MAX_IMAGES):
        return False
    for item in media:
        if not (isinstance(item, dict) and set(item) == {'media_id', 'size_bytes', 'face_count', 'face_score'}
                and _integer(item['media_id'], 1, MAX_ID) and _integer(item['size_bytes'], 1, MEDIA_MAX_BYTES)
                and _integer(item['face_count'], 0, 100)
                and (item['face_score'] is None or _number(item['face_score'], 0, 1))):
            return False
    return len({item['media_id'] for item in media}) == len(media)


def vision_output(out):
    _fields(out, ('action', 'mode', 'detected', 'count', 'max_confidence', 'recognition_status', 'person_id',
                  'unknown_person'), ('evidence',), code='INVALID_VISION_SUCCESS')
    person = out['person_id']
    if not (out['action'] == 'ANALYZE_VISION' and out['mode'] in VISION_MODES
            and out['detected'] in (None, True, False) and type(out['detected']) in (type(None), bool)
            and (out['count'] is None or _integer(out['count'], 0, 1000))
            and (out['max_confidence'] is None or _number(out['max_confidence'], 0, 1))
            and (out['recognition_status'] is None or out['recognition_status'] in RECOGNITION)
            and (person is None or (isinstance(person, str) and 1 <= len(person) <= 64))
            and type(out['unknown_person']) in (type(None), bool)
            and ('evidence' not in out or (out['mode'] == 'PERSON_DETECTION' and _evidence(out['evidence'])
                                           and (out['evidence'] is None) == (out['detected'] is not True)))):
        raise Rejected('INVALID_VISION_SUCCESS')


def audio_output(out):
    _fields(out, ('action', 'mode', 'backend'), code='INVALID_AUDIO_SUCCESS')
    if out['action'] != 'PLAY_AUDIO' or out['mode'] != 'TTS' or out['backend'] not in AUDIO_BACKENDS:
        raise Rejected('INVALID_AUDIO_SUCCESS')


def media_output(out):
    _fields(out, ('action', 'mode', 'media_id', 'mime_type', 'size_bytes', 'duration_seconds', 'upload_status'),
            code='INVALID_MEDIA_SUCCESS')
    mode = out['mode']
    if not (out['action'] == 'CAPTURE_MEDIA' and isinstance(mode, str) and mode in MEDIA_MIME and out['mime_type'] in MEDIA_MIME[mode]
            and _integer(out['media_id'], 1, MAX_ID) and _integer(out['size_bytes'], 1, MEDIA_MAX_BYTES)
            and (_number(out['duration_seconds'], 0, 60) if mode == 'VIDEO' else out['duration_seconds'] is None)
            and out['upload_status'] == 'AVAILABLE'):
        raise Rejected('INVALID_MEDIA_SUCCESS')


def navigation_output(out):
    if out != {'action': 'MOVE_TO_POINT'}:
        raise Rejected('INVALID_NAVIGATION_SUCCESS')


PATROL_MAX_STOPS = 16
# Dwell-only patrol: the robot just stands this long at every Endpoint (no sensor read, no person check).
PATROL_DWELL_MAX_SECONDS = 30
PATROL_STOP = ('smoke', 'temperature', 'humidity', 'air_quality_raw', 'person_count', 'media_id')
PATROL_STOP_STATUS = (STOP_REACHED, STOP_SKIPPED_BLOCKED)
# One environment sample per stop: the interval never applies, the effect budget is 5 s.
PATROL_SAMPLE_INTERVAL_MS = 500


def patrol_leg(params, point):
    """The MOVE_TO_POINT goal driving to one patrol waypoint."""
    return parameters(dict(x=point['x'], y=point['y'], yaw=point['yaw'], timeout_seconds=params['leg_timeout_seconds'],
                           frame_id='map', max_speed=params['max_speed']))


def patrol_environment(params):
    return environment_parameters(dict(sensors=params['sensors'], sample_interval_ms=PATROL_SAMPLE_INTERVAL_MS))


def patrol_vision(params, point):
    """The person check at one stop: a seen person is captured as one BEST_SHOT image to that stop's media_id."""
    person = params['person']
    return vision_parameters(dict(
        mode='PERSON_DETECTION', timeout_seconds=person['timeout_seconds'], min_confidence=person['min_confidence'],
        max_age_seconds=person['max_age_seconds'],
        on_detect=dict(capture_mode='BEST_SHOT', duration_seconds=person['capture_seconds'], max_images=1,
                       media_ids=[point['media_id']])))


def patrol_route(params):
    """Every waypoint in order, then back to the first unless return_to_start is false; one waypoint is visited once."""
    points = params['waypoints']
    return points + points[:1] if len(points) > 1 and params.get('return_to_start', True) else list(points)


def patrol_dwell_only(params):
    """True for the dwell-only form: stand dwell_seconds at every stop, no effects."""
    return 'dwell_seconds' in params


def patrol_effect_seconds(params):
    return (environment_seconds(patrol_environment(params)),
            vision_seconds(patrol_vision(params, params['waypoints'][0])))


def patrol_seconds(params):
    # The Backend uses the same budget: every leg, then the stop (dwell, or the two effects) at every stop.
    stop = params['dwell_seconds'] if patrol_dwell_only(params) else sum(patrol_effect_seconds(params))
    return len(patrol_route(params)) * params['leg_timeout_seconds'] + len(params['waypoints']) * stop


def patrol_parameters(value):
    """PATROL_ZONE input: Endpoint poses in patrol order. Either the dwell-only form (dwell_seconds, nothing at a stop
    but standing still) or the original form (sensors + person, each stop with the image the Backend reserved)."""
    dwell_only = isinstance(value, dict) and patrol_dwell_only(value)
    _fields(value, ('waypoints', 'leg_timeout_seconds', 'max_speed', 'frame_id')
            + (('dwell_seconds',) if dwell_only else ('sensors', 'person')),
            ('return_to_start', 'speed_zones'), 'INVALID_PATROL_PARAMETERS')
    points = value['waypoints']
    if (not isinstance(points, list) or not 1 <= len(points) <= PATROL_MAX_STOPS or value['frame_id'] != 'map'
            or not (_integer(value['dwell_seconds'], 0, PATROL_DWELL_MAX_SECONDS) if dwell_only
                    else _sensors(value['sensors']))
            or not _integer(value['leg_timeout_seconds'], 1, PATROL_LEG_MAX_TIMEOUT_SECONDS)
            or type(value.get('return_to_start', True)) is not bool):
        raise Rejected('INVALID_PATROL_PARAMETERS')
    if 'speed_zones' in value:
        speed_zones(value['speed_zones'])
    if not dwell_only:
        _fields(value['person'], ('timeout_seconds', 'min_confidence', 'max_age_seconds', 'capture_seconds'), (),
                'INVALID_PATROL_PARAMETERS')
    for point in points:
        _fields(point, ('x', 'y', 'yaw') + (() if dwell_only else ('media_id',)), (), 'INVALID_PATROL_PARAMETERS')
        try:
            patrol_leg(value, point)
            if not dwell_only:
                patrol_vision(value, point)
        except Rejected:
            raise Rejected('INVALID_PATROL_PARAMETERS') from None
    if not dwell_only and len({point['media_id'] for point in points}) != len(points):
        raise Rejected('INVALID_PATROL_PARAMETERS')
    return dict(value)


def patrol_output(out):
    _fields(out, ('action', 'person_detected', 'stops'), code='INVALID_PATROL_SUCCESS')
    stops = out['stops']
    if (out['action'] != 'PATROL_ZONE' or type(out['person_detected']) is not bool or not isinstance(stops, list)
            or not 1 <= len(stops) <= PATROL_MAX_STOPS):
        raise Rejected('INVALID_PATROL_SUCCESS')
    seen = False
    for stop in stops:
        _fields(stop, PATROL_STOP, ('status',), code='INVALID_PATROL_SUCCESS')
        status = stop.get('status', STOP_REACHED)
        if status not in PATROL_STOP_STATUS:
            raise Rejected('INVALID_PATROL_SUCCESS')
        persons = stop['person_count']
        # An image exists only where a person was seen.
        if not ((stop['smoke'] is None or _integer(stop['smoke'], 0, 65535))
                and (stop['temperature'] is None or _number(stop['temperature'], -50, 150))
                and (stop['humidity'] is None or _number(stop['humidity'], 0, 100))
                and (stop['air_quality_raw'] is None or _integer(stop['air_quality_raw'], 0, 65535))
                and (persons is None or _integer(persons, 0, 1000))
                and (stop['media_id'] is None or (_integer(stop['media_id'], 1, MAX_ID) and bool(persons)))):
            raise Rejected('INVALID_PATROL_SUCCESS')
        # A skipped stop carries no sensor/person evidence.
        if status == STOP_SKIPPED_BLOCKED and any(stop[key] is not None for key in PATROL_STOP):
            raise Rejected('INVALID_PATROL_SUCCESS')
        seen = seen or bool(persons)
    if seen != out['person_detected']:
        raise Rejected('INVALID_PATROL_SUCCESS')


def patrol_stop(environment, vision, status=STOP_REACHED):
    """One stop from the compacted READ_ENVIRONMENT and ANALYZE_VISION outputs; None where that read failed."""
    if status not in PATROL_STOP_STATUS:
        raise ValueError(status)
    environment = environment or {}
    evidence = (vision or {}).get('evidence')
    return dict(smoke=environment.get('smoke'), temperature=environment.get('temperature'),
                humidity=environment.get('humidity'), air_quality_raw=environment.get('air_quality_raw'),
                person_count=None if vision is None else vision['count'],
                media_id=evidence['media'][0]['media_id'] if evidence else None,
                status=status)


def _xy(pose):
    if not (isinstance(pose, (tuple, list)) and len(pose) >= 2):
        return None
    try:
        x, y = float(pose[0]), float(pose[1])
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    return x, y


def classify_navigation_failure(timed_out, start_pose, end_pose):
    """Map a terminal Nav2 failure after blocked wait/retry into a STEP_RESULT error code."""
    if timed_out:
        return 'NAVIGATION_EXECUTION_TIMEOUT'
    start, end = _xy(start_pose), _xy(end_pose)
    if start is None or end is None:
        return STUCK_NO_ESCAPE
    dx, dy = end[0] - start[0], end[1] - start[1]
    if (dx * dx + dy * dy) ** 0.5 < STUCK_DISPLACEMENT_M:
        return STUCK_NO_ESCAPE
    return PATH_BLOCKED


# kind: 'navigation' runs through Nav2 until its own timeout; 'wait' runs in the Gateway; 'effect' runs in robot_agent_effects;
# 'patrol' alternates Nav2 legs and effects at every stop, one at a time, as a single step.
Action = namedtuple('Action', 'kind parameters seconds output')
ACTIONS = {
    ('NAVIGATE', 'MOVE_TO_POINT'): Action('navigation', parameters, lambda p: p['timeout_seconds'], navigation_output),
    ('NAVIGATE', 'PATROL_ZONE'): Action('patrol', patrol_parameters, patrol_seconds, patrol_output),
    # WAIT gets 2 s grace so its execution timeout never races its own completion.
    ('CONDITION', 'WAIT'): Action('wait', None, lambda p: p['duration_seconds'] + 2, None),
    ('SENSE_AND_DETECT', 'READ_ENVIRONMENT'): Action('effect', environment_parameters, environment_seconds,
                                                     environment_output),
    ('SENSE_AND_DETECT', 'ANALYZE_VISION'): Action('effect', vision_parameters, vision_seconds, vision_output),
    ('EXECUTE_ACTION', 'PLAY_AUDIO'): Action('effect', audio_parameters, lambda p: 20, audio_output),
    ('EXECUTE_ACTION', 'CAPTURE_MEDIA'): Action('effect', media_parameters, media_seconds, media_output),
}
OUTPUTS = {name[1]: spec.output for name, spec in ACTIONS.items() if spec.output is not None}


def action(command):
    spec = ACTIONS.get((command.get('stepType'), command.get('action')))
    if spec is None:
        raise Rejected('FULL_ACTION_UNSUPPORTED')
    return spec


def _rounded(value):
    return round(value, 2) if type(value) is float else value


def _compact_evidence(on_detect, raw):
    """Only uploaded media the Backend reserved for this step may be referenced."""
    if raw is None:
        return None
    media = [dict(media_id=m['media_id'], size_bytes=m['size_bytes'], face_count=m['face_count'],
                  face_score=_rounded(m['face_score'])) for m in raw['media']]
    if (any(m['media_id'] not in on_detect['media_ids'] for m in media)
            or len(media) > on_detect['max_images'] or raw.get('capture_mode') != on_detect['capture_mode']):
        raise Rejected('INVALID_ROS_SUCCESS')
    return dict(capture_mode=raw['capture_mode'], face_status=raw['face_status'], frames=raw['frames'], media=media)


def compact(command, raw):
    """Map the Agent's detailed effect output to the bounded wire output for this command."""
    try:
        name = command['action']
        if name == 'READ_ENVIRONMENT':
            out = dict(action=name, sensors=raw['sensors'], sample_count=raw['sample_count'],
                       smoke=raw.get('smoke'), temperature=_rounded(raw.get('temperature')),
                       humidity=_rounded(raw.get('humidity')), air_quality_raw=raw.get('air_quality_raw'))
        elif name == 'ANALYZE_VISION':
            mode = command['input']['mode']
            out = dict(action=name, mode=mode, detected=None, count=None, max_confidence=None,
                       recognition_status=None, person_id=None, unknown_person=None)
            if raw.get('mode') != mode:
                raise Rejected('INVALID_ROS_SUCCESS')
            if mode in CONFIDENCE_MODES:
                count = raw['person_count' if mode == 'PERSON_DETECTION' else 'face_count']
                confidences = [d['confidence'] for d in raw['detections']]
                out.update(count=count, detected=count > 0,
                           max_confidence=_rounded(max(confidences)) if confidences else None)
                if 'on_detect' in command['input']:
                    out['evidence'] = _compact_evidence(command['input']['on_detect'], raw['evidence'])
            elif mode == 'FACE_RECOGNITION':
                count = raw.get('face_count')
                out.update(count=count, detected=count > 0 if type(count) is int else None,
                           recognition_status=raw.get('recognition_status'), person_id=raw.get('person_id'),
                           unknown_person=raw.get('unknown_person_detected'))
            else:
                out.update(detected=raw.get('motion_detected'))
        elif name == 'PLAY_AUDIO':
            out = dict(action=name, mode='TTS', backend=raw['backend'])
        elif name == 'CAPTURE_MEDIA':
            params = command['input']
            if (raw.get('mode') != params['mode'] or type(raw.get('media_id')) is not int
                    or raw['media_id'] != params['media_id']):
                raise Rejected('INVALID_ROS_SUCCESS')
            seconds = raw.get('duration_seconds')
            if params['mode'] == 'VIDEO' and not _number(seconds, 0, 60):
                raise Rejected('INVALID_ROS_SUCCESS')
            out = dict(action=name, mode=params['mode'], media_id=params['media_id'], mime_type=raw['mime_type'],
                       size_bytes=raw['size_bytes'], upload_status=raw['upload_status'],
                       duration_seconds=_rounded(float(seconds)) if params['mode'] == 'VIDEO' else None)
        else:
            raise Rejected('INVALID_ROS_SUCCESS')
        OUTPUTS[name](out)
        return out
    except (KeyError, TypeError, ValueError):
        raise Rejected('INVALID_ROS_SUCCESS') from None


def validate(value, expected_type=None):
    # Validate the entire unchanged envelope (including strict integer IDs),
    # changing only the profile-specific command and success body in a copy.
    proxy = dict(value)
    kind = value.get('type')
    if kind == 'COMMAND':
        spec = action(value)
        if spec.kind != 'wait':
            spec.parameters(value.get('input'))
            proxy.update(stepType='CONDITION', action='WAIT', input={'duration_seconds': 1})
    elif kind == 'STEP_RESULT' and value.get('status') == 'SUCCEEDED':
        out = value.get('output')
        if emergency_paused_output(out) or mission_resumed_output(out):
            # Fire emergency pause/resume reuses STEP_RESULT without patrol completion shape.
            proxy['output'] = {'duration_seconds': 1}
        elif not (isinstance(out, dict) and set(out) == {'duration_seconds'}):
            check = OUTPUTS.get(out.get('action')) if isinstance(out, dict) else None
            if check is None:
                raise Rejected('INVALID_FULL_SUCCESS')
            check(out)
            proxy['output'] = {'duration_seconds': 1}
    wait_validate(proxy, expected_type, max_wait_seconds=WAIT_MAX_SECONDS)
    canonical(value)
    return value


def message(command, kind, **fields):
    return validate(dict({key: command[key] for key in COMMON}, type=kind, **fields), kind)
