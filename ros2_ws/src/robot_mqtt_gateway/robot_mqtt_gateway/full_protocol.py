"""FULL Gateway profile: WAIT, MOVE_TO_POINT and the non-motion effects over the v2 envelope.

Every command keeps the strict v2 envelope (validated through the WAIT profile on a proxy copy);
only the action-specific input and success output are checked here, mirroring docs/mqtt-v2.schema.json.
"""

from collections import namedtuple
import math

from robot_mqtt_gateway.protocol import (
    COMMON, Rejected, canonical, topics as wait_topics, validate as wait_validate,
)

# Only a Backend CANCEL produces this FAILED error; Backend maps it to CANCELED.
CANCELED_BY_BACKEND = 'CANCELED_BY_BACKEND'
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
    value.update(CANCEL=root + 'cancels', TELEMETRY=root + 'telemetry', CONFIG_SYNC=root + 'config-sync/requests')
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


def parameters(value):
    """MOVE_TO_POINT input."""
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


def environment_parameters(value):
    _fields(value, ('sensors', 'sample_interval_ms'), ('duration_seconds',), 'INVALID_ENVIRONMENT_PARAMETERS')
    if (not _sensors(value['sensors']) or not _integer(value['sample_interval_ms'], 100, 10000) or
            ('duration_seconds' in value and not _integer(value['duration_seconds'], 1, 60))):
        raise Rejected('INVALID_ENVIRONMENT_PARAMETERS')
    return dict(value)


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


# kind: 'navigation' runs through Nav2 until its own timeout; 'wait' runs in the Gateway; 'effect' runs in robot_agent_effects.
Action = namedtuple('Action', 'kind parameters seconds output')
ACTIONS = {
    ('NAVIGATE', 'MOVE_TO_POINT'): Action('navigation', parameters, lambda p: p['timeout_seconds'], navigation_output),
    # The 1 s WAIT gets 2 s grace so its execution timeout never races its own completion.
    ('CONDITION', 'WAIT'): Action('wait', None, lambda p: 3, None),
    ('SENSE_AND_DETECT', 'READ_ENVIRONMENT'): Action('effect', environment_parameters,
                                                     lambda p: p.get('duration_seconds', 0) + 5, environment_output),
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
        if out != {'duration_seconds': 1}:
            check = OUTPUTS.get(out.get('action')) if isinstance(out, dict) else None
            if check is None:
                raise Rejected('INVALID_FULL_SUCCESS')
            check(out)
            proxy['output'] = {'duration_seconds': 1}
    wait_validate(proxy, expected_type)
    canonical(value)
    return value


def message(command, kind, **fields):
    return validate(dict({key: command[key] for key in COMMON}, type=kind, **fields), kind)
