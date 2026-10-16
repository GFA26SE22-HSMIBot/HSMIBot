"""Parse existing result envelopes without importing or changing the Agent."""

import hashlib
import ipaddress
import json
import math
from urllib.parse import urlsplit


class InvalidEvent(ValueError):
    """A capture event is malformed."""


def _text(value, limit):
    if (not isinstance(value, str) or not value.strip() or len(value) > limit
            or any(ord(c) < 32 or ord(c) == 127 for c in value)):
        raise InvalidEvent('invalid_text_metadata')
    try:
        value.encode('utf-8')
    except UnicodeError as exc:
        raise InvalidEvent('invalid_text_encoding') from exc
    return value


def _identifier(value):
    return _text(value, 512)


def _positive(value, integer=False):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not 0 < value <= 2**63 - 1 or not math.isfinite(value)
            or (integer and type(value) is not int)):
        raise InvalidEvent('invalid_numeric_metadata')


def _object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise InvalidEvent('duplicate_json_key')
        result[key] = value
    return result


def parse_result(raw, config):
    if not isinstance(raw, str) or len(raw) > config.max_event_bytes:
        raise InvalidEvent('event_too_large')
    try:
        if len(raw.encode('utf-8')) > config.max_event_bytes:
            raise InvalidEvent('event_too_large')
        data = json.loads(raw, object_pairs_hook=_object,
                          parse_constant=lambda _: (_ for _ in ()).throw(
            ValueError('nonfinite')))
    except (ValueError, RecursionError, UnicodeError) as exc:
        raise InvalidEvent('invalid_json') from exc
    if not isinstance(data, dict):
        raise InvalidEvent('event_not_object')
    out = data.get('output')
    if data.get('status') != 'SUCCEEDED':
        return None
    if not isinstance(out, dict):
        raise InvalidEvent('output_not_object')
    if out.get('action') != 'CAPTURE_MEDIA':
        return None
    mode = out.get('mode')
    if mode not in ('SNAPSHOT', 'VIDEO', 'STREAM'):
        raise InvalidEvent('invalid_mode')
    workflow = _identifier(data.get('workflow_id'))
    step = _identifier(data.get('step_id'))
    for name in ('width', 'height'):
        _positive(out.get(name), integer=True)
    topic = _text(out.get('topic'), 512)
    if not topic.startswith('/'):
        raise InvalidEvent('invalid_topic')
    clean = {name: out[name] for name in ('width', 'height', 'topic')}
    if mode == 'STREAM':
        url = _text(out.get('stream_url'), 2048)
        try:
            u = urlsplit(url) if isinstance(url, str) else None
            if (u is None or u.scheme != 'http' or u.username or u.password
                    or u.query or u.fragment or u.path != '/stream'
                    or not 1024 <= u.port <= 65535
                    or ipaddress.ip_address(u.hostname) not in
                    ipaddress.ip_network('100.64.0.0/10')):
                raise ValueError('stream')
        except (ValueError, TypeError) as exc:
            raise InvalidEvent('invalid_stream_url') from exc
        if out.get('protocol') != 'MJPEG':
            raise InvalidEvent('invalid_stream_protocol')
        clean.update(stream_url=url, protocol='MJPEG')
        media_id = None  # STREAM has no media_id in the frozen contract.
    else:
        media_id = _identifier(out.get('media_id'))
        path = _text(out.get('file_path'), 4096)
        _positive(out.get('size_bytes'), integer=True)
        if out['size_bytes'] > config.max_file_bytes:
            raise InvalidEvent('file_too_large')
        clean.update(media_id=media_id, file_path=path, size_bytes=out['size_bytes'])
        if mode == 'SNAPSHOT':
            if out.get('encoding') != 'jpeg':
                raise InvalidEvent('invalid_encoding')
            clean['encoding'] = 'jpeg'
        else:
            if out.get('encoding') != 'mp4v' or out.get('container') != 'mp4':
                raise InvalidEvent('invalid_encoding')
            for name in ('frames', 'fps', 'duration_seconds'):
                _positive(out.get(name), integer=(name == 'frames'))
                clean[name] = out[name]
            # Actual encoded duration may exceed requested duration slightly.
            if out['duration_seconds'] > 72 or out['frames'] < 2:
                raise InvalidEvent('invalid_video_metadata')
            if 'requested_duration_seconds' in out:
                _positive(out['requested_duration_seconds'])
                if out['requested_duration_seconds'] > 60:
                    raise InvalidEvent('invalid_requested_duration')
                clean['requested_duration_seconds'] = out['requested_duration_seconds']
            clean.update(encoding='mp4v', container='mp4')
    identity = ['v1', config.robot_id, workflow, step, media_id, mode]
    key = hashlib.sha256(json.dumps(identity, separators=(',', ':'),
                                   ensure_ascii=True).encode()).hexdigest()
    return {'schema_version': 1, 'robot_id': config.robot_id,
            'workflow_id': workflow, 'step_id': step, 'media_id': media_id,
            'mode': mode, 'capture': clean, 'idempotency_key': key}
