from dataclasses import replace
import json

import pytest

from robot_gateway.config import load_config
from robot_gateway.events import InvalidEvent, parse_result
from robot_gateway.service import Ingestor


@pytest.mark.parametrize('mode', ['SNAPSHOT', 'VIDEO', 'STREAM'])
def test_capture_modes(config, capture, mode):
    payload = capture(mode)
    original = json.dumps(payload)
    event = parse_result(original, config)
    assert event['mode'] == mode
    assert json.dumps(payload) == original
    assert 'storage_required' not in event['capture']
    assert event['media_id'] is None if mode == 'STREAM' else event['media_id'] == 'sample'


@pytest.mark.parametrize('raw', ['{', '[]', 'null', '{"status":NaN}', '"text"'])
def test_bad_json(config, raw):
    with pytest.raises(InvalidEvent):
        parse_result(raw, config)


@pytest.mark.parametrize('field,value', [
    ('width', True), ('height', 0), ('size_bytes', -1), ('media_id', ''),
    ('encoding', 'png'), ('topic', 2), ('mode', 'OTHER'), ('file_path', None),
])
def test_invalid_metadata(config, capture, field, value):
    with pytest.raises(InvalidEvent):
        parse_result(json.dumps(capture(**{field: value})), config)


@pytest.mark.parametrize('field,value', [
    ('frames', 1), ('fps', 0), ('duration_seconds', 100),
    ('requested_duration_seconds', 61), ('container', 'avi'),
])
def test_invalid_video_metadata(config, capture, field, value):
    with pytest.raises(InvalidEvent):
        parse_result(json.dumps(capture('VIDEO', **{field: value})), config)


@pytest.mark.parametrize('url', [
    'http://127.0.0.1:8081/stream', 'https://100.100.100.100:8081/stream',
    'http://100.100.100.100/stream', 'http://x:y@100.100.100.100:8081/stream',
    'http://100.100.100.100:8081/other', 'http://100.100.100.100:8081/stream?x=1',
])
def test_invalid_stream(config, capture, url):
    with pytest.raises(InvalidEvent):
        parse_result(json.dumps(capture('STREAM', stream_url=url)), config)


def test_ignored_and_oversize(config, capture):
    payload = capture()
    payload['status'] = 'FAILED'
    assert parse_result(json.dumps(payload), config) is None
    payload['status'] = 'SUCCEEDED'
    payload['output']['action'] = 'PLAY_AUDIO'
    assert parse_result(json.dumps(payload), config) is None
    with pytest.raises(InvalidEvent):
        parse_result('x' * (config.max_event_bytes + 1), config)


def test_identifiers_required(config, capture):
    payload = capture()
    del payload['workflow_id']
    with pytest.raises(InvalidEvent):
        parse_result(json.dumps(payload), config)


def test_ingestion_deduplicates_and_redacts(config, store, capture):
    logs = []
    ingestor = Ingestor(config, store, lambda **kw: logs.append(kw))
    raw = json.dumps(capture())
    assert ingestor.accept(raw) == 'ACCEPTED'
    assert ingestor.accept(raw) == 'DUPLICATE'
    assert ingestor.accept('{') == 'REJECTED'
    assert '/producer/media' not in json.dumps(logs)
    assert store.summary()['PENDING'] == 1


@pytest.mark.parametrize('change', [
    {'upload_url': 'http://example.invalid'}, {'upload_url': 'https://x/path?token=bad'},
    {'upload_enabled': True}, {'max_attempts': 0}, {'io_timeout': float('inf')},
    {'max_jobs': True}, {'media_root': 'relative'}, {'state_dir': '/tmp/../state'},
    {'poll_seconds': False}, {'upload_enabled': 'false'},
])
def test_config_validation(config, change):
    with pytest.raises(ValueError):
        replace(config, **change)


def test_config_load(config, tmp_path):
    path = tmp_path / 'config.yaml'
    path.write_text('upload_enabled: false\n')
    assert not load_config(path).upload_enabled
    path.write_text('unknown_option: true\n')
    with pytest.raises(ValueError):
        load_config(path)
