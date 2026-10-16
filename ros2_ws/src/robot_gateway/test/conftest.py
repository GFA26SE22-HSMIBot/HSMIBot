from dataclasses import replace
import json
from pathlib import Path

import pytest

from robot_gateway.config import Config
from robot_gateway.events import parse_result
from robot_gateway.store import Store
from media_fixtures import synthetic_media


@pytest.fixture
def config(tmp_path):
    media = tmp_path / 'media'
    media.mkdir()
    return Config(producer_media_root='/producer/media', media_root=str(media),
                  state_dir=str(tmp_path / 'state'), min_free_bytes=0)


@pytest.fixture
def capture(config):
    def create(mode='SNAPSHOT', **overrides):
        suffix = '.jpg' if mode == 'SNAPSHOT' else '.mp4'
        if mode != 'STREAM':
            data = synthetic_media(mode)
            (Path(config.media_root) / ('sample' + suffix)).write_bytes(data)
        out = dict(action='CAPTURE_MEDIA', mode=mode, width=32, height=32,
                   topic='/aurora/rgb/image_raw')
        if mode == 'STREAM':
            out.update(stream_url='http://100.100.100.100:8081/stream', protocol='MJPEG')
        else:
            out.update(file_path='/producer/media/sample' + suffix, media_id='sample',
                       size_bytes=len(data), encoding='jpeg' if mode == 'SNAPSHOT' else 'mp4v')
            if mode == 'VIDEO':
                out.update(container='mp4', frames=10, fps=10.0, duration_seconds=1.0,
                           requested_duration_seconds=1.0)
        out.update(overrides)
        return dict(workflow_id='wf-test', step_id='step-test', status='SUCCEEDED',
                    output=out, error=None)
    return create


@pytest.fixture
def event(config, capture):
    return parse_result(json.dumps(capture()), config)


@pytest.fixture
def store(config):
    instance = Store(config)
    yield instance
    instance.close()


class MockTransport:
    def __init__(self, failures=()):
        self.failures = list(failures)
        self.calls = []
        self.assets = {}

    def upload(self, event, stream, checksum):
        import hashlib
        data = stream.read()
        assert hashlib.sha256(data).hexdigest() == checksum
        key = event['idempotency_key']
        self.calls.append(key)
        receipt = self.assets.setdefault(key, {
            'backend_media_id': 'asset-' + str(len(self.assets)),
            'source_media_id': event['media_id'], 'sha256': checksum,
            'processing_status': 'STORED',
        })
        if self.failures:
            raise self.failures.pop(0)
        return receipt


@pytest.fixture
def enabled(config):
    return replace(config, upload_enabled=True,
                   upload_url='https://backend.invalid/api/v1/robot/media',
                   token_file='/not-used-by-injected-mock')
