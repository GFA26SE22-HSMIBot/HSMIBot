"""Passive managed-capture preflight and heartbeat, with no ROS/device/HTTP effects."""

from types import SimpleNamespace

import pytest

from robot_agent.media import supervision


def config(root):
    return {'HSMIBOT_CAPTURE_ENABLED': 'true', 'HSMIBOT_CAPTURE_ROOT': str(root),
            'HSMIBOT_CAPTURE_SSD_MOUNT': str(root.parent),
            'HSMIBOT_MEDIA_UPLOAD_URL': 'https://backend.example',
            'HSMIBOT_MEDIA_ROBOT_ID': '9', 'HSMIBOT_ROBOT_GATEWAY_KEY': 'synthetic-test-key'}


def test_disabled_capture_does_not_require_new_config_or_touch_storage(monkeypatch):
    def forbidden(*args):
        raise AssertionError('disabled preflight touched storage')
    monkeypatch.setattr(supervision, 'validate_ssd', forbidden)
    assert supervision.preflight({}) is False
    assert supervision.preflight({'HSMIBOT_CAPTURE_ENABLED': 'false'}) is False


@pytest.mark.parametrize('flag', ['1', 'True', 'yes', '', ' true'])
def test_enable_flag_is_explicit_and_strict(flag):
    with pytest.raises(ValueError, match='true or false'):
        supervision.preflight({'HSMIBOT_CAPTURE_ENABLED': flag})


def test_valid_preflight_is_read_only_and_never_calls_http(tmp_path, monkeypatch):
    monkeypatch.setattr(supervision, 'validate_ssd', lambda *args: None)
    before = set(tmp_path.iterdir())
    assert supervision.preflight(config(tmp_path)) is True
    assert set(tmp_path.iterdir()) == before


def test_missing_root_is_not_created_by_preflight(tmp_path, monkeypatch):
    monkeypatch.setattr(supervision, 'validate_ssd', lambda *args: None)
    root = tmp_path / 'absent'
    with pytest.raises(ValueError, match='Provision'):
        supervision.preflight(config(root))
    assert not root.exists()


def test_missing_real_ssd_mount_fails_before_uploader_validation(tmp_path):
    with pytest.raises(ValueError, match='SSD mount is missing'):
        supervision.preflight(config(tmp_path))


@pytest.mark.parametrize('field,value', [('HSMIBOT_CAPTURE_AI', 'recognize'),
                                        ('HSMIBOT_CAPTURE_POLL_SECONDS', 'nan'),
                                        ('HSMIBOT_CAPTURE_POLL_SECONDS', '0'),
                                        ('HSMIBOT_MEDIA_UPLOAD_URL', 'http://public.example')])
def test_invalid_ai_poll_or_uploader_config_is_rejected(tmp_path, monkeypatch, field, value):
    monkeypatch.setattr(supervision, 'validate_ssd', lambda *args: None)
    env = config(tmp_path)
    env[field] = value
    with pytest.raises(ValueError):
        supervision.preflight(env)


def test_heartbeat_reports_disk_pause_failure_and_worker_progress_independently():
    clock = [0]
    health = supervision.RuntimeHealth(clock=lambda: clock[0])
    store = SimpleNamespace(free_fraction=lambda: 0.5)
    assert health.snapshot(store) == dict(schema_version='1.0', state='RUNNING', progress_age_seconds=0)
    clock[0] = 150
    assert health.snapshot(store)['progress_age_seconds'] == 150
    health.progressed()
    assert health.snapshot(store)['progress_age_seconds'] == 0
    store.free_fraction = lambda: 0.09
    assert health.snapshot(store)['state'] == 'PAUSED_LOW_SPACE'
    def unavailable():
        raise OSError('not exposed')
    store.free_fraction = unavailable
    assert health.snapshot(store)['state'] == 'STORAGE_UNAVAILABLE'
