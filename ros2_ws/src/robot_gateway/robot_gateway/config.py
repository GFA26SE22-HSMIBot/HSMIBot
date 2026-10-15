"""Validated deployment configuration. Upload is opt-in."""

from dataclasses import dataclass, fields
import math
from pathlib import Path
from urllib.parse import urlsplit

import yaml


@dataclass(frozen=True)
class Config:
    robot_id: str = 'hsmibot'
    producer_media_root: str = '/home/ubuntu/ros2_ws/media'
    media_root: str = '/home/ubuntu/ros2_ws/media'
    state_dir: str = '/home/ubuntu/share/robot_gateway/state'
    upload_enabled: bool = False
    upload_url: str = ''
    token_file: str = ''
    ca_file: str = ''
    max_file_bytes: int = 256 * 1024 * 1024
    max_event_bytes: int = 32768
    max_jobs: int = 10000
    max_state_bytes: int = 64 * 1024 * 1024
    min_free_bytes: int = 64 * 1024 * 1024
    max_attempts: int = 6
    connect_timeout: float = 5.0
    io_timeout: float = 15.0
    total_timeout: float = 120.0
    backoff_base: float = 2.0
    backoff_cap: float = 300.0
    poll_seconds: float = 0.5

    def __post_init__(self):
        if (not isinstance(self.robot_id, str) or not self.robot_id.strip()
                or len(self.robot_id) > 512):
            raise ValueError('robot_id must be nonempty')
        for name in ('robot_id', 'upload_url', 'token_file', 'ca_file',
                     'producer_media_root', 'media_root', 'state_dir'):
            value = getattr(self, name)
            if not isinstance(value, str) or any(ord(c) < 32 or ord(c) == 127 for c in value):
                raise ValueError(name + ' must be text without control characters')
            try:
                value.encode('utf-8')
            except UnicodeError as exc:
                raise ValueError(name + ' must be valid UTF-8') from exc
        for name in ('token_file', 'ca_file'):
            value = getattr(self, name)
            if value and (not Path(value).is_absolute() or '..' in Path(value).parts):
                raise ValueError(name + ' must be absolute without traversal')
        for name in ('producer_media_root', 'media_root', 'state_dir'):
            value = getattr(self, name)
            if not isinstance(value, str) or not Path(value).is_absolute():
                raise ValueError(name + ' must be absolute')
            if '..' in Path(value).parts:
                raise ValueError(name + ' must not contain traversal')
        for name in ('max_file_bytes', 'max_event_bytes', 'max_jobs',
                     'max_state_bytes', 'max_attempts'):
            if type(getattr(self, name)) is not int or getattr(self, name) <= 0:
                raise ValueError(name + ' must be a positive integer')
        if type(self.min_free_bytes) is not int or self.min_free_bytes < 0:
            raise ValueError('min_free_bytes must be nonnegative')
        for name in ('connect_timeout', 'io_timeout', 'total_timeout',
                     'backoff_base', 'backoff_cap', 'poll_seconds'):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(name + ' must be numeric')
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be finite and positive')
        if type(self.upload_enabled) is not bool:
            raise ValueError('upload_enabled must be boolean')
        if self.upload_url:
            u = urlsplit(self.upload_url)
            if (u.scheme != 'https' or not u.hostname or u.username or
                    u.password or u.query or u.fragment or
                    not self.upload_url.isascii() or any(c.isspace() for c in self.upload_url)):
                raise ValueError('upload_url must be HTTPS without credentials/query/fragment')
            _ = u.port
        if self.upload_enabled and (not self.upload_url or not self.token_file):
            raise ValueError('enabled upload requires URL and token_file')


def load_config(path):
    with open(path, encoding='utf-8') as stream:
        raw = stream.read(65537)
    if len(raw) > 65536:
        raise ValueError('configuration too large')
    data = yaml.safe_load(raw)
    if not isinstance(data, dict):
        raise ValueError('configuration must be an object')
    if set(data) - {f.name for f in fields(Config)}:
        raise ValueError('unknown configuration keys')
    return Config(**data)
