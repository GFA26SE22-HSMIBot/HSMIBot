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
    realtime_enabled: bool = False
    commands_enabled: bool = False
    realtime_url: str = ''
    realtime_token_file: str = ''
    realtime_ca_file: str = ''
    realtime_max_message_bytes: int = 65536
    realtime_max_records: int = 10000
    realtime_max_state_bytes: int = 32 * 1024 * 1024
    realtime_work_queue: int = 64
    realtime_heartbeat_interval: float = 10.0
    realtime_ack_timeout: float = 10.0
    realtime_heartbeat_misses: int = 2
    realtime_connect_timeout: float = 10.0
    realtime_close_timeout: float = 5.0
    realtime_backoff_base: float = 1.0
    realtime_backoff_cap: float = 60.0
    realtime_stable_seconds: float = 60.0
    realtime_event_attempts: int = 5
    realtime_token_poll: float = 1.0
    realtime_command_ttl: float = 30.0
    realtime_clock_skew: float = 30.0
    realtime_ack_retention: float = 86400.0
    map_telemetry_enabled: bool = False
    catalog_sync_enabled: bool = False
    map_id: str = ''
    map_frame: str = 'map'
    map_base_frame: str = 'base_footprint'
    map_topic: str = '/map'
    map_path_topic: str = '/plan'
    map_catalog_file: str = ''
    map_max_cells: int = 1048576
    map_max_path_input: int = 4096
    map_max_path_points: int = 128
    map_trail_points: int = 128
    map_trail_seconds: float = 60.0
    map_trail_distance: float = 0.05
    map_pose_interval: float = 0.5
    map_tf_max_age: float = 2.0
    map_path_max_age: float = 5.0
    map_snapshot_interval: float = 5.0
    map_transport_interval: float = 1.0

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
        self._validate_realtime()
        self._validate_map()

    def _validate_map(self):
        for name in ('map_telemetry_enabled', 'catalog_sync_enabled'):
            if type(getattr(self, name)) is not bool:
                raise ValueError(name + ' must be boolean')
        if self.catalog_sync_enabled and not self.map_telemetry_enabled:
            raise ValueError('catalog sync requires map telemetry')
        if self.map_telemetry_enabled and (not self.realtime_enabled or not self.map_id):
            raise ValueError('map telemetry requires realtime and explicit map_id binding')
        for name in ('map_id', 'map_frame', 'map_base_frame', 'map_topic', 'map_path_topic', 'map_catalog_file'):
            value = getattr(self, name)
            if not isinstance(value, str) or len(value) > 1024 or any(c.isspace() or ord(c) < 32 for c in value):
                raise ValueError(name + ' must be bounded text without whitespace')
            value.encode('utf-8')
        for name in ('map_frame', 'map_base_frame'):
            if not getattr(self, name) or getattr(self, name).startswith('/'):
                raise ValueError('TF frames must be relative nonempty names')
        for name in ('map_topic', 'map_path_topic'):
            if not getattr(self, name).startswith('/'):
                raise ValueError('map topics must be absolute')
        if self.map_catalog_file and (not Path(self.map_catalog_file).is_absolute() or '..' in Path(self.map_catalog_file).parts):
            raise ValueError('catalog file must be absolute without traversal')
        for name, ceiling in (('map_max_cells', 4194304), ('map_max_path_input', 8192),
                              ('map_max_path_points', 128), ('map_trail_points', 128)):
            value = getattr(self, name)
            if type(value) is not int or not 1 <= value <= ceiling:
                raise ValueError(name + ' exceeds map resource bounds')
        if self.map_max_path_points < 2 or self.map_max_path_input < self.map_max_path_points:
            raise ValueError('invalid path sampling bounds')
        for name in ('map_trail_seconds', 'map_pose_interval', 'map_tf_max_age', 'map_path_max_age',
                     'map_snapshot_interval', 'map_transport_interval', 'map_trail_distance'):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 < value <= 3600 or not math.isfinite(value):
                raise ValueError(name + ' must be finite and positive')
        if self.map_pose_interval < 0.5 or self.map_transport_interval < 0.05 or self.map_snapshot_interval < 1:
            raise ValueError('map rates exceed hard limits')

    def _validate_realtime(self):
        for name in ('realtime_enabled', 'commands_enabled'):
            if type(getattr(self, name)) is not bool:
                raise ValueError(name + ' must be boolean')
        for name in ('realtime_url', 'realtime_token_file', 'realtime_ca_file'):
            value = getattr(self, name)
            if not isinstance(value, str) or any(ord(c) <= 32 or ord(c) == 127 for c in value):
                raise ValueError(name + ' must be text without whitespace/control characters')
            try:
                value.encode('utf-8')
            except UnicodeError as exc:
                raise ValueError(name + ' must be UTF-8') from exc
        for name in ('realtime_token_file', 'realtime_ca_file'):
            value = getattr(self, name)
            if value and (not Path(value).is_absolute() or '..' in Path(value).parts):
                raise ValueError(name + ' must be absolute without traversal')
        if self.realtime_url:
            u = urlsplit(self.realtime_url)
            if (u.scheme != 'wss' or not u.hostname or u.username or u.password
                    or u.query or u.fragment or not self.realtime_url.isascii()
                    or (u.port is not None and not 1 <= u.port <= 65535)):
                raise ValueError('realtime_url must be credential-free WSS')
        if self.realtime_enabled and (not self.realtime_url or not self.realtime_token_file):
            raise ValueError('enabled realtime requires URL and credential file')
        if self.commands_enabled and not self.realtime_enabled:
            raise ValueError('commands require enabled realtime')
        for name in ('realtime_max_message_bytes', 'realtime_max_records',
                     'realtime_max_state_bytes', 'realtime_work_queue',
                     'realtime_heartbeat_misses', 'realtime_event_attempts'):
            if type(getattr(self, name)) is not int or getattr(self, name) <= 0:
                raise ValueError(name + ' must be a positive integer')
        for name in ('realtime_heartbeat_interval', 'realtime_ack_timeout',
                     'realtime_connect_timeout', 'realtime_close_timeout',
                     'realtime_backoff_base', 'realtime_backoff_cap',
                     'realtime_stable_seconds', 'realtime_token_poll',
                     'realtime_command_ttl', 'realtime_clock_skew',
                     'realtime_ack_retention'):
            value = getattr(self, name)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not 0 < value <= 10**9 or not math.isfinite(value)):
                raise ValueError(name + ' must be finite and positive')
        if self.realtime_max_message_bytes > 65536 or self.realtime_work_queue > 256:
            raise ValueError('realtime wire/queue hard limits exceeded')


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
