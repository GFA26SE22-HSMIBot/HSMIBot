"""Explicit local deployment settings; no network or execution authority created."""

from dataclasses import dataclass
from decimal import Decimal
import os
from pathlib import Path
import re
import stat
import time

from robot_mqtt_gateway.protocol import Rejected, decode, instant, topics


def private_file(path, limit=16384):
    """Read an operator-owned regular file, never a device/FIFO or symlink."""
    path = Path(path)
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    try:
        info = os.fstat(fd)
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or
                info.st_mode & 0o077 or info.st_size > limit):
            raise Rejected('UNSAFE_PRIVATE_FILE')
        raw = os.read(fd, limit + 1)
        if len(raw) > limit:
            raise Rejected('PRIVATE_FILE_LIMIT')
        return raw
    finally:
        os.close(fd)


@dataclass(frozen=True)
class Config:
    enabled: bool
    broker_host: str
    broker_port: int
    ca_file: str
    username: str
    password_file: str
    client_id: str
    topic_prefix: str
    state_dir: str
    # Wait-only staging/C8 still reviews its expiring evidence file. FULL navigation does not:
    # an existing Pi config may still carry the field, and a new one may omit it.
    authority_review_file: str = None
    transit_margin_seconds: int = 1
    max_records: int = 10000
    max_state_bytes: int = 67108864
    expected_command_ids: list = None
    profile: str = 'wait_only'

    def __post_init__(self):
        if self.profile not in ('wait_only', 'full_navigation'):
            raise Rejected('INVALID_PROFILE')
        if self.profile == 'full_navigation' and self.expected_command_ids is not None:
            raise Rejected('C8_SCOPE_NOT_FULL_NAVIGATION')
        if self.profile == 'wait_only' and self.authority_review_file is None:
            raise Rejected('AUTHORITY_REVIEW_FILE_REQUIRED')
        if type(self.enabled) is not bool or self.broker_port != 8883 or type(self.broker_port) is not int:
            raise Rejected('TLS_PORT_8883_REQUIRED')
        if not isinstance(self.broker_host, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.:-]{0,252}', self.broker_host):
            raise Rejected('INVALID_BROKER_HOST')
        for value in (self.client_id, self.username):
            if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,100}', value):
                raise Rejected('INVALID_CLIENT_IDENTITY')
        paths = [self.ca_file, self.password_file, self.state_dir]
        if self.authority_review_file is not None:
            paths.append(self.authority_review_file)
        for value in paths:
            if not isinstance(value, str) or not Path(value).is_absolute() or '..' in Path(value).parts:
                raise Rejected('ABSOLUTE_PATH_REQUIRED')
        for value, lower, upper in ((self.transit_margin_seconds, 1, 30),
                                     (self.max_records, 1, 100000),
                                     (self.max_state_bytes, 1048576, 1073741824)):
            if type(value) is not int or not lower <= value <= upper:
                raise Rejected('INVALID_RESOURCE_BOUND')
        topics(self.topic_prefix)
        if self.expected_command_ids is not None:
            ids = self.expected_command_ids
            if (not isinstance(ids, list) or len(ids) != 3 or
                    any(type(value) is not int or not 0 < value <= 9223372036854775807 for value in ids)):
                raise Rejected('INVALID_C8_COMMAND_IDS')

    @property
    def namespace(self):
        # Changing broker/topic namespace requires a new explicit journal directory.
        return self.broker_host.lower() + ':' + str(self.broker_port) + '/' + self.topic_prefix

    @classmethod
    def load(cls, filename):
        try:
            return cls(**decode(Path(filename).read_bytes(), limit=16384))
        except (OSError, TypeError):
            raise Rejected('INVALID_CONFIG') from None


class Authority:
    """Expiring evidence of the wait-only contract's external ACL/Backend/DDS preconditions."""

    def __init__(self, config, clock=time.time):
        self.config, self.clock = config, clock
        self.expiry = Decimal(0)

    def load(self):
        cfg = self.config
        if not cfg.enabled:
            raise Rejected('STAGING_DISABLED')
        if cfg.authority_review_file is None:
            raise Rejected('AUTHORITY_REVIEW_REQUIRED')
        try:
            record = decode(private_file(cfg.authority_review_file), limit=16384)
            # Obsolete since the Backend navigation lease was removed; tolerated in existing review files.
            record.pop('backend_navigation_lease_verified', None)
            expected = dict(broker_host=cfg.broker_host, broker_port=cfg.broker_port,
                topic_prefix=cfg.topic_prefix, robot_id='hsmibot', robot_username=cfg.username,
                backend_username='hsmibot-backend-active', single_backend_acl_verified=True,
                retained_messages_disabled=True, canonical_database_preserved=True,
                dds_wait_only_isolation_verified=True)
            if set(record) != set(expected) | {'valid_until'}:
                raise Rejected('AUTHORITY_REVIEW_REQUIRED')
            if any(type(record[key]) is not type(value) or record[key] != value
                   for key, value in expected.items()) or cfg.username == expected['backend_username']:
                raise Rejected('AUTHORITY_REVIEW_MISMATCH')
            expiry = instant(record['valid_until'])
            if not 0 < expiry - Decimal(str(self.clock())) <= 86400:
                raise Rejected('AUTHORITY_REVIEW_EXPIRED_OR_TOO_LONG')
            self.expiry = expiry
        except OSError:
            raise Rejected('AUTHORITY_REVIEW_REQUIRED') from None
        return self

    def permits(self):
        return self.config.enabled and Decimal(str(self.clock())) < self.expiry


class FullAuthority:
    """FULL navigation admission policy: the deployed config itself, with no deadline to renew.

    Every real precondition still applies elsewhere and none is granted here: broker TLS/ACL with a
    single Backend principal, the journal's idempotency, verified localization, the ROS graph checks
    and the motor execution lease. Only an operator-deployed, enabled FULL config is asserted.
    """

    def __init__(self, config):
        self.config = config

    def load(self):
        if self.config.profile != 'full_navigation':
            raise Rejected('FULL_NAVIGATION_PROFILE_REQUIRED')
        if not self.config.enabled:
            raise Rejected('STAGING_DISABLED')
        return self

    def permits(self):
        return self.config.enabled
