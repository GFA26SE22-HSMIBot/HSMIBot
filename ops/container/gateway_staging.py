"""Explicit SB-02C staging policy. Importing this module starts nothing."""

import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import ssl
import stat
import sys
import time


PREFIX = Path('/opt/robot-gateway')
PRODUCTION_GUARD_SHA256 = '7268f7c0a781bb35d330ee95862cada44d4f8d4a8fde1af6be04e79fe0c797a7'
AUTH_FIELDS = {'profile', 'authorize_realtime', 'authorize_commands', 'robot_id',
               'realtime_url', 'config_sha256', 'run_id', 'expires_at',
               'ros_domain_id', 'rmw_implementation', 'dds_isolation_reviewed'}


def require(condition):
    if not condition:
        raise ValueError('STAGING_POLICY_REJECTED')


def production_helpers():
    # Load only the exact reviewed immutable launcher, under a non-main name.
    # Its top level defines helpers/imports; the production main is never called
    # or replaced. In particular its five-flag validator stays unchanged.
    data = (PREFIX / 'gateway-entrypoint.sh').read_bytes()
    require(hashlib.sha256(data).hexdigest() == PRODUCTION_GUARD_SHA256)
    code = data.decode('ascii').split("<<'GATEWAY_PY'\n", 1)[1].rsplit('\nGATEWAY_PY', 1)[0]
    scope = {'__name__': 'reviewed_production_guard'}
    exec(compile(code, str(PREFIX / 'gateway-entrypoint.sh'), 'exec'), scope)
    return scope


def validate_policy(mapping, authorization, config_bytes, environment, now, epoch):
    require(isinstance(authorization, dict) and set(authorization) == AUTH_FIELDS)
    a = authorization
    require(a['profile'] == 'SB02C_WAIT_ONLY')
    require(all(a[k] is True for k in
                ('authorize_realtime', 'authorize_commands', 'dds_isolation_reviewed')))
    require(isinstance(a['run_id'], str) and re.fullmatch(r'[A-Za-z0-9_-]{1,64}', a['run_id']))
    require(a['config_sha256'] == hashlib.sha256(config_bytes).hexdigest())
    require(60 < epoch(a['expires_at']) - now <= 3600)
    require(type(a['ros_domain_id']) is int and 1 <= a['ros_domain_id'] <= 232)
    require(isinstance(a['rmw_implementation'], str) and
            re.fullmatch(r'rmw_[a-z0-9_]+', a['rmw_implementation']))
    require(environment.get('ROS_DOMAIN_ID') == str(a['ros_domain_id']))
    require(environment.get('RMW_IMPLEMENTATION') == a['rmw_implementation'])
    require(environment.get('ROS_LOCALHOST_ONLY') == '0')
    require(all(mapping.get(k) is False for k in
                ('upload_enabled', 'map_telemetry_enabled', 'catalog_sync_enabled')))
    require(all(mapping.get(k) is True for k in ('realtime_enabled', 'commands_enabled')))
    require(mapping.get('robot_id') == a['robot_id'] and bool(a['robot_id']))
    require(mapping.get('realtime_url') == a['realtime_url'] and bool(a['realtime_url']))
    require(all(mapping.get(k) for k in ('state_dir', 'media_root', 'producer_media_root',
                                       'realtime_token_file', 'realtime_ca_file')))
    require(mapping['producer_media_root'] == mapping['media_root'])
    require(all(not mapping.get(k, '') for k in
                ('upload_url', 'token_file', 'ca_file', 'map_id', 'map_catalog_file')))
    for key, maximum in (('realtime_command_ttl', 10), ('realtime_clock_skew', 2),
                         ('realtime_heartbeat_interval', 10), ('realtime_ack_timeout', 10),
                         ('realtime_connect_timeout', 10), ('realtime_close_timeout', 5)):
        value = mapping.get(key)
        require(type(value) in (int, float) and 0 < value <= maximum)
    return mapping


def sealed_exec(guard, mapping):
    fd = os.memfd_create('gateway-sb02c-staging-config', os.MFD_ALLOW_SEALING)
    try:
        data = json.dumps(mapping, allow_nan=False).encode('ascii')
        with os.fdopen(os.dup(fd), 'wb') as stream:
            stream.write(data)
        os.lseek(fd, 0, os.SEEK_SET)
        fcntl.fcntl(fd, fcntl.F_ADD_SEALS, fcntl.F_SEAL_WRITE | fcntl.F_SEAL_GROW |
                    fcntl.F_SEAL_SHRINK | fcntl.F_SEAL_SEAL)
        os.set_inheritable(fd, True)
        os.execv(str(guard['PYTHON']), [str(guard['PYTHON']), str(guard['EXECUTABLE']),
                                      '--config', f'/proc/self/fd/{fd}'])
    finally:
        os.close(fd)
    raise ValueError('STAGING_EXEC_RETURNED')


def main(argv):
    require(len(argv) == 9 and argv[0] in ('--verify', '--run'))
    require(argv[1::2] == ['--authorization', '--config', '--state-mount', '--media-mount'])
    guard = production_helpers()
    guard['check_runtime']()
    read, canonical = guard['ReadOnlySystem']().read, guard['canonical']
    authorization_path, config_path = canonical(argv[2]), canonical(argv[4])
    for path in (authorization_path, config_path):
        info = path.stat()
        require(stat.S_ISREG(info.st_mode) and info.st_uid == os.geteuid()
                and not info.st_mode & 0o022 and info.st_nlink == 1)
    raw = read(config_path, 65536)
    from robot_gateway.config import Config
    from robot_gateway.realtime_protocol import loads, epoch
    from robot_gateway.upload_client import read_token
    mapping = guard['_gateway_mapping'](raw.decode('utf-8'))
    authorization = loads(read(authorization_path, 65536).decode('utf-8'))
    validate_policy(mapping, authorization, raw, os.environ, time.time(), epoch)
    Config(**mapping)  # Real business validation, with no runtime constructor.
    read_token(str(canonical(mapping['realtime_token_file'])))
    ca = canonical(mapping['realtime_ca_file'])
    require(stat.S_ISREG(ca.stat().st_mode))
    ssl.create_default_context(cafile=str(ca))  # Trust validation only; no socket.
    mountinfo = guard['read_mountinfo']()
    guard['validate_storage'](mapping, argv[6], argv[8], mountinfo)
    require(guard['read_mountinfo']() == mountinfo)
    if argv[0] == '--verify':
        print('STAGING_CONFIGURATION_VERIFIED; NOT_STARTED; DDS_BACKEND_UNVERIFIED')
        return 0
    # Recheck authorization lifetime after the bounded verification work.
    validate_policy(mapping, authorization, raw, os.environ, time.time(), epoch)
    sealed_exec(guard, mapping)


if __name__ == '__main__':
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception:
        print('STAGING_VERIFICATION_REJECTED; NOT_STARTED', file=sys.stderr)
        sys.exit(64)
