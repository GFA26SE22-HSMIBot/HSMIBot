"""Explicit SB-02C, G1 and G4 staging policies. Importing starts nothing."""

import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import ssl
import stat
import subprocess
import sys
import time


PREFIX = Path('/opt/robot-gateway')
PRODUCTION_GUARD_SHA256 = '7268f7c0a781bb35d330ee95862cada44d4f8d4a8fde1af6be04e79fe0c797a7'
AUTH_FIELDS = {'profile', 'authorize_realtime', 'authorize_commands', 'robot_id',
               'realtime_url', 'config_sha256', 'run_id', 'expires_at',
               'ros_domain_id', 'rmw_implementation', 'dds_isolation_reviewed'}
G1_URL = 'wss://thanhnhs-macbook-pro.tailefcec3.ts.net/api/v1/robot/realtime'
G1_STATE = '/var/lib/robot-gateway-g1/state'
G4_STATE = '/var/lib/robot-gateway-g4/state'
G4_AUTH_FIELDS = AUTH_FIELDS | {'authorize_agent', 'workflow_id', 'step_id', 'max_executions'}


class G1RuntimeError(RuntimeError):
    pass


def diagnostic(event, exc=None, *, code=None):
    """Fixed event plus bounded identifiers only; never exception text/locals."""
    fields = [event]
    if exc is not None:
        tb = exc.__traceback__
        while tb is not None and tb.tb_next is not None:
            tb = tb.tb_next
        name = re.sub(r'[^A-Za-z0-9_.-]', '_', type(exc).__name__)[:80]
        location = 'unknown:0'
        if tb is not None:
            filename = re.sub(r'[^A-Za-z0-9_.-]', '_', Path(tb.tb_frame.f_code.co_filename).name)[:80]
            location = f'{filename}:{tb.tb_lineno}'
        fields += ['ERROR_TYPE=' + name, 'ERROR_AT=' + location]
    if code is not None:
        fields.append('EXIT_CODE=' + str(int(code)))
    print('; '.join(fields + ['STATE_PRESERVED']), file=sys.stderr, flush=True)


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


def check_g4_runtime():
    # Import compatibility and immutable files only; no ROS/Agent constructors.
    from robot_gateway.node import GatewayNode
    from robot_gateway.ros_bridge import RealtimeBridge
    from robot_gateway.realtime_store import RealtimeStore
    require(callable(getattr(GatewayNode, 'create_realtime', None)))
    require(all(callable(getattr(RealtimeBridge, key, None)) for key in ('create_store', 'create_session')))
    require(callable(getattr(RealtimeStore, 'admission_error', None)))
    files = ['staging/gateway_g4_policy.py', 'staging/gateway_g4_runtime.py']
    files += ['g4-agent/robot_agent/' + name + '.py' for name in
              ('__init__', 'models', 'dispatcher', 'registry', 'request_pipeline',
               'isolated_wait', 'wait_only_test_node', 'steps/__init__', 'steps/base', 'steps/condition')]
    for name in files:
        path = PREFIX / name
        require(path.resolve(strict=True) == path)
        info = path.stat()
        require(stat.S_ISREG(info.st_mode) and info.st_uid == 0 and not info.st_mode & 0o022)


def validate_policy(mapping, authorization, config_bytes, environment, now, epoch):
    require(isinstance(authorization, dict))
    a = authorization
    g4 = a.get('profile') == 'G4_WAIT_1S_ONLY'
    require(set(a) == (G4_AUTH_FIELDS if g4 else AUTH_FIELDS))
    require(a['profile'] in ('SB02C_WAIT_ONLY', 'G1_CONNECT_ONLY', 'G4_WAIT_1S_ONLY'))
    g1 = a['profile'] == 'G1_CONNECT_ONLY'
    require(all(a[k] is True for k in
                ('authorize_realtime', 'dds_isolation_reviewed')))
    require(a['authorize_commands'] is (False if g1 else True))
    require(isinstance(a['run_id'], str) and re.fullmatch(r'[A-Za-z0-9_-]{1,64}', a['run_id']))
    require(a['config_sha256'] == hashlib.sha256(config_bytes).hexdigest())
    require(60 < epoch(a['expires_at']) - now <= (900 if g1 or g4 else 3600))
    require(type(a['ros_domain_id']) is int and 1 <= a['ros_domain_id'] <= 232)
    require(isinstance(a['rmw_implementation'], str) and
            re.fullmatch(r'rmw_[a-z0-9_]+', a['rmw_implementation']))
    require(environment.get('ROS_DOMAIN_ID') == str(a['ros_domain_id']))
    require(environment.get('RMW_IMPLEMENTATION') == a['rmw_implementation'])
    require(environment.get('ROS_LOCALHOST_ONLY') == ('1' if g1 or g4 else '0'))
    require(all(mapping.get(k) is False for k in
                ('upload_enabled', 'map_telemetry_enabled', 'catalog_sync_enabled')))
    require(mapping.get('realtime_enabled') is True)
    require(mapping.get('commands_enabled') is (False if g1 else True))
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
    if g1 or g4:
        require(mapping['robot_id'] == 'hsmibot' and mapping['realtime_url'] == G1_URL)
        require(mapping['state_dir'] == (G4_STATE if g4 else G1_STATE))
        # Explicit resource bounds, included in the authorized config hash.
        for key, maximum in (('max_jobs', 32), ('max_state_bytes', 4194304),
                             ('realtime_max_records', 128),
                             ('realtime_max_state_bytes', 4194304),
                             ('realtime_work_queue', 4)):
            require(type(mapping.get(key)) is int and 0 < mapping[key] <= maximum)
    if g4:
        require(a['authorize_agent'] is True)
        require(type(a['max_executions']) is int and a['max_executions'] == 1)
        # Backend wire identity uses persisted runs, never definition IDs.
        for key, prefix in (('workflow_id', 'workflow-run:'), ('step_id', 'step-run:')):
            require(isinstance(a[key], str))
            match = re.fullmatch(re.escape(prefix) + r'([1-9][0-9]{0,18})', a[key])
            require(match is not None and int(match[1]) <= 2**63 - 1)
    return mapping


def sealed_config(mapping):
    fd = os.memfd_create('gateway-staging-config', os.MFD_ALLOW_SEALING)
    try:
        data = json.dumps(mapping, allow_nan=False).encode('ascii')
        with os.fdopen(os.dup(fd), 'wb') as stream:
            stream.write(data)
        os.lseek(fd, 0, os.SEEK_SET)
        fcntl.fcntl(fd, fcntl.F_ADD_SEALS, fcntl.F_SEAL_WRITE | fcntl.F_SEAL_GROW |
                    fcntl.F_SEAL_SHRINK | fcntl.F_SEAL_SEAL)
        return fd
    except BaseException:
        os.close(fd)
        raise


def sealed_exec(guard, mapping):
    fd = sealed_config(mapping)
    try:
        os.set_inheritable(fd, True)
        os.execv(str(guard['PYTHON']), [str(guard['PYTHON']), str(guard['EXECUTABLE']),
                                      '--config', f'/proc/self/fd/{fd}'])
    finally:
        os.close(fd)
    raise ValueError('STAGING_EXEC_RETURNED')


def bounded_g1_run(guard, mapping, expires_at):
    return bounded_run(guard, mapping, expires_at)


def bounded_run(guard, mapping, expires_at, g4_bundle=None):
    # Only this staging child is supervised. Never signal/adopt an external process.
    # Persist SQLite/WAL evidence; cleanup means stop/reap, never delete/reset.
    lifetime = expires_at - time.time()
    require(0 < lifetime <= 900)
    deadline = time.monotonic() + lifetime
    profile = 'G4' if g4_bundle is not None else 'G1'
    fd = sealed_config(g4_bundle if g4_bundle is not None else mapping)
    child = None
    previous = {}
    stopping = False

    def interrupted(signum, frame):
        # Do not raise across Popen: the child must be assigned before cleanup.
        nonlocal stopping
        stopping = True

    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous[sig] = signal.signal(sig, interrupted)
        executable = PREFIX / 'staging/gateway_g4_runtime.py' if g4_bundle is not None else guard['EXECUTABLE']
        option = '--bundle' if g4_bundle is not None else '--config'
        child = subprocess.Popen(
            [str(guard['PYTHON']), str(executable), option, f'/proc/self/fd/{fd}'],
            pass_fds=(fd,), start_new_session=True)
        os.close(fd)
        fd = None
        while not stopping:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                print(profile + '_AUTHORIZATION_EXPIRED; STOPPING', flush=True)
                return 124
            try:
                code = child.wait(timeout=min(1, remaining))
                if code != 0:
                    diagnostic(profile + '_CHILD_EXITED', code=code)
                return code
            except subprocess.TimeoutExpired:
                pass
        return 130
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        diagnostic(profile + ('_LAUNCH_FAILED' if child is None else '_SUPERVISION_FAILED'), exc)
        raise G1RuntimeError(profile + '_RUNTIME_FAILED') from exc
    finally:
        # Repeated stop signals cannot interrupt the bounded cleanup.
        for sig in previous:
            signal.signal(sig, signal.SIG_IGN)
        try:
            if child is not None and child.poll() is None:
                try:
                    os.killpg(child.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
                try:
                    child.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(child.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    child.wait(timeout=5)
        except Exception as exc:
            diagnostic(profile + '_CLEANUP_UNCONFIRMED', exc)
            raise G1RuntimeError(profile + '_CLEANUP_UNCONFIRMED') from exc
        finally:
            if fd is not None:
                os.close(fd)
            for sig, handler in previous.items():
                signal.signal(sig, handler)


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
    if authorization['profile'] == 'G1_CONNECT_ONLY':
        # A separate persistent mount, never the production/SB02C state mount.
        require(argv[6] == '/var/lib/robot-gateway-g1')
    if authorization['profile'] == 'G4_WAIT_1S_ONLY':
        require(argv[6] == '/var/lib/robot-gateway-g4')
        check_g4_runtime()
    require(guard['read_mountinfo']() == mountinfo)
    if argv[0] == '--verify':
        print('STAGING_CONFIGURATION_VERIFIED; NOT_STARTED; DDS_BACKEND_UNVERIFIED')
        return 0
    # Recheck authorization lifetime after the bounded verification work.
    validate_policy(mapping, authorization, raw, os.environ, time.time(), epoch)
    if authorization['profile'] == 'G1_CONNECT_ONLY':
        return bounded_g1_run(guard, mapping, epoch(authorization['expires_at']))
    if authorization['profile'] == 'G4_WAIT_1S_ONLY':
        return bounded_run(guard, mapping, epoch(authorization['expires_at']),
            g4_bundle=dict(config=mapping, authorization=authorization, config_text=raw.decode('utf-8')))
    sealed_exec(guard, mapping)


def cli(argv):
    try:
        return main(argv)
    except G1RuntimeError as exc:
        diagnostic('STAGING_RUNTIME_FAILED', exc, code=70)
        return 70
    except Exception as exc:
        diagnostic('STAGING_VERIFICATION_REJECTED; NOT_STARTED', exc, code=64)
        return 64


if __name__ == '__main__':
    sys.exit(cli(sys.argv[1:]))
