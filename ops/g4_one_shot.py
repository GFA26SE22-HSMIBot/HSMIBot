#!/usr/bin/env python3
"""Explicit future G4 window only. Import/help perform no external operations."""
import argparse
import base64
from contextlib import contextmanager
from datetime import datetime, timezone
import hashlib
import http.client
import json
import os
from pathlib import Path
import re
import select
import secrets
import shutil
import signal
import socket
import sqlite3
import ssl
import subprocess
import sys
import time

IMAGE = 'sha256:a9387431a4ee508ecc3850190023279c683b9e03653d123d8ba6286ee23bb545'
HOST = 'thanhnhs-macbook-pro.tailefcec3.ts.net'
OWNER_EMAIL = 'g4-wait-owner@staging.hsmibot.invalid'
REPO = Path('/home/hsmibot/GFA26SE22-HSMIBot')
ROOT = Path('/var/lib/robot-gateway-g4')
PRIVATE = Path('/etc/robot-ops/g4')
MEDIA = Path('/var/lib/robot-gateway-g4-media')
NAME = 'hsmibot-g4-wait-1s'
CONTAINER_ROOT, CONTAINER_PRIVATE, CONTAINER_MEDIA = ROOT, PRIVATE, MEDIA
PREVIOUS_IMAGE = IMAGE
SOURCE_REVISION = None
ATTEMPT = None
DOCKER = ('/usr/bin/docker', '--host', 'unix:///var/run/docker.sock')
ENTRY = '/opt/robot-gateway/staging/gateway-staging-entrypoint.sh'
MAX_PACKET = 65536


class Refused(Exception):
    pass


def require(ok):
    if not ok:
        raise Refused('G4_REFUSED')


def select_attempt(attempt, image, revision=None):
    """Explicit separate host identity; canonical container policy stays fixed."""
    global ROOT, PRIVATE, MEDIA, NAME, IMAGE, SOURCE_REVISION, ATTEMPT
    require(isinstance(attempt, str) and re.fullmatch(r'[a-z][a-z0-9-]{0,31}', attempt))
    require(isinstance(image, str) and re.fullmatch(r'sha256:[0-9a-f]{64}', image))
    require(image not in (PREVIOUS_IMAGE,
        'sha256:854c4f58c3a3a7f8424fbf30e6c4f7ca857851826a4e632d72376c87233d7f93'))
    require(revision is None or re.fullmatch(r'[0-9a-f]{40}', revision))
    ROOT = Path(str(CONTAINER_ROOT) + '-' + attempt)
    PRIVATE = Path(str(CONTAINER_PRIVATE) + '-' + attempt)
    MEDIA = Path(str(CONTAINER_MEDIA) + '-' + attempt)
    NAME = 'hsmibot-g4-wait-1s-' + attempt
    IMAGE, SOURCE_REVISION, ATTEMPT = image, revision, attempt


def unique(pairs):
    obj = {}
    for key, value in pairs:
        require(key not in obj)
        obj[key] = value
    return obj


def decode(raw):
    require(len(raw) <= MAX_PACKET)
    return json.loads(raw, object_pairs_hook=unique,
                      parse_constant=lambda _: require(False))


def encode(obj):
    return (json.dumps(obj, sort_keys=True, separators=(',', ':'), allow_nan=False) + '\n').encode()


def write_new(path, data):
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, 'wb') as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())
    fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def private_file(path, owner=None):
    require(path.is_absolute() and path.resolve(strict=True) == path)
    st = path.stat()
    require(path.is_file() and st.st_uid == (os.geteuid() if owner is None else owner)
            and st.st_nlink == 1 and st.st_mode & 0o777 == 0o600)
    return path


def positive(value):
    return type(value) is int and 0 < value <= 2**63 - 1


def runtime_ids(response, workflow_id=1, task_step_id=1):
    """Never infer runtime identity from workflowId/taskStepId or sequence values."""
    data = response['data']
    require(positive(workflow_id) and positive(task_step_id))
    require(type(data['workflowId']) is int and data['workflowId'] == workflow_id)
    require(type(data['robotId']) is int and data['robotId'] == 1 and data['status'] == 'RUNNING')
    require(positive(data['runId']) and len(data['tasks']) == 1)
    task = data['tasks'][0]
    require(len(task['steps']) == 1)
    step = task['steps'][0]
    require(positive(step['stepRunId']) and type(step['taskStepId']) is int and step['taskStepId'] == task_step_id)
    require(step['stepType'] == 'CONDITION' and step['action'] == 'WAIT' and step['status'] == 'QUEUED')
    require(type(step['attempt']) is int and step['attempt'] == 0)
    return 'workflow-run:' + str(data['runId']), 'step-run:' + str(step['stepRunId'])


def probe_identity(response, workflow_id=1, task_step_id=1):
    runtime_ids(response, workflow_id, task_step_id)
    return dict(runId=response['data']['runId'],
                stepRunId=response['data']['tasks'][0]['steps'][0]['stepRunId'])


def received_ids(packet, run):
    require(set(packet) == {'type', 'run_id', 'runId', 'stepRunId'})
    require(packet['type'] == 'runtime_ids' and packet['run_id'] == run)
    require(positive(packet['runId']) and positive(packet['stepRunId']))
    return 'workflow-run:' + str(packet['runId']), 'step-run:' + str(packet['stepRunId'])


def authorization(run, digest, ids, now):
    return dict(profile='G4_WAIT_1S_ONLY', authorize_realtime=True, authorize_commands=True,
        authorize_agent=True, dds_isolation_reviewed=True, robot_id='hsmibot', run_id=run,
        workflow_id=ids[0], step_id=ids[1], max_executions=1,
        realtime_url='wss://' + HOST + '/api/v1/robot/realtime', config_sha256=digest,
        expires_at=datetime.fromtimestamp(now + 120, timezone.utc).isoformat().replace('+00:00', 'Z'),
        ros_domain_id=200, rmw_implementation='rmw_fastrtps_cpp')


def packet_read(stream, timeout):
    require(timeout > 0)
    with deadline(timeout):
        require(select.select([stream], [], [], timeout)[0])
        raw = stream.readline(MAX_PACKET + 1)
        require(raw and raw.endswith(b'\n'))
        return decode(raw)


def packet_send(stream, obj):
    stream.write(encode(obj))
    stream.flush()


def command(args, timeout=10):
    result = subprocess.run(args, stdin=subprocess.DEVNULL, capture_output=True, timeout=timeout)
    require(result.returncode == 0)
    return result.stdout


def docker(*args, timeout=10):
    return command(DOCKER + args, timeout)


def docker_logs(cid, timeout=5):
    # Docker routes container stderr to its own stderr. Keeping stdout alone
    # silently erased Python failure diagnostics from the previous evidence.
    result = subprocess.run(DOCKER + ('logs', '--timestamps', cid),
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
    require(result.returncode == 0)
    return result.stdout


def container_args():
    return ('--pull=never', '--restart=no', '--stop-signal=SIGTERM', '--stop-timeout=20',
        '--user=1000:1000', '--network=host', '--ipc=private', '--read-only',
        '--tmpfs=/tmp:rw,nosuid,nodev,size=64m', '--cap-drop=ALL', '--security-opt=no-new-privileges',
        '--cpus=0.5', '--pids-limit=128', '--log-driver=json-file',
        '--log-opt=max-size=5m', '--log-opt=max-file=2',
        '--env=ROS_DOMAIN_ID=200', '--env=ROS_LOCALHOST_ONLY=1',
        '--env=RMW_IMPLEMENTATION=rmw_fastrtps_cpp', '--env=ROS_HOME=/tmp/ros',
        '--mount', f'type=bind,source={PRIVATE},target={CONTAINER_PRIVATE},readonly',
        '--mount', f'type=bind,source={ROOT},target={CONTAINER_ROOT}',
        '--mount', f'type=bind,source={MEDIA},target={CONTAINER_MEDIA},readonly')


def invocation(mode, auth):
    return ('--entrypoint', ENTRY, IMAGE, mode, '--authorization', str(auth),
        '--config', str(CONTAINER_PRIVATE / 'gateway.yaml'), '--state-mount', str(CONTAINER_ROOT),
        '--media-mount', str(CONTAINER_MEDIA))


def tls_check(ca):
    context = ssl.create_default_context(cafile=str(ca))
    with socket.create_connection((HOST, 443), timeout=5) as sock:
        with context.wrap_socket(sock, server_hostname=HOST) as tls:
            return dict(host=HOST, tls=tls.version(), peer_certificate_sha256=
                        hashlib.sha256(tls.getpeercert(binary_form=True)).hexdigest())


def revoke_auth():
    path = PRIVATE / 'authorization.json'
    if path.exists() or path.is_symlink():
        require(path.resolve(strict=True) == path and path.is_file())
        st = path.stat()
        require(st.st_uid == 1000 and st.st_nlink == 1)
        path.chmod(0)


def stop_enrolled(cid, run):
    require(re.fullmatch(r'[0-9a-f]{64}', cid))
    owned = decode(docker('inspect', '--format', '{{json .}}', cid, timeout=5))
    require(owned['Name'] == '/' + NAME and owned['Config']['Image'] == IMAGE and
            owned['Config']['Labels'].get('org.hsmibot.g4-enrollment') == run)
    try:
        docker('stop', '--time=20', cid, timeout=25)
    except Exception:
        # A failed/timed-out start may still have reached the daemon. Only this
        # previously enrolled ID may be stopped/killed, never a name or ps match.
        try:
            docker('kill', '--signal=KILL', cid, timeout=5)
        except Exception:
            pass
    state = decode(docker('inspect', '--format', '{{json .State}}', cid, timeout=5))
    require(state['Running'] is False)
    return state


def copied_journal(evidence, ids, run):
    """Call only after confirmed stop. SQLite recovery touches the copy only."""
    target = evidence / 'state-copy'
    shutil.copytree(ROOT / 'state', target, symlinks=True)
    require(not any(p.is_symlink() for p in target.rglob('*')))
    path = target / 'realtime.sqlite3'
    require(path.is_file())
    db = sqlite3.connect(path.as_uri() + '?mode=ro', uri=True)
    db.row_factory = sqlite3.Row
    try:
        db.execute('PRAGMA query_only=ON')
        require(db.execute('PRAGMA integrity_check').fetchone()[0] == 'ok')
        rows = {table: [dict(row) for row in db.execute('SELECT * FROM ' + table)]
                for table in ('inbox', 'executions', 'outbox', 'meta')}
    finally:
        db.close()
    write_new(evidence / 'journal.json', encode(rows))
    commands, executions, events = rows['inbox'], rows['executions'], rows['outbox']
    require(len(commands) == len(executions) == 1)
    cmd = commands[0]
    require(cmd['kind'] == 'step.dispatch' and cmd['workflow'] == ids[0] and cmd['step'] == ids[1]
            and cmd['state'] == 'RESULT_OBSERVED' and cmd['error'] is None)
    require(executions[0] == dict(workflow=ids[0], step=ids[1], command_id=cmd['id']))
    meta = {x['key']: x['value'] for x in rows['meta']}
    require(meta['g4_agent_used'] == cmd['id'])
    binding = decode(meta['g4_binding'])
    require(binding == dict(profile='G4_WAIT_1S_ONLY', run_id=run, workflow_id=ids[0], step_id=ids[1]))
    results = [x for x in events if x['kind'] == 'step.result']
    require(len(results) == 1 and results[0]['correlation'] == cmd['id'] and results[0]['acked'] == 1)
    result = decode(results[0]['payload'])
    require(result == dict(workflow_id=ids[0], step_id=ids[1], status='SUCCEEDED', error=None,
                          output=dict(action='WAIT', duration_seconds=1, reason='DELAY')))
    require(type(result['output']['duration_seconds']) is int)
    require(all(x['acked'] == 1 for x in events) and int(meta['acked']) == int(meta['seq']))
    return dict(status='LOCAL_ACKED_WAIT', workflow_id=ids[0], step_id=ids[1],
                command_id=cmd['id'], result_id=results[0]['id'], stream_id=meta['stream'],
                result_seq=results[0]['seq'], backend_database_verified=False)


def pi_session(reader, writer):
    require(os.geteuid() == 1000 and Path.cwd().resolve() == REPO)
    require(not command(('/usr/bin/git', 'diff', 'HEAD', '--name-only')).strip())
    if SOURCE_REVISION is not None:
        require(command(('/usr/bin/git', 'rev-parse', 'HEAD')).decode().strip() == SOURCE_REVISION)
    for directory in (ROOT, ROOT / 'state', PRIVATE):
        require(directory.resolve(strict=True) == directory and directory.is_dir())
        st = directory.stat()
        require(st.st_uid == 1000 and st.st_mode & 0o777 == 0o700)
    require(MEDIA.resolve(strict=True) == MEDIA and MEDIA.is_dir() and not any(MEDIA.iterdir()))
    require(not MEDIA.stat().st_mode & 0o022)
    for filename in ('gateway.yaml', 'token', 'ca.pem'):
        private_file(PRIVATE / filename, 1000)
    require(not (PRIVATE / 'authorization.json').exists() and not (PRIVATE / 'authorization.json').is_symlink())
    require(not any((ROOT / 'state').iterdir()) and not (ROOT / 'gateway.cid').exists()
            and not (ROOT / 'gateway.cid').is_symlink())
    require(not docker('ps', '-q').strip())
    # O_EXCL is a persistent, host-side enrollment latch. No reset/retry command.
    run = 'g4_' + secrets.token_hex(12)
    write_new(ROOT / 'one-shot.enrolled', encode(dict(run_id=run, enrolled_at=time.time())))
    parent = ROOT / 'evidence'
    if not parent.exists():
        parent.mkdir(mode=0o700)
    require(parent.resolve(strict=True) == parent and parent.stat().st_uid == 1000
            and parent.stat().st_mode & 0o777 == 0o700)
    evidence = parent / run
    evidence.mkdir(mode=0o700)
    cid = None
    live_auth = False
    ids = None
    outcome = dict(status='FAILED_OR_UNCERTAIN', backend_database_verified=False)
    try:
        image = decode(docker('image', 'inspect', '--format', '{{json .}}', IMAGE))
        require(image['Id'] == IMAGE and image['Os'] == 'linux' and image['Architecture'] == 'arm64')
        require(image['Config']['User'] == 'ubuntu' and image['Config']['Cmd'] == ['--help'] and
                image['Config']['Entrypoint'] == ['/opt/robot-gateway/gateway-entrypoint.sh'])
        require(image['Config']['Labels']['org.hsmibot.profile'] == 'G4_WAIT_1S_ONLY')
        if SOURCE_REVISION is not None:
            require(image['Config']['Labels']['org.opencontainers.image.revision'] == SOURCE_REVISION)
        write_new(evidence / 'image.json', encode({k: image[k] for k in ('Id', 'Os', 'Architecture', 'RootFS')}))
        write_new(evidence / 'attempt.json', encode(dict(attempt=ATTEMPT, image=IMAGE,
            source_revision=SOURCE_REVISION, container_name=NAME)))
        write_new(evidence / 'processes-before.txt', command(('/usr/bin/ps', '-eo', 'pid,comm')))
        digest = hashlib.sha256((PRIVATE / 'gateway.yaml').read_bytes()).hexdigest()
        ca_digest = hashlib.sha256((PRIVATE / 'ca.pem').read_bytes()).hexdigest()
        token_info = private_file(PRIVATE / 'token').stat()
        token_stamp = (token_info.st_dev, token_info.st_ino, token_info.st_mtime_ns, token_info.st_size)
        write_new(evidence / 'tls.json', encode(tls_check(PRIVATE / 'ca.pem')))
        preflight = evidence / 'preflight'
        preflight.mkdir(mode=0o700)
        # Verify-only identity never reaches the live authorization mount or --run.
        write_new(preflight / 'authorization.json', encode(authorization(run, digest,
            ('workflow-run:9223372036854775807', 'step-run:9223372036854775807'), time.time())))
        checked = docker('run', '--rm', *container_args(), '--mount',
            f'type=bind,source={preflight},target=/preflight,readonly',
            *invocation('--verify', Path('/preflight/authorization.json')), timeout=30)
        require(b'STAGING_CONFIGURATION_VERIFIED; NOT_STARTED; DDS_BACKEND_UNVERIFIED' in checked)
        write_new(evidence / 'preflight.txt', checked)
        (preflight / 'authorization.json').chmod(0)
        created = docker('create', '--name', NAME, '--label', 'org.hsmibot.g4-enrollment=' + run,
                         '--cidfile', str(ROOT / 'gateway.cid'),
                         *container_args(), *invocation('--run', CONTAINER_PRIVATE / 'authorization.json'))
        cid = created.decode().strip()
        require(re.fullmatch(r'[0-9a-f]{64}', cid) and (ROOT / 'gateway.cid').read_text().strip() == cid)
        packet_send(writer, dict(type='ready', run_id=run, image=IMAGE,
            script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            attempt=ATTEMPT, source_revision=SOURCE_REVISION,
            dds='CONFIGURATION_VERIFIED_RUNTIME_GRAPH_PENDING'))
        begin = packet_read(reader, 120)
        require(begin == dict(type='begin', run_id=run))
        started = time.monotonic()  # Pi clock; independent of Mac/HTTP clock skew.
        write_new(evidence / 'trigger-window.json', encode(dict(wall_time=time.time())))
        packet_send(writer, dict(type='begin_ack', run_id=run, wall_time=time.time()))
        packet = packet_read(reader, 5)
        require(time.monotonic() - started < 5)
        ids = received_ids(packet, run)
        write_new(evidence / 'runtime-ids.json', encode({k: packet[k] for k in ('runId', 'stepRunId')}))
        require(hashlib.sha256((PRIVATE / 'gateway.yaml').read_bytes()).hexdigest() == digest)
        require(hashlib.sha256((PRIVATE / 'ca.pem').read_bytes()).hexdigest() == ca_digest)
        token_info = private_file(PRIVATE / 'token').stat()
        require((token_info.st_dev, token_info.st_ino, token_info.st_mtime_ns, token_info.st_size) == token_stamp)
        require(not docker('ps', '-q').strip() and not any((ROOT / 'state').iterdir()))
        live_auth = True
        write_new(PRIVATE / 'authorization.json', encode(authorization(run, digest, ids, time.time())))
        require(time.monotonic() - started < 5)
        docker('start', cid, timeout=3)  # Exactly one attempt. Never dispatch manually.
        launch_elapsed = time.monotonic() - started
        require(launch_elapsed < 8)
        write_new(evidence / 'launch-timing.json', encode(dict(seconds_since_begin=launch_elapsed,
            maximum_response_seconds=5, maximum_start_seconds=8, backend_arm_seconds=30)))
        online = ready = False
        seen_lines = 0
        while time.monotonic() - started < 25:
            # An SSH disconnect or unexpected extra packet immediately disarms.
            require(not select.select([reader], [], [], 0)[0])
            state = decode(docker('inspect', '--format', '{{json .State}}', cid,
                timeout=min(2, max(0.01, 25 - (time.monotonic() - started)))))
            require(state['Running'] is True and state['OOMKilled'] is False)
            require(time.monotonic() - started < 25)
            logs = docker_logs(cid,
                timeout=min(2, max(0.01, 25 - (time.monotonic() - started))))
            lines = logs.decode(errors='replace').splitlines()
            require(len(lines) >= seen_lines)
            fresh, seen_lines = lines[seen_lines:], len(lines)
            for line in fresh:
                at = line.find('{')
                if at < 0:
                    continue
                try:
                    event = decode(line[at:])
                except (ValueError, Refused):
                    continue
                if event.get('event') == 'realtime_state':
                    if event.get('state') == 'ONLINE':
                        online = True
                    require(event.get('state') not in ('AUTH_BLOCKED', 'DEGRADED', 'BACKOFF'))
                if event.get('event') == 'g4_agent_readiness':
                    require(event.get('run_id') == run and event.get('workflow_id') == ids[0]
                            and event.get('step_id') == ids[1])
                    require(not ready or event.get('ready') is True)
                    ready = event.get('ready') is True
            time.sleep(min(0.25, max(0, 25 - (time.monotonic() - started))))
        require(online and ready)
        outcome['status'] = 'OBSERVATION_COMPLETE'
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        if cid is None and (ROOT / 'gateway.cid').is_file():
            candidate = (ROOT / 'gateway.cid').read_text().strip()
            if re.fullmatch(r'[0-9a-f]{64}', candidate):
                cid = candidate
        stopped = False
        try:
            if live_auth:
                try:
                    revoke_auth()  # Block any delayed start from reading authorization.
                except Exception:
                    pass  # Still stop; the mandatory check below cannot report success.
            if cid:
                state = stop_enrolled(cid, run)
                stopped = True
                write_new(evidence / 'stopped.json', encode(state))
                write_new(evidence / 'runtime.log', docker_logs(cid, timeout=5))
                require(state['OOMKilled'] is False)
                restart = docker('inspect', '--format', '{{.RestartCount}} {{.HostConfig.RestartPolicy.Name}}', cid, timeout=3)
                write_new(evidence / 'restart-policy.txt', restart)
                require(restart.strip() == b'0 no')
        finally:
            if live_auth:
                revoke_auth()
        if stopped and ids:
            local = copied_journal(evidence, ids, run)
            require(outcome['status'] == 'OBSERVATION_COMPLETE')
            outcome = local
        outcome.update(stopped=stopped, evidence=str(evidence), run_id=run)
        write_new(evidence / 'outcome.json', encode(outcome))
        packet_send(writer, dict(type='finished', **outcome))


@contextmanager
def deadline(seconds):
    def expired(signum, frame):
        raise TimeoutError('G4_DEADLINE')
    previous = signal.signal(signal.SIGALRM, expired)
    signal.setitimer(signal.ITIMER_REAL, seconds)
    try:
        yield
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous)


def post_json(path, payload, ca, bearer=None, *, client_type=None):
    """One HTTPS request, no proxy/redirect/retry, no response/header diagnostics."""
    context = ssl.create_default_context(cafile=str(ca))
    conn = http.client.HTTPSConnection(HOST, 443, timeout=5, context=context)
    headers = {'Content-Type': 'application/json'}
    if client_type is not None:
        headers['X-Client-Type'] = client_type
    if bearer:
        headers['Authorization'] = 'Bearer ' + bearer
    try:
        with deadline(5):
            conn.request('POST', path, body=encode(payload), headers=headers)
            response = conn.getresponse()
            body = response.read(MAX_PACKET + 1)
            require(response.status == 200)
            return decode(body)
    finally:
        conn.close()


def owner_login(password_file, ca):
    # Request/response field names must match the reviewed Backend auth contract.
    require(private_file(password_file).stat().st_size <= 4096)
    password = password_file.read_text().removesuffix('\n')
    require(0 < len(password) <= 4096 and '\x00' not in password)
    response = post_json('/api/auth/login', dict(email=OWNER_EMAIL, password=password), ca,
                         client_type='mobile')
    token = response['data']['accessToken']
    check_owner_jwt(token)
    return token


def check_owner_jwt(token):
    require(isinstance(token, str) and token.count('.') == 2)
    payload = token.split('.')[1]
    claims = decode(base64.urlsafe_b64decode(payload + '=' * (-len(payload) % 4)))
    # These are sanity checks on a JWT obtained over authenticated TLS, not a
    # replacement for Backend signature/role verification. Never persist the JWT.
    require(claims['sub'] == '2' and type(claims['exp']) is int and 60 < claims['exp'] - time.time() <= 900)


def mac_session(args):
    require(re.fullmatch(r'[A-Za-z0-9_.@:-]+', args.pi) and not args.pi.startswith('-'))
    require(args.ca_file.resolve(strict=True) == args.ca_file and args.ca_file.is_file())
    require(positive(args.workflow_id) and positive(args.task_step_id))
    args.evidence_dir.mkdir(mode=0o700)  # A fresh Mac attempt, never overwrite.
    token = owner_login(args.password_file, args.ca_file)
    # Only validated fixed-alphabet values enter this remote shell command.
    remote = (f'cd {REPO} && exec /usr/bin/python3 -I -B ops/g4_one_shot.py pi '
        f'--live-approved --dds-isolation-reviewed --attempt {ATTEMPT} '
        f'--image-id {IMAGE} --source-revision {SOURCE_REVISION}')
    ssh = None
    try:
        with (args.evidence_dir / 'ssh.stderr').open('xb') as err:
            ssh = subprocess.Popen(('/usr/bin/ssh', '-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
                '-o', 'ConnectTimeout=5', '-o', 'ServerAliveInterval=2', '-o', 'ServerAliveCountMax=2',
                args.pi, remote), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err)
            ready = packet_read(ssh.stdout, 60)
            require(ready['type'] == 'ready' and ready['image'] == IMAGE and
                    ready['attempt'] == ATTEMPT and ready['source_revision'] == SOURCE_REVISION and
                    ready['script_sha256'] == hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
            run = ready['run_id']
            check_owner_jwt(token)
            write_new(args.evidence_dir / 'pi-ready.json', encode(ready))
            write_new(args.evidence_dir / 'trigger.attempted', encode(dict(run_id=run, time=time.time())))
            sent_wall = time.time()
            packet_send(ssh.stdin, dict(type='begin', run_id=run))
            ack = packet_read(ssh.stdout, 2)
            received_wall = time.time()
            require(set(ack) == {'type', 'run_id', 'wall_time'} and
                    ack['type'] == 'begin_ack' and ack['run_id'] == run and
                    type(ack['wall_time']) in (int, float))
            rtt = received_wall - sent_wall
            require(0 <= rtt <= 1 and abs(ack['wall_time'] - (sent_wall + received_wall) / 2) + rtt / 2 < 1)
            write_new(args.evidence_dir / 'clock-bound.json', encode(dict(round_trip_seconds=rtt,
                worst_case_clock_difference_seconds=abs(ack['wall_time'] - (sent_wall + received_wall) / 2) + rtt / 2)))
            response = post_json('/api/houses/1/robot-realtime/wait-probe',
                dict(workflowId=args.workflow_id), args.ca_file, token)
            ids = runtime_ids(response, args.workflow_id, args.task_step_id)
            identity = probe_identity(response, args.workflow_id, args.task_step_id)
            write_new(args.evidence_dir / 'runtime-ids.json', encode(identity))
            packet_send(ssh.stdin, dict(type='runtime_ids', run_id=run, **identity))
            finished = packet_read(ssh.stdout, 85)
            require(finished['type'] == 'finished' and finished['run_id'] == run)
            write_new(args.evidence_dir / 'pi-outcome.json', encode(finished))
            require(finished['status'] == 'LOCAL_ACKED_WAIT' and finished['stopped'] is True and
                    (finished['workflow_id'], finished['step_id']) == ids)
            ssh.stdin.close()
            require(ssh.wait(timeout=5) == 0)
            print('LOCAL_ACKED_WAIT; STOPPED; BACKEND_DATABASE_UNVERIFIED')
    finally:
        token = None
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        if ssh is not None:
            if not ssh.stdin.closed:
                ssh.stdin.close()  # EOF asks the Pi to stop; no trigger retry.
            if ssh.poll() is None:
                try:
                    ssh.wait(timeout=35)
                except subprocess.TimeoutExpired:
                    ssh.terminate()
                    ssh.wait(timeout=5)
            ssh.stdout.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    pi = sub.add_parser('pi')
    mac = sub.add_parser('mac')
    stop = sub.add_parser('stop')
    for child in (pi, mac):
        child.add_argument('--live-approved', required=True, action='store_true')
        child.add_argument('--dds-isolation-reviewed', required=True, action='store_true')
        child.add_argument('--attempt', required=True)
        child.add_argument('--image-id', required=True)
        child.add_argument('--source-revision', required=True)
    # Bare stop retains the original enrollment's stop-only behavior.
    stop.add_argument('--attempt')
    stop.add_argument('--image-id')
    mac.add_argument('--pi', required=True)
    mac.add_argument('--password-file', required=True, type=Path)
    mac.add_argument('--ca-file', required=True, type=Path)
    mac.add_argument('--evidence-dir', required=True, type=Path)
    mac.add_argument('--workflow-id', required=True, type=int)
    mac.add_argument('--task-step-id', required=True, type=int)
    args = parser.parse_args(argv)
    require(sys.version_info >= (3, 10))
    os.umask(0o077)
    def interrupted(signum, frame):
        raise InterruptedError('G4_STOP_REQUESTED')
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupted)
    try:
        if args.mode != 'stop':
            require(re.fullmatch(r'[0-9a-f]{40}', args.source_revision))
            select_attempt(args.attempt, args.image_id, args.source_revision)
        elif args.attempt is not None or args.image_id is not None:
            select_attempt(args.attempt, args.image_id)
        if args.mode == 'pi':
            pi_session(sys.stdin.buffer, sys.stdout.buffer)
        elif args.mode == 'stop':
            require(os.geteuid() == 1000)
            enrollment = decode(private_file(ROOT / 'one-shot.enrolled').read_bytes())
            cid = private_file(ROOT / 'gateway.cid').read_text().strip()
            try:
                stop_enrolled(cid, enrollment['run_id'])
            finally:
                revoke_auth()
            print('G4_STOP_CONFIRMED; AUTHORIZATION_REVOKED; STATE_RETAINED')
        else:
            mac_session(args)
        return 0
    except Exception:
        # HTTP login responses, headers, passwords and JWTs must never escape.
        print('G4_FAILED_OR_UNCERTAIN; DO_NOT_RETRY; RETAIN_EVIDENCE', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
