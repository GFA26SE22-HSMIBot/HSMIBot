#!/bin/bash
# Production remains inspection-only. Staging uses a verified local OCI input.
set -eo pipefail
if [[ $# == 0 || ( $# == 1 && $1 == --help ) ]]; then
    echo 'GATEWAY_BUILD_NOT_STARTED. Use --preflight/--build --base-image REF --approved-image-id ID --builder NAME. Production builds remain blocked. Staging: --preflight-staging/--build-staging with --profile g1/g4 --evidence-dir NEW_ABS_PATH plus the pinned Gateway parent arguments.'
    exit 0
fi
exec /usr/bin/python3 -I -B - "$@" <<'BUILD_PY'
import hashlib
import json
from pathlib import Path
import tarfile
import re
import subprocess
import sys
import tempfile

APPROVED_ID = 'sha256:1f21a927b827d0604fe841416ffce3b4c53f05ff858cd68a13fd6ea3c2190eae'
# Independently supplied approval records; never derive REF from APPROVED_ID.
APPROVED_REF = 'gfa26se22-hsmibot-humble@sha256:1f21a927b827d0604fe841416ffce3b4c53f05ff858cd68a13fd6ea3c2190eae'
DOCKER = ('/usr/bin/docker', '--host', 'unix:///var/run/docker.sock')
IMAGE_FORMAT = '{"Id":{{json .Id}},"RepoDigests":{{json .RepoDigests}},"Os":{{json .Os}},"Architecture":{{json .Architecture}}}'
STORE_FORMAT = '{"OSType":{{json .OSType}},"Architecture":{{json .Architecture}},"Driver":{{json .Driver}},"DriverStatus":{{json .DriverStatus}}}'


class Rejected(Exception):
    pass


def require(condition):
    if not condition:
        raise Rejected


def unique(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result)
        result[key] = value
    return result


def query(args, structured=True):
    # Only fixed read-only subcommands reach this boundary. No plugin bootstrap,
    # build, pull, load, tag, registry query, context switch, or shell invocation.
    require(args[:2] in (('image', 'inspect'), ('buildx', 'inspect')) or args[0] == 'info')
    env = {'PATH': '/usr/bin:/bin', 'HOME': '/nonexistent',
           'LANG': 'C', 'LC_ALL': 'C', 'DOCKER_CONFIG': '/nonexistent'}
    # Buildx initializes client-side state even for inspect. Give it an empty,
    # private disposable config rather than inheriting credentials or writing
    # the user's Docker config. No daemon/builder initialization is requested.
    with tempfile.TemporaryDirectory(prefix='gateway-build-inspect-', dir='/tmp') as config:
        if args[:2] == ('buildx', 'inspect'):
            env['DOCKER_CONFIG'] = config
        result = subprocess.run(DOCKER + args, stdin=subprocess.DEVNULL,
                                capture_output=True, text=True, timeout=5, check=False, env=env)
    require(result.returncode == 0 and len(result.stdout) <= 65536)
    return json.loads(result.stdout, object_pairs_hook=unique) if structured else result.stdout


def builder_record(text):
    # Parse identity only from unindented header/node fields. Indented Features,
    # Labels and GC metadata cannot supply or override a missing identity field.
    require(isinstance(text, str) and text.endswith('\n') and '\r' not in text)
    require(all((ord(c) >= 32 and ord(c) != 127) or c in '\n\t' for c in text))
    head, node = {}, {}
    header_keys = {'Name', 'Driver', 'Last Activity'}
    node_keys = {'Name', 'Endpoint', 'Status', 'BuildKit', 'Platforms'}
    reserved = {key.lower() for key in header_keys | node_keys |
                {'BuildKit version', 'Error', 'Errors', 'Nodes', 'Features', 'Labels'}}
    state = 'header'
    metadata_sections, metadata_keys = set(), set()
    for line in text.splitlines():
        if not line:
            continue
        if line == 'Nodes:':
            require(state == 'header' and {'Name', 'Driver'} <= head.keys())
            state = 'node'
            continue
        if line in ('Features:', 'Labels:') or re.fullmatch(r'GC Policy rule#[0-9]+:', line):
            require(state != 'header' and node_keys <= node.keys())
            require(line not in metadata_sections)
            metadata_sections.add(line)
            metadata_keys = set()
            state = 'metadata'
            continue
        indented = line.startswith((' ', '\t'))
        require(indented == (state == 'metadata'))
        match = re.fullmatch(r'([A-Za-z][A-Za-z0-9_. /()-]*):[ \t]+(\S.*?)', line.lstrip(' \t'))
        require(match is not None)
        key, value = match.groups()
        require(key == key.rstrip())
        if state == 'metadata':
            require(key.lower() not in reserved and key not in metadata_keys)
            metadata_keys.add(key)
            continue
        key = 'BuildKit' if key == 'BuildKit version' else key
        record = head if state == 'header' else node
        allowed = header_keys if state == 'header' else node_keys
        # Additional scalar fields are evidence only. Reserved identity fields in
        # the wrong section, aliases, duplicates and errors always reject.
        require(key not in record and (key in allowed or key.lower() not in reserved))
        record[key] = value
    require(state != 'header' and {'Name', 'Driver'} <= head.keys() and node_keys <= node.keys())
    require(re.fullmatch(r'v?[0-9]+\.[0-9]+\.[0-9]+(?:[-+][0-9A-Za-z.-]+)?', node['BuildKit']))
    return dict(Name=head['Name'], Driver=head['Driver'], Nodes=[node])


GATEWAY_ID = 'sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31'
GATEWAY_REF = 'gfa26se22-hsmibot-gateway@' + GATEWAY_ID


def verify_layout(layout):
    """Hash the complete OCI graph rooted at the independently pinned manifest."""
    def blob(descriptor):
        digest = descriptor['digest']
        require(re.fullmatch(r'sha256:[0-9a-f]{64}', digest) is not None)
        path = layout / 'blobs/sha256' / digest[7:]
        require(path.is_file() and not path.is_symlink())
        require(path.stat().st_size == descriptor['size'])
        with path.open('rb') as stream:
            hasher = hashlib.sha256()
            while data := stream.read(1048576):
                hasher.update(data)
        require('sha256:' + hasher.hexdigest() == digest)
        return path
    require(json.loads((layout / 'oci-layout').read_text()) == {'imageLayoutVersion': '1.0.0'})
    index = json.loads((layout / 'index.json').read_text(), object_pairs_hook=unique)
    require(index['schemaVersion'] == 2 and len(index['manifests']) == 1)
    descriptor = index['manifests'][0]
    # This approved Docker 29/containerd image ID is the OCI manifest digest.
    require(descriptor['digest'] == GATEWAY_ID)
    manifest = json.loads(blob(descriptor).read_text(), object_pairs_hook=unique)
    require(manifest['schemaVersion'] == 2)
    config = json.loads(blob(manifest['config']).read_text(), object_pairs_hook=unique)
    require(config['os'] == 'linux' and config['architecture'] == 'arm64')
    require(len(config['rootfs']['diff_ids']) == len(manifest['layers']))
    for layer in manifest['layers']:
        blob(layer)
    return descriptor['digest']


def staging_main(argv):
    require(len(argv) == 11 and argv[1::2] ==
            ['--base-image', '--approved-image-id', '--builder', '--profile', '--evidence-dir'])
    require(argv[2] == GATEWAY_REF and argv[4] == GATEWAY_ID and argv[6] == 'default')
    require(argv[8] in ('g1', 'g4'))
    evidence = Path(argv[10])
    require(evidence.is_absolute() and not evidence.exists() and not evidence.is_symlink())
    require(str(evidence.resolve()) == str(evidence))
    root = Path.cwd().resolve()
    require((root / 'ops/container/gateway-build.sh').is_file())
    image = query(('image', 'inspect', GATEWAY_REF, '--format', IMAGE_FORMAT))
    require(image['Id'] == GATEWAY_ID and image['Os'] == 'linux' and image['Architecture'] == 'arm64')
    require(GATEWAY_REF in image['RepoDigests'])
    builder = builder_record(query(('buildx', 'inspect', 'default'), structured=False))
    node = builder['Nodes'][0]
    require(builder['Name'] == 'default' and builder['Driver'] == 'docker' and
            node['Name'] == node['Endpoint'] == 'default' and node['Status'] == 'running' and
            node['Platforms'] == 'linux/arm64')
    store = query(('info', '--format', STORE_FORMAT))
    require(store['OSType'] == 'linux' and store['Architecture'] in ('arm64', 'aarch64') and
            store['Driver'] in ('overlay2', 'overlayfs') and isinstance(store['DriverStatus'], list))
    env = {'PATH': '/usr/bin:/bin', 'HOME': '/nonexistent', 'LANG': 'C', 'LC_ALL': 'C'}
    def git(*args):
        return subprocess.check_output(('/usr/bin/git', *args), cwd=root, env=env).decode().strip()
    # Snapshot committed sources only. Untracked files (including private data)
    # never enter the build context; do not silently build a dirty source tree.
    require(not git('diff', 'HEAD', '--name-only'))
    revision = git('rev-parse', 'HEAD')
    require(re.fullmatch(r'[0-9a-f]{40}', revision) is not None)
    evidence.mkdir(mode=0o700)
    (evidence / 'preflight.json').write_text(json.dumps(dict(parent=image, builder=builder,
        store=store, revision=revision, profile=argv[8]), indent=2) + '\n')
    # /tmp can be RAM-backed and smaller than this parent. share/ is ignored and
    # resides on the workspace filesystem; all temporary OCI blobs are removed.
    with tempfile.TemporaryDirectory(prefix='gateway-staging-build-', dir=root / 'share') as work:
        work = Path(work)
        config = work / 'docker-config'
        config.mkdir(mode=0o700)
        env['DOCKER_CONFIG'] = str(config)
        layout, context = work / 'parent', work / 'context'
        layout.mkdir()
        context.mkdir()
        with (work / 'source.tar').open('wb') as stream:
            subprocess.run(('/usr/bin/git', 'archive', revision, 'docker', 'ops/container',
                'ros2_ws/src/robot_gateway', 'ros2_ws/src/robot_agent'), cwd=root, env=env,
                stdout=stream, check=True)
        with tarfile.open(work / 'source.tar') as archive:
            archive.extractall(context, filter='data')
        # Docker 29/containerd exports a self-contained OCI layout. Accept only
        # regular OCI blobs/metadata; never extract arbitrary paths or links.
        with (evidence / 'save.log').open('w') as log:
            proc = subprocess.Popen(DOCKER + ('image', 'save', GATEWAY_ID), env=env,
                                    stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=log)
            try:
                with tarfile.open(fileobj=proc.stdout, mode='r|') as archive:
                    seen = set()
                    for item in archive:
                        require(item.name not in seen)
                        seen.add(item.name)
                        if item.isdir():
                            require(item.name.rstrip('/') in ('blobs', 'blobs/sha256'))
                            continue
                        require(item.isfile() and (item.name in ('index.json', 'manifest.json', 'oci-layout') or
                                re.fullmatch(r'blobs/sha256/[0-9a-f]{64}', item.name)))
                        target = layout / item.name
                        target.parent.mkdir(parents=True, exist_ok=True)
                        with archive.extractfile(item) as source, target.open('xb') as dest:
                            while data := source.read(1048576):
                                dest.write(data)
                require(proc.wait(timeout=30) == 0)
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait(timeout=10)
                proc.stdout.close()
        digest = verify_layout(layout)
        (evidence / 'parent-manifest.digest').write_text(digest + '\n')
        # Enforced by BuildKit before source resolution, including frontend
        # images. OCI comes from a local session; RUN is separately network=none.
        policy = {'rules': [{'action': 'DENY', 'selector': {'identifier': scheme + '*'}}
                  for scheme in ('docker-image://', 'docker-image+blob://', 'http://', 'https://', 'git://')]}
        policy_path = evidence / 'source-policy.json'
        policy_path.write_text(json.dumps(policy, indent=2) + '\n')
        env['EXPERIMENTAL_BUILDKIT_SOURCE_POLICY'] = str(policy_path)
        base = DOCKER + ('buildx', 'build', '--builder', 'default', '--platform', 'linux/arm64',
                        '--network=none', '--pull=false', '--progress=plain')
        deny = work / 'deny.Dockerfile'
        deny.write_text('FROM gateway-staging-forbidden-source:never\n')
        with (evidence / 'policy-negative.log').open('w+') as log:
            denied = subprocess.run(base + ('--file', str(deny), '--output=type=cacheonly', str(context)),
                                    env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=log, timeout=60)
            log.seek(0)
            require(denied.returncode != 0 and 'denied by policy' in log.read())
        tag = 'gfa26se22-hsmibot-gateway:' + argv[8] + '-staging-' + revision[:12]
        recipe = 'robot-gateway-staging.Dockerfile' if argv[8] == 'g1' else 'robot-gateway-g4-staging.Dockerfile'
        command = base + ('--build-context', GATEWAY_REF + '=oci-layout://' + str(layout) + '@' + digest,
            '--build-arg', 'GATEWAY_PRODUCTION_IMAGE=' + GATEWAY_REF,
            '--build-arg', 'STAGING_SOURCE_REVISION=' + revision,
            '--metadata-file', str(evidence / 'metadata.json'), '--file', str(context / 'docker' / recipe))
        if argv[0] == '--preflight-staging':
            command += ('--check',)
        else:
            # Refuse any overwrite, even a previously built staging tag.
            exists = subprocess.run(DOCKER + ('image', 'inspect', tag), env=env,
                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            require(exists.returncode != 0)
            command += ('--tag', tag, '--load')
        with (evidence / 'build.log').open('w') as log:
            result = subprocess.run(command + (str(context),), env=env, stdin=subprocess.DEVNULL,
                                    stdout=log, stderr=log, timeout=900)
        require(result.returncode == 0)
        if argv[0] == '--build-staging':
            built = query(('image', 'inspect', tag, '--format', IMAGE_FORMAT))
            require(built['Os'] == 'linux' and built['Architecture'] == 'arm64' and
                    re.fullmatch(r'sha256:[0-9a-f]{64}', built['Id']))
            (evidence / 'image.json').write_text(json.dumps(dict(tag=tag, **built), indent=2) + '\n')
        print('STAGING_LOCAL_OCI_VERIFIED; ' + ('BUILT ' + tag if argv[0] == '--build-staging' else 'NOT_BUILT'))
    return 0


def main(argv):
    if not argv or argv == ['--help']:
        print('GATEWAY_BUILD_NOT_STARTED')
        return 0
    if argv[0] in ('--preflight-staging', '--build-staging'):
        return staging_main(argv)
    require(len(argv) == 7 and argv[0] in ('--preflight', '--build'))
    require(argv[1] == '--base-image' and argv[3] == '--approved-image-id'
            and argv[5] == '--builder')
    require(argv[2] == APPROVED_REF and argv[4] == APPROVED_ID)
    require(argv[6] == 'default')
    image = query(('image', 'inspect', argv[2], '--format', IMAGE_FORMAT))
    require(isinstance(image, dict) and image.get('Id') == APPROVED_ID)
    require(image.get('Os') == 'linux' and image.get('Architecture') == 'arm64')
    digests = image.get('RepoDigests')
    require(isinstance(digests, list) and APPROVED_REF in digests
            and all(isinstance(item, str) for item in digests))
    builder = builder_record(query(('buildx', 'inspect', argv[6]), structured=False))
    require(isinstance(builder, dict) and builder.get('Name') == argv[6])
    require(builder.get('Driver') == 'docker')
    nodes = builder.get('Nodes')
    require(isinstance(nodes, list) and len(nodes) == 1 and isinstance(nodes[0], dict))
    # With DOCKER_CONFIG isolated and --host pinned above, the docker driver's
    # "default" endpoint refers to this local daemon, not an inherited context.
    require(nodes[0].get('Name') == 'default' and nodes[0].get('Endpoint') == 'default'
            and nodes[0].get('Status') == 'running'
            and nodes[0].get('Platforms') == 'linux/arm64')
    store = query(('info', '--format', STORE_FORMAT))
    require(isinstance(store, dict) and store.get('OSType') == 'linux'
            and store.get('Architecture') in ('aarch64', 'arm64'))
    require(store.get('Driver') in ('overlay2', 'overlayfs')
            and isinstance(store.get('DriverStatus'), list))
    # Daemon image inspect does not prove this builder can resolve FROM locally.
    # Neither --pull=false nor --network=none establishes a resolver prohibition.
    # No reviewed local immutable input exists here, even for the docker driver.
    # Deliberately provide NO build invocation or successful-preflight path.
    print('GATEWAY_BUILD_BLOCKED; BUILDER_LOCAL_ONLY_UNPROVEN; NOT_BUILT')
    return 2


if __name__ == '__main__':
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception:
        print('GATEWAY_BUILD_PREFLIGHT_REJECTED; NOT_BUILT', file=sys.stderr)
        sys.exit(2)
BUILD_PY
