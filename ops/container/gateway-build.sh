#!/bin/bash
# Inspection only until a builder-local-only resolution mechanism is reviewed.
set -eo pipefail
if [[ $# == 0 || ( $# == 1 && $1 == --help ) ]]; then
    echo 'GATEWAY_BUILD_NOT_STARTED. Use --preflight/--build --base-image REF --approved-image-id ID --builder NAME. Builds are currently BLOCKED.'
    exit 0
fi
exec /usr/bin/python3 -I -B - "$@" <<'BUILD_PY'
import json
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


def main(argv):
    if not argv or argv == ['--help']:
        print('GATEWAY_BUILD_NOT_STARTED')
        return 0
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
