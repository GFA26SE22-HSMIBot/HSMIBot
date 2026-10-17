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
    result = subprocess.run(DOCKER + args, stdin=subprocess.DEVNULL,
                            capture_output=True, text=True, timeout=5, check=False,
                            env={'PATH': '/usr/bin:/bin', 'HOME': '/nonexistent',
                                 'LANG': 'C', 'LC_ALL': 'C',
                                 'DOCKER_CONFIG': '/nonexistent'})
    require(result.returncode == 0 and len(result.stdout) <= 65536)
    return json.loads(result.stdout, object_pairs_hook=unique) if structured else result.stdout


def builder_record(text):
    # inspect has no documented JSON formatter. Accept only this closed minimal
    # text shape; extra sections/fields or multiple nodes are unsupported, never
    # heuristically searched for reassuring substrings inside labels/options.
    require(isinstance(text, str) and text.endswith('\n') and '\r' not in text)
    require(all(ord(c) >= 32 or c in '\n\t' for c in text))
    sections = [{}, {}]
    section = 0
    saw_nodes = False
    for line in text.splitlines():
        if not line:
            continue
        if line == 'Nodes:':
            require(not saw_nodes)
            saw_nodes, section = True, 1
            continue
        match = re.fullmatch(r'([A-Za-z][A-Za-z ]*):[ \t]+([^\s].*?)', line)
        require(match is not None)
        key, value = match.groups()
        allowed = ({'Name', 'Driver', 'Last Activity'} if section == 0 else
                   {'Name', 'Endpoint', 'Status', 'BuildKit', 'BuildKit version', 'Platforms'})
        require(key in allowed and key not in sections[section])
        sections[section][key] = value
    head, node = sections
    require(saw_nodes and {'Name', 'Driver'} <= head.keys()
            and {'Name', 'Endpoint', 'Status'} <= node.keys())
    return dict(Name=head['Name'], Driver=head['Driver'], Nodes=[node])


def main(argv):
    if not argv or argv == ['--help']:
        print('GATEWAY_BUILD_NOT_STARTED')
        return 0
    require(len(argv) == 7 and argv[0] in ('--preflight', '--build'))
    require(argv[1] == '--base-image' and argv[3] == '--approved-image-id'
            and argv[5] == '--builder')
    require(argv[2] == APPROVED_REF and argv[4] == APPROVED_ID)
    require(re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}', argv[6]) is not None)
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
    require(nodes[0].get('Endpoint') == 'unix:///var/run/docker.sock'
            and nodes[0].get('Status') == 'running')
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
