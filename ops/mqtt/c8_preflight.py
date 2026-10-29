"""C8 metadata-only status. Never docker exec/start, read secrets or connect MQTT."""

import argparse
import json
import subprocess
import sys

ROS = 'gfa26se22-hsmibot-ros'
BROKER = 'hsmibot-c6-broker-broker-1'
GATEWAY = 'hsmibot-c8-mqtt-gateway'


def assess(records):
    """Metadata suffices to reject startup; it cannot certify a safe live graph."""
    problems = []
    by_name = {row['name'].lstrip('/'): row for row in records}
    ros, broker = by_name.get(ROS), by_name.get(BROKER)
    if not ros:
        problems.append('EXISTING_ROS_CONTAINER_MISSING')
    elif ros['network'] != 'host':
        problems.append('ROS_HOST_NETWORK_REQUIRED')
    if not broker or broker['status'] != 'running' or broker['health'] != 'healthy':
        problems.append('BROKER_NOT_HEALTHY')
    for name, row in by_name.items():
        if row['status'] != 'running':
            continue
        if name == ROS:
            problems.append('ROS_ALREADY_RUNNING_OWNERSHIP_REVIEW_REQUIRED')
        elif name == GATEWAY or any(word in name.lower() for word in ('gateway', 'mock', 'hsmibot-ros', 'hsmibot-g4')):
            problems.append('EXISTING_ROBOT_OR_GATEWAY_OWNER')
    return sorted(set(problems))


def inspect_metadata():
    # Explicit allowlist: no Config.Env, credential contents or evidence/state.
    ids = subprocess.run(['docker', 'ps', '-aq'], check=True, capture_output=True,
                         text=True, timeout=10).stdout.split()
    if not ids:
        return []
    template = ('{"name":{{json .Name}},"status":{{json .State.Status}},'
                '"health":{{if .State.Health}}{{json .State.Health.Status}}{{else}}"none"{{end}},'
                '"network":{{json .HostConfig.NetworkMode}}}')
    output = subprocess.run(['docker', 'inspect', '--format', template, *ids],
                            check=True, capture_output=True, text=True, timeout=15).stdout
    return [json.loads(line) for line in output.splitlines()]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--status', action='store_true', required=True)
    parser.parse_args(argv)
    try:
        problems = assess(inspect_metadata())
    except (OSError, ValueError, KeyError, subprocess.SubprocessError):
        problems = ['DOCKER_METADATA_UNVERIFIED']
    print(json.dumps(dict(phase='C8', blockers=problems,
        live_ready=False, full_ready=False,
        unverified=['ROS_PID1_AND_SOURCE_MOUNTS', 'HOST_PROCESS_AND_MOCK_OWNERSHIP',
                    'DDS_LOOPBACK_COMPATIBILITY_AND_CONTAINMENT', 'TLS_DNS_AND_AUTHORITY',
                    'EXCLUSIVE_PRINCIPALS_AND_BACKEND_DATABASE', 'CLOCK_SYNC',
                    'C8_JOURNAL_CONTINUITY', 'LIVE_AUTHORIZATION']), sort_keys=True))
    # Metadata-only status deliberately never grants execution authority.
    return 2


if __name__ == '__main__':
    sys.exit(main())
