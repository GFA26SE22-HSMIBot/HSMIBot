"""Read local C8 evidence only, inside its process/filesystem namespace and uid."""

import argparse
import json
from pathlib import Path
import sqlite3
import sys
import traceback

from robot_mqtt_gateway.observation import gateway_exited, inspect_ack, ready_snapshot
from robot_mqtt_gateway.protocol import Rejected, decode


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('ready', 'acked', 'gateway-exited'))
    parser.add_argument('--directory')
    parser.add_argument('--ids', type=int, nargs=3)
    parser.add_argument('--instance')
    parser.add_argument('--namespace')
    parser.add_argument('--metadata-file')
    parser.add_argument('--container-id')
    parser.add_argument('--started-at')
    args = parser.parse_args(argv)
    if args.action == 'gateway-exited':
        if not all((args.metadata_file, args.container_id, args.started_at)):
            parser.error('gateway-exited requires --metadata-file, --container-id, --started-at')
    elif args.directory is None or args.ids is None:
        parser.error('ready/acked require --directory and --ids')
    if args.ids is not None and any(not 0 < value <= 9223372036854775807 for value in args.ids):
        parser.error('positive MQTT v1 integer IDs required')
    if args.action == 'acked' and not args.namespace:
        parser.error('acked requires --namespace')
    try:
        if args.action == 'gateway-exited':
            path = Path(args.metadata_file)
            if path.stat().st_size > 16384:
                raise ValueError('METADATA_TOO_LARGE')
            row = gateway_exited(decode(path.read_bytes(), limit=16384), args.container_id, args.started_at)
            ok = True
        elif args.action == 'ready':
            row = ready_snapshot(args.directory, args.ids, args.instance)
            ok = True
        else:
            row = inspect_ack(args.directory, args.namespace, args.ids)
            ok = row['acked'] and row['result_status'] == 'SUCCEEDED'
        print(json.dumps(row, sort_keys=True))
        return 0 if ok else 2
    except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError,
            OverflowError, sqlite3.Error, Rejected):
        traceback.print_exc(file=sys.stderr)
        print('C8_OBSERVATION_UNVERIFIED; preserve evidence and reconcile', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
