"""Inspect queue counts or journal explicit reconciliation evidence."""

import argparse
import json

from robot_gateway.config import load_config
from robot_gateway.service import Ingestor
from robot_gateway.store import Store


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--discover', action='store_true',
                       help='Record unmatched flat-directory files; never upload them')
    group.add_argument('--event-file',
                       help='Journal a genuine saved StepResult; no identifier inference')
    group.add_argument('--retry-key',
                       help='Explicit retry after repair; preserves checksum and attempt budget')
    options = parser.parse_args(args)
    config = load_config(options.config)
    store = Store(config)
    try:
        if options.discover:
            print(json.dumps({'discovered_candidates': store.discover()}))
        if options.retry_key:
            store.retry(options.retry_key)
            print(json.dumps({'retry': 'QUEUED'}))
        if options.event_file:
            with open(options.event_file, encoding='utf-8') as stream:
                raw = stream.read(config.max_event_bytes + 1)
            result = Ingestor(config, store).accept(raw)
            print(json.dumps({'ingestion': result}))
            if result == 'REJECTED':
                return 1
        print(json.dumps({'queue': store.summary()}, sort_keys=True))
    finally:
        store.close()
    return 0
