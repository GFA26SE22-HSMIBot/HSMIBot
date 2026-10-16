"""Transport-independent ingestion with bounded, sanitized reporting."""

import sqlite3

from robot_gateway.events import InvalidEvent, parse_result
from robot_gateway.store import QueueError


class Ingestor:
    def __init__(self, config, store, log=lambda **_: None):
        self.config, self.store, self.log = config, store, log
        self.accepted = self.rejected = 0

    def accept(self, raw):
        try:
            event = parse_result(raw, self.config)
            if event is None:
                return 'IGNORED'
            added = self.store.ingest(event)
            if added:
                self.accepted += 1
            self.log(event='capture_journaled' if added else 'capture_duplicate',
                     key=event['idempotency_key'], mode=event['mode'])
            return 'ACCEPTED' if added else 'DUPLICATE'
        except (InvalidEvent, QueueError) as exc:
            self.rejected += 1
            self.log(event='ingest_rejected', code=str(exc))
        except (sqlite3.Error, OSError):
            self.rejected += 1
            self.log(event='ingest_rejected', code='persistence_unavailable')
        return 'REJECTED'
