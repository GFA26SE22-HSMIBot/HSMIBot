"""One bounded upload worker; callbacks only validate and journal events."""

import fcntl
import os
import random
import threading

from robot_gateway.media_paths import MediaError, MediaFiles
from robot_gateway.upload_client import UploadError


class Worker:
    def __init__(self, config, store, transport, log=lambda **_: None, rng=random.uniform):
        self.config, self.store, self.transport = config, store, transport
        self.log, self.rng = log, rng
        self.files = MediaFiles(config)
        self.stop_event = threading.Event()
        self.thread = None
        self.lock_fd = None

    def start(self):
        if self.thread is not None:
            raise RuntimeError('worker_already_started')
        self.lock_fd = os.open('worker.lock', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
                               0o600, dir_fd=self.store.dir_fd)
        try:
            fcntl.flock(self.lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.store.recover()
        except BaseException:
            os.close(self.lock_fd)
            self.lock_fd = None
            raise
        self.thread = threading.Thread(target=self._run, name='gateway-upload', daemon=False)
        self.thread.start()

    def _run(self):
        while not self.stop_event.is_set():
            try:
                worked = self.tick()
            except Exception:
                # Avoid exception messages: paths, URLs or server bodies may be private.
                self.log(event='worker_error', code='persistence_or_internal_error')
                # Do not leave claimed jobs silently stalled in a live worker.
                # Health reports worker_alive=false; restart performs recovery.
                self.stop_event.set()
                return
            if not worked:
                self.stop_event.wait(self.config.poll_seconds)

    def tick(self):
        if not self.config.upload_enabled:
            return False
        job = self.store.claim()
        if job is None:
            return False
        key, event = job['key'], job['event']
        try:
            with self.files.open(event) as (stream, checksum, before):
                if not self.store.pin_checksum(key, checksum):
                    raise MediaError('checksum_changed')
                receipt = self.transport.upload(event, stream, checksum)
                self.files.unchanged(stream, before)
            self.store.update(key, 'UPLOADED', receipt=receipt)
            self.log(event='upload_complete', key=key)
        except MediaError as exc:
            self.store.update(key, 'RECONCILIATION_REQUIRED', error=str(exc))
            self.log(event='upload_reconciliation', key=key, code=str(exc))
        except UploadError as exc:
            if exc.retryable and job['attempts'] < self.config.max_attempts:
                cap = min(self.config.backoff_cap,
                          self.config.backoff_base * 2 ** min(job['attempts'] - 1, 30))
                delay = max(self.rng(cap / 2, cap), exc.retry_after)
                self.store.update(key, 'RETRY_WAIT', error=exc.code,
                                  next_at=self.store.clock() + delay)
            else:
                self.store.update(key, 'FAILED', error=exc.code)
            self.log(event='upload_error', key=key, code=exc.code)
        return True

    def close(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join()
            self.thread = None
        if self.lock_fd is not None:
            os.close(self.lock_fd)
            self.lock_fd = None
