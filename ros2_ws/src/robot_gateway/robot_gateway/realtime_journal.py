"""Single bounded persistence worker, independent of ROS and network I/O."""

from concurrent.futures import Future
import queue
import sqlite3
import threading

from robot_gateway.realtime_store import RealtimeError


class JournalWorker:
    def __init__(self, capacity, fault, log=lambda **_: None):
        self.queue = queue.Queue(maxsize=capacity)
        self.fault, self.log = fault, log
        self.stop = threading.Event()
        self.submission_lock = threading.Lock()
        self.thread = threading.Thread(target=self.run, name='gateway-realtime-journal', daemon=False)
        self.thread.start()

    def submit(self, method, *args):
        future = Future()
        with self.submission_lock:
            if self.stop.is_set():
                future.set_exception(RealtimeError('JOURNAL_STOPPED'))
                return future
            try:
                self.queue.put_nowait((future, method, args))
            except queue.Full:
                self.fault.set()
                future.set_exception(RealtimeError('WORK_QUEUE_FULL'))
        return future

    def run(self):
        while not self.stop.is_set() or not self.queue.empty():
            try:
                future, method, args = self.queue.get(timeout=0.05)
            except queue.Empty:
                continue
            try:
                if future.set_running_or_notify_cancel():
                    try:
                        future.set_result(method(*args))
                    except Exception as exc:
                        if (isinstance(exc, (sqlite3.Error, OSError)) or
                                isinstance(exc, RealtimeError) and exc.code == 'QUEUE_FULL'):
                            self.fault.set()
                            self.log(event='realtime_storage_fault', code='JOURNAL_WRITE_FAILED')
                        future.set_exception(exc)
            finally:
                self.queue.task_done()

    def close(self):
        with self.submission_lock:
            self.stop.set()
        self.thread.join()


