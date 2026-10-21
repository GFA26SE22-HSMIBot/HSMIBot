"""Bounded M4 journal worker and publications on the existing ROS executor."""

import queue
import threading
import time

from std_msgs.msg import String

from robot_gateway.realtime_protocol import canonical
from robot_gateway.realtime_session import RealtimeSession
from robot_gateway.realtime_store import RealtimeStore
from robot_gateway.realtime_journal import JournalWorker


class RealtimeBridge:
    def __init__(self, node, config, transport=None):
        self.node, self.config = node, config
        self.store = self.journal = self.session = None
        self.maps = None
        self.subscriptions = []
        self.publishers = []
        self.timer = None
        self.pending = None
        self.fault = threading.Event()
        self.publications = queue.Queue(maxsize=2)
        self.rejected_ros_events = 0
        self.zone_lock = threading.Lock()
        self.zone_pending = None
        self.zone_future = None
        self.next_zone_write = 0
        try:
            self.store = self.create_store(config)
            self.store.acquire()
            self.store.disconnect()  # Recover without replaying any command.
            self.journal = JournalWorker(config.realtime_work_queue, self.fault, node.log)
            self.session = self.create_session(config, self.store, self.journal,
                self.enqueue, self.fault, node.log, transport=transport)
            self.step_publisher = node.create_publisher(String, '/robot_agent/step_request', 10)
            self.cancel_publisher = node.create_publisher(String, '/robot_agent/cancel_request', 10)
            self.publishers = [self.step_publisher, self.cancel_publisher]
            self.subscriptions.append(node.create_subscription(String, '/robot_agent/cancel_result',
                lambda msg: self.observe('cancel.result', msg.data), 100))
            self.subscriptions.append(node.create_subscription(String, '/robot_agent/current_zone',
                lambda msg: self.observe('zone.current', msg.data), 10))
            self.timer = node.create_timer(0.02, self.tick)
            if config.map_telemetry_enabled:
                try:
                    from robot_gateway.map_ros import MapRosBridge
                    self.maps = MapRosBridge(node,config)
                    self.session.extension = self.maps.extension
                except Exception:
                    node.log(event='map_extension_error',code='MAP_INITIALIZATION_FAILED')
            self.session.start()
        except BaseException:
            self.close()
            raise

    def create_store(self, config):
        return RealtimeStore(config)

    def create_session(self, *args, **kwargs):
        return RealtimeSession(*args, **kwargs)

    def enqueue(self, ident):
        try:
            self.publications.put_nowait(ident)
            return True
        except queue.Full:
            return False

    def observe(self, kind, raw):
        if kind == 'zone.current':
            try:
                if len(raw) > self.config.max_event_bytes or len(raw.encode('utf-8')) > self.config.max_event_bytes:
                    raise ValueError('zone too large')
            except (ValueError, UnicodeError):
                self.rejected_ros_events += 1
                return
            with self.zone_lock:
                self.zone_pending = raw
            return
        future = self.journal.submit(self.store.ingest_ros, kind, raw)
        future.add_done_callback(self.journal_done)

    def journal_done(self, result):
        if not result.cancelled() and result.exception() is not None:
            self.rejected_ros_events += 1
            self.node.log(event='realtime_ros_rejected', code='INVALID_OR_UNPERSISTED_EVENT')

    def tick(self):
        if time.monotonic() >= self.next_zone_write and (self.zone_future is None or self.zone_future.done()):
            with self.zone_lock:
                raw, self.zone_pending = self.zone_pending, None
            if raw is not None:
                self.zone_future = self.journal.submit(self.store.ingest_ros, 'zone.current', raw)
                self.zone_future.add_done_callback(self.journal_done)
                self.next_zone_write = time.monotonic() + 1
        if self.pending:
            ident, future = self.pending
            if not future.done():
                return
            self.pending = None
            try:
                row = future.result()
                if not row:
                    return
                with self.session.gate:
                    if (not self.session.permits(row['kind'], row['session']) or
                            row['deadline'] <= self.session.clock()):
                        self.journal.submit(self.store.not_published, ident, 'SESSION_DISARMED')
                        return
                    publisher = self.step_publisher if row['kind'] == 'step.dispatch' else self.cancel_publisher
                    # Intent has already committed. No other thread publishes ROS commands.
                    publisher.publish(String(data=canonical(row['body'])))
                    self.journal.submit(self.store.published, ident)
            except Exception:
                self.fault.set()
                self.journal.submit(self.store.not_published, ident, 'PUBLICATION_UNCERTAIN')
                self.node.log(event='realtime_publication_error', code='DELIVERY_UNCERTAIN')
            return
        try:
            ident = self.publications.get_nowait()
        except queue.Empty:
            return
        # Reads also use the single journal worker; never hold a DB/network wait
        # on the ROS executor. The next timer turn consumes the durable intent.
        with self.session.gate:
            session_id = self.session.session_id if self.session.ready and not self.fault.is_set() else None
        if session_id is None:
            self.journal.submit(self.store.not_published, ident, 'SESSION_DISARMED')
            return
        self.pending = (ident, self.journal.submit(self.store.begin_publish, ident, session_id))

    def health(self):
        result = dict(state=self.session.state, code=self.session.last_error,
                    transport_online=self.session.ready,
                    storage_fault=self.fault.is_set(), rejected_ros_events=self.rejected_ros_events,
                    connections=self.session.connections, reconnects=self.session.reconnects)
        if self.config.map_telemetry_enabled:
            extension = self.maps.extension if self.maps else None
            result['maps'] = dict(worker_alive=bool(extension and extension.thread.is_alive()),
                negotiated=bool(extension and extension.ready),
                code=extension.error if extension else 'MAP_UNAVAILABLE',
                rejected=extension.rejected if extension else 0)
        return result

    def close(self):
        if self.timer is not None:
            self.node.destroy_timer(self.timer)
            self.timer = None
        if self.session is not None:
            self.session.close()
        if self.maps is not None:
            self.maps.close()
            self.maps = None
        if self.journal is not None:
            with self.zone_lock:
                if self.zone_pending is not None:
                    self.journal.submit(self.store.ingest_ros, 'zone.current', self.zone_pending)
                    self.zone_pending = None
            self.journal.close()
        for sub in self.subscriptions:
            self.node.destroy_subscription(sub)
        for publisher in self.publishers:
            self.node.destroy_publisher(publisher)
        self.subscriptions.clear()
        self.publishers.clear()
        if self.store is not None:
            self.store.close()
