"""Continuous environment monitor tests; no ROS, MQTT or device access."""

import json
from pathlib import Path
from types import ModuleType, SimpleNamespace
import sys
import tempfile
import threading
import time

import pytest

from robot_agent.adapters.environment import EnvironmentSample
from robot_agent.environment_monitor import (
    EnvironmentReader, PublishGate, SerialOwnerLock, shutdown_runtime, stop_reader)
from robot_agent.environment_topic import LatestEnvironmentBuffer, RosEnvironmentAdapter, decode_sample, encode_sample


def sample(temperature=27.4, humidity=61.0):
    return EnvironmentSample(213, 198, temperature, humidity, 2000)


def test_topic_round_trip_and_per_sensor_null():
    value = decode_sample(encode_sample(sample(None, None)))
    assert value == sample(None, None)
    assert decode_sample(encode_sample(None)) is None


def test_topic_round_trip_battery_voltage():
    original = EnvironmentSample(213, 198, 27.4, 61.0, 2000, battery_millivolts=14800)
    assert decode_sample(encode_sample(original)) == original


def test_depth_one_buffer_drops_oldest_and_returns_latest():
    buffer = LatestEnvironmentBuffer()
    buffer.update(encode_sample(EnvironmentSample(1, 2, 3.0, 4.0, 1)))
    buffer.update(encode_sample(EnvironmentSample(9, 8, 7.0, 6.0, 2)))
    value, generation = buffer.read()
    assert (value.mq2_raw, value.uptime_ms, generation) == (9, 2, 2)
    assert len(buffer._items) == 1


def test_ros_topic_subscriber_supplies_workflow_adapter(monkeypatch):
    class FakeNode:
        def create_subscription(self, message_type, topic, callback, depth):
            assert (topic, depth) == ('/environment/telemetry', 1)
            self.callback = callback
            return object()

        def destroy_subscription(self, subscription):
            self.destroyed = subscription

    std_msgs, messages = ModuleType('std_msgs'), ModuleType('std_msgs.msg')
    messages.String = type('String', (), {})
    monkeypatch.setitem(sys.modules, 'std_msgs', std_msgs)
    monkeypatch.setitem(sys.modules, 'std_msgs.msg', messages)
    node = FakeNode()
    adapter = RosEnvironmentAdapter(node)
    node.callback(SimpleNamespace(data=encode_sample(sample())))
    assert adapter.read_sample() == sample()
    subscription = adapter._subscription
    adapter.close()
    assert node.destroyed is subscription


def test_invalid_or_unavailable_topic_never_looks_healthy():
    buffer = LatestEnvironmentBuffer()
    for raw in ('{', json.dumps({'available': False})):
        buffer.update(raw)
        with pytest.raises(RuntimeError, match='unavailable'):
            buffer.read()


def test_duplicate_serial_owner_is_rejected_and_released():
    with tempfile.TemporaryDirectory() as directory:
        path = str(Path(directory) / 'owner.lock')
        first, second = SerialOwnerLock(path), SerialOwnerLock(path)
        first.acquire()
        with pytest.raises(RuntimeError, match='another environment serial owner'):
            second.acquire()
        first.close()
        second.acquire()
        second.close()


def test_serial_owner_refuses_symlink_lock():
    with tempfile.TemporaryDirectory() as directory:
        target = Path(directory) / 'target'
        target.write_text('unchanged')
        link = Path(directory) / 'owner.lock'
        link.symlink_to(target)
        with pytest.raises(RuntimeError, match='lock unavailable'):
            SerialOwnerLock(str(link)).acquire()
        assert target.read_text() == 'unchanged'


def test_serial_disconnect_publishes_unavailable_then_reconnects():
    stop = threading.Event()

    class Adapter:
        def __init__(self):
            self.calls = self.closes = 0

        def read_sample(self):
            self.calls += 1
            if self.calls == 1:
                raise RuntimeError('disconnected')
            return sample()

        def close(self):
            self.closes += 1

    published = []

    def publish(raw):
        published.append(json.loads(raw))
        if len(published) == 2:
            stop.set()

    adapter = Adapter()
    EnvironmentReader(adapter, publish, stop, sleep=lambda _: None).run()
    assert published[0] == {'available': False}
    assert published[1]['available'] is True
    assert adapter.closes >= 2


def test_dht_failure_is_null_not_zero_or_cached():
    failed = json.loads(encode_sample(sample(None, None)))
    assert failed['temperatureC'] is None
    assert failed['humidityPct'] is None


@pytest.mark.parametrize('raw', [
    {'mq2_raw': 65536, 'mq135_raw': 1, 'temperature_c': 20, 'humidity_pct': 50, 'uptime_ms': 1},
    {'mq2_raw': 1, 'mq135_raw': 2, 'temperature_c': 151, 'humidity_pct': 50, 'uptime_ms': 1},
    {'mq2_raw': 1, 'mq135_raw': 2, 'temperature_c': 20, 'humidity_pct': 101, 'uptime_ms': 1},
])
def test_out_of_range_serial_values_are_rejected(raw):
    from robot_agent.adapters.serial_environment import SerialEnvironmentAdapter
    with pytest.raises(ValueError):
        SerialEnvironmentAdapter.parse_payload(raw)


# ---- ENV-06B Fix 2: serial ownership outlives the reader, never the other way round ----


class BlockingAdapter:
    """A fake serial port whose read blocks until released, like a real pyserial read."""

    def __init__(self):
        self.entered = threading.Event()
        self.release = threading.Event()
        self.closed = threading.Event()
        self.reads = 0

    def read_sample(self):
        self.reads += 1
        self.entered.set()
        self.release.wait(5.0)
        return sample()

    def close(self):
        self.closed.set()


def test_stop_reader_is_false_while_a_read_still_blocks_and_the_port_is_open():
    stop = threading.Event()
    adapter = BlockingAdapter()
    reader = EnvironmentReader(adapter, lambda raw: stop.set(), stop)
    worker = threading.Thread(target=reader.run, daemon=True)
    worker.start()
    assert adapter.entered.wait(5.0), 'the reader must be inside the blocking read'
    stop.set()
    # The lock must NOT be released here: the worker still owns the port.
    assert stop_reader(worker, reader, 0.2) is False
    assert not reader.released.is_set()
    assert not adapter.closed.is_set()
    adapter.release.set()
    assert stop_reader(worker, reader, 5.0) is True
    assert adapter.closed.is_set(), 'the port is closed before ownership is released'
    assert reader.released.is_set()


def test_a_blocked_reader_keeps_the_owner_lock_held_so_no_second_reader_can_start():
    with tempfile.TemporaryDirectory() as directory:
        path = str(Path(directory) / 'owner.lock')
        owner = SerialOwnerLock(path).acquire()
        stop = threading.Event()
        adapter = BlockingAdapter()
        reader = EnvironmentReader(adapter, lambda raw: stop.set(), stop)
        worker = threading.Thread(target=reader.run, daemon=True)
        worker.start()
        assert adapter.entered.wait(5.0)
        stop.set()
        released = stop_reader(worker, reader, 0.2)
        assert released is False
        if released:  # pragma: no cover - the buggy ordering this test exists to prevent
            owner.close()
        # Fail-closed: ownership is still held, so a competing reader is still refused.
        assert owner.held()
        with pytest.raises(RuntimeError, match='another environment serial owner'):
            SerialOwnerLock(path).acquire()
        adapter.release.set()
        assert stop_reader(worker, reader, 5.0) is True
        owner.close()
        assert not owner.held()
        SerialOwnerLock(path).acquire().close()


def test_the_same_process_cannot_acquire_the_owner_lock_twice():
    with tempfile.TemporaryDirectory() as directory:
        path = str(Path(directory) / 'owner.lock')
        owner = SerialOwnerLock(path).acquire()
        with pytest.raises(RuntimeError, match='already held by this process'):
            owner.acquire()
        assert owner.held()
        owner.close()
        # Repeated startup of the same monitor object stays possible after a clean release.
        owner.acquire()
        assert owner.held()
        owner.close()


def test_repeated_startup_and_reconnect_never_leave_the_port_open():
    for _ in range(3):
        stop = threading.Event()

        class Flaky:
            def __init__(self):
                self.calls = self.closes = 0

            def read_sample(self):
                self.calls += 1
                if self.calls < 3:
                    raise OSError('serial dropped')
                return sample()

            def close(self):
                self.closes += 1

        adapter = Flaky()
        published = []

        def publish(raw):
            published.append(json.loads(raw))
            if len(published) == 2:
                stop.set()

        reader = EnvironmentReader(adapter, publish, stop, sleep=lambda _: None)
        reader.run()
        assert reader.released.is_set()
        assert adapter.closes >= 1
        assert published[0] == {'available': False}
        assert published[-1]['available'] is True


def test_the_port_is_closed_and_ownership_released_even_if_publishing_raises():
    stop = threading.Event()

    class Adapter:
        def __init__(self):
            self.closed = False

        def read_sample(self):
            return sample()

        def close(self):
            self.closed = True

    adapter = Adapter()

    def publish(raw):
        raise MemoryError('publisher gone')

    reader = EnvironmentReader(adapter, publish, stop)
    with pytest.raises(MemoryError):
        reader.run()
    assert adapter.closed
    assert reader.released.is_set()


class FakePublisher:
    """A ROS publisher that raises like a destroyed handle once the node is destroyed."""

    def __init__(self):
        self.destroyed = False
        self.published = []

    def publish(self, raw):
        if self.destroyed:
            raise RuntimeError('cannot use Destroyable because destruction was requested')
        self.published.append(raw)


class FakeNode:
    def __init__(self, publisher):
        self.publisher = publisher
        self.destroys = 0

    def destroy_node(self):
        self.publisher.destroyed = True
        self.destroys += 1


class FakeRos:
    """rclpy stand-in whose second shutdown fails exactly as rcl does."""

    def __init__(self, alive=True):
        self.alive = alive
        self.shutdowns = 0

    def ok(self):
        return self.alive

    def shutdown(self):
        if not self.alive:
            raise RuntimeError('rcl_shutdown already called on the given context')
        self.alive = False
        self.shutdowns += 1


def test_publish_gate_waits_for_an_in_flight_publish_then_blocks_later_ones():
    entered, release, done = threading.Event(), threading.Event(), []

    def slow(raw):
        entered.set()
        release.wait(5.0)
        done.append(raw)

    gate = PublishGate(slow)
    publishing = threading.Thread(target=gate.publish, args=('a',), daemon=True)
    publishing.start()
    assert entered.wait(5.0)
    closing = threading.Thread(target=gate.close, daemon=True)
    closing.start()
    closing.join(0.2)
    assert closing.is_alive(), 'close must wait for the publish already under way'
    assert done == []
    release.set()
    publishing.join(5.0)
    closing.join(5.0)
    assert done == ['a'], 'the in-flight publish still completes against a live publisher'
    gate.publish('b')
    assert done == ['a'], 'a publish after close is a no-op, not a destroyed-handle error'


class FakeRCLError(RuntimeError):
    pass


class FakeInvalidHandle(RuntimeError):
    pass


@pytest.mark.parametrize('error_type', [FakeRCLError, FakeInvalidHandle])
def test_context_shutdown_before_cleanup_stops_after_the_first_failed_publish(error_type):
    """Reproduce both environment-monitor traceback sites before finally starts cleanup."""
    alive = {'value': True}
    calls = []

    class Adapter:
        def __init__(self):
            self.closed = False

        def read_sample(self):
            return sample()

        def close(self):
            self.closed = True

    def publish(_raw):
        calls.append('publish')
        alive['value'] = False  # Humble's SIGINT handler wins the race with cleanup.
        raise error_type("publisher's context is invalid")

    adapter = Adapter()
    stop = threading.Event()  # cleanup has not called stop.set() or gate.close().
    gate = PublishGate(publish, lambda: alive['value'], (FakeRCLError, FakeInvalidHandle))
    reader = EnvironmentReader(adapter, gate.publish, stop)
    reader.run()

    assert calls == ['publish'], 'the failed sample publish must not trigger unavailable publish'
    assert not gate.is_open(), 'the invalid context closes the gate before cleanup reaches it'
    assert not stop.is_set(), 'the regression occurs before shutdown_runtime begins'
    assert adapter.closed and reader.released.is_set()


@pytest.mark.parametrize('error_type', [FakeRCLError, FakeInvalidHandle])
def test_publish_errors_are_not_suppressed_while_ros_context_is_live(error_type):
    calls = []

    def publish(_raw):
        calls.append('publish')
        raise error_type('runtime publisher failure')

    gate = PublishGate(publish, lambda: True, (FakeRCLError, FakeInvalidHandle))
    reader = EnvironmentReader(SimpleNamespace(read_sample=sample, close=lambda: None),
                               gate.publish, threading.Event())
    with pytest.raises(error_type, match='runtime publisher failure'):
        reader.run()
    assert calls == ['publish'], 'a publisher fault is not reclassified as a serial outage'
    assert gate.is_open()


def test_shutdown_closes_the_gate_before_destroying_the_publisher():
    """The bug: a reader blocked in read_sample woke up and published into a destroyed handle."""
    publisher, adapter, stop = FakePublisher(), BlockingAdapter(), threading.Event()
    node, ros = FakeNode(publisher), FakeRos()
    gate = PublishGate(publisher.publish)
    reader = EnvironmentReader(adapter, gate.publish, stop)
    worker = threading.Thread(target=reader.run, daemon=True)
    worker.start()
    assert adapter.entered.wait(5.0), 'the reader must be inside the blocking read'

    released = shutdown_runtime(stop, worker, reader, gate, node, ros, timeout=0.2)
    assert released is False, 'a still-blocked reader keeps serial ownership'
    assert not gate.is_open()
    assert publisher.destroyed and node.destroys == 1
    assert ros.shutdowns == 1

    adapter.release.set()
    assert stop_reader(worker, reader, 5.0) is True
    assert publisher.published == [], 'nothing may be published after the publisher is destroyed'
    assert adapter.closed.is_set()


def test_shutdown_joins_the_reader_before_teardown_and_never_shuts_ros_down_twice():
    publisher, stop = FakePublisher(), threading.Event()
    node = FakeNode(publisher)

    class Adapter:
        def __init__(self):
            self.closes = 0

        def read_sample(self):
            return sample()

        def close(self):
            self.closes += 1

    adapter = Adapter()
    gate = PublishGate(publisher.publish)
    reader = EnvironmentReader(adapter, gate.publish, stop)
    worker = threading.Thread(target=reader.run, daemon=True)
    worker.start()
    while not publisher.published:
        time.sleep(0.01)

    # The context is already down, exactly as after Humble's own SIGINT handler ran.
    ros = FakeRos(alive=False)
    assert shutdown_runtime(stop, worker, reader, gate, node, ros, timeout=5.0) is True
    assert ros.shutdowns == 0, 'shutting an already-shut context down again raises RCLError'
    assert not worker.is_alive(), 'the reader is joined before the node is destroyed'
    assert adapter.closes >= 1 and reader.released.is_set()
    assert all(json.loads(raw)['available'] for raw in publisher.published)


def test_shutdown_is_bounded_even_when_the_reader_never_returns():
    publisher, adapter, stop = FakePublisher(), BlockingAdapter(), threading.Event()
    node, ros = FakeNode(publisher), FakeRos()
    gate = PublishGate(publisher.publish)
    reader = EnvironmentReader(adapter, gate.publish, stop)
    worker = threading.Thread(target=reader.run, daemon=True)
    worker.start()
    assert adapter.entered.wait(5.0)
    started = time.monotonic()
    assert shutdown_runtime(stop, worker, reader, gate, node, ros, timeout=0.2) is False
    assert time.monotonic() - started < 3.0, 'teardown must never wait unbounded on the reader'
    assert ros.shutdowns == 1 and publisher.destroyed
    adapter.release.set()


def test_effect_cancel_routes_to_both_evidence_capture_and_environment_sampling():
    """The effects node class only imports under ROS, so the wiring is asserted from its source."""
    import ast

    source = Path(__file__).resolve().parents[1] / 'robot_agent' / 'effects_agent.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    handler = next(node for node in ast.walk(tree)
                   if isinstance(node, ast.FunctionDef) and node.name == '_on_effect_cancel')
    cancelled = {ast.unparse(node.func) for node in ast.walk(handler) if isinstance(node, ast.Call)}
    assert 'self._evidence.cancel' in cancelled
    assert 'self._sensing.cancel' in cancelled, 'a Gateway cancel must also stop READ_ENVIRONMENT sampling'
    # The continuous monitor is a separate node: nothing in this handler may stop it.
    body = ast.unparse(handler)
    assert 'environment_monitor' not in body
    assert 'SerialOwnerLock' not in body
