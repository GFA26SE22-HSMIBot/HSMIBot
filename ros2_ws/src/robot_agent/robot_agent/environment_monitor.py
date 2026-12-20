"""Single-owner continuous Arduino reader publishing depth-one ROS environment state."""

from __future__ import annotations

import fcntl
import os
import stat
import threading
import time

from robot_agent.adapters.environment import EnvironmentAdapter, EnvironmentSample
from robot_agent.adapters.serial_environment import SerialEnvironmentAdapter
from robot_agent.battery_calibration import (
    BatteryCalibration,
    apply_battery_calibration,
    load_battery_calibration,
)
from robot_agent.environment_topic import ENVIRONMENT_TOPIC, encode_sample
from robot_agent.mq_gas.convert import MqConverter, load_converter


OWNER_LOCK = "/tmp/hsmibot-environment-serial.lock"


class ConvertingEnvironmentAdapter(EnvironmentAdapter):
    """Adds MQ resistance/ppm estimates and optional A3 battery millivolt scale."""

    def __init__(
        self,
        inner: EnvironmentAdapter,
        converter: MqConverter | None,
        battery_calibration: BatteryCalibration | None = None,
        battery_mv_scale: float | None = None,
    ):
        self._inner = inner
        self._converter = converter
        if battery_calibration is not None:
            self._battery_calibration = battery_calibration
        elif battery_mv_scale is not None:
            self._battery_calibration = BatteryCalibration(mv_scale=battery_mv_scale)
        else:
            self._battery_calibration = BatteryCalibration()

    def read_sample(self) -> EnvironmentSample:
        sample = apply_battery_calibration(self._inner.read_sample(), self._battery_calibration)
        if sample.filtered_mq or self._converter is None:
            return sample
        return sample.with_gas(
            self._converter.estimate('mq2', sample.mq2_raw, telemetry=True),
            self._converter.estimate('mq135', sample.mq135_raw, telemetry=True),
        )

    def close(self) -> None:
        self._inner.close()

RECONNECT_SECONDS = 1.0
# A blocked read is bounded by the adapter: six attempts at its 2 s timeout, plus one 2 s reconnect
# startup delay. The join must exceed that so an ordinary stop really does close the port, and must
# stay finite so shutdown can never hang.
SHUTDOWN_JOIN_SECONDS = 15.0


class SerialOwnerLock:
    """Process lifetime advisory lock preventing duplicate /dev/arduino readers.

    This is cooperative: it only excludes processes that take this same lock. It is NOT a guarantee
    against a legacy process or another container that opens /dev/arduino without joining this
    protocol, and it is not a kernel-level device lock.
    """

    def __init__(self, path=OWNER_LOCK):
        self.path = path
        self._file = None

    def held(self):
        return self._file is not None

    def acquire(self):
        # Re-acquiring would leak the first descriptor and silently keep two readers eligible.
        if self._file is not None:
            raise RuntimeError("environment serial-owner lock already held by this process")
        flags = os.O_RDWR | os.O_CREAT | getattr(os, "O_NOFOLLOW", 0)
        try:
            descriptor = os.open(self.path, flags, 0o600)
            info = os.fstat(descriptor)
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
                os.close(descriptor)
                raise RuntimeError("unsafe environment serial-owner lock")
            self._file = os.fdopen(descriptor, "r+", encoding="ascii")
            fcntl.flock(self._file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self._file.close()
            self._file = None
            raise RuntimeError("another environment serial owner is active") from None
        except OSError as exc:
            if self._file is not None:
                self._file.close()
                self._file = None
            raise RuntimeError(f"environment serial-owner lock unavailable: {exc}") from None
        self._file.seek(0)
        self._file.truncate()
        self._file.write(str(os.getpid()))
        self._file.flush()
        return self

    def close(self):
        if self._file is not None:
            fcntl.flock(self._file.fileno(), fcntl.LOCK_UN)
            self._file.close()
            self._file = None


class PublishGate:
    """Serialise publishing against ROS teardown.

    The reader publishes from its own thread while the main thread tears ROS down. Closing the gate
    waits for an in-flight publish to finish and turns every later one into a no-op, so a sample can
    never reach a destroyed publisher - including from a reader that wakes up from a blocked serial
    read after the shutdown join expired.
    """

    def __init__(self, publish, context_ok=lambda: True, shutdown_exceptions=()):
        self._publish = publish
        self._context_ok = context_ok
        self._shutdown_exceptions = shutdown_exceptions
        self._lock = threading.Lock()
        self._open = True

    def publish(self, raw):
        with self._lock:
            if not self._open:
                return False
            try:
                self._publish(raw)
            except self._shutdown_exceptions:
                # Humble's SIGINT handler can invalidate the context before spin returns and
                # cleanup closes this gate. Suppress only that shutdown race; the same exception
                # while ROS is live is a real runtime fault and must remain visible.
                if self._context_ok():
                    raise
                self._open = False
                return False
            return True

    def close(self):
        with self._lock:
            self._open = False

    def is_open(self):
        with self._lock:
            return self._open


class EnvironmentReader:
    """Reconnect on serial failures and publish unavailable exactly once per outage.

    ``released`` is set only after the loop has exited and the serial port is closed. The owner lock
    must not be released before that: a reader still blocked inside ``read_sample`` continues to
    hold /dev/arduino, and releasing the lock first would let a second reader open the same port.
    """

    def __init__(self, adapter, publish, stop, sleep=time.sleep):
        self.adapter, self.publish, self.stop, self.sleep = adapter, publish, stop, sleep
        self.released = threading.Event()

    def run(self):
        unavailable = False
        try:
            while not self.stop.is_set():
                try:
                    raw = encode_sample(self.adapter.read_sample())
                except (OSError, RuntimeError, TypeError, ValueError):
                    self.adapter.close()
                    if not unavailable:
                        if self.publish(encode_sample(None)) is False:
                            break
                        unavailable = True
                    if not self.stop.is_set():
                        self.sleep(RECONNECT_SECONDS)
                else:
                    # Keep publisher failures outside the serial-error handler. In particular,
                    # an RCLError must never trigger a second "unavailable" publish.
                    if self.publish(raw) is False:
                        break
                    unavailable = False
        finally:
            # Runs even if publishing raises, so the port is never left open behind a dead loop.
            try:
                self.adapter.close()
            finally:
                self.released.set()


def main(args=None):
    import rclpy
    from rclpy._rclpy_pybind11 import InvalidHandle, RCLError
    from rclpy.node import Node
    from std_msgs.msg import String

    owner = SerialOwnerLock()
    try:
        owner.acquire()
    except RuntimeError as exc:
        print(f"ENVIRONMENT_MONITOR_BLOCKED: {exc}", flush=True)
        return 2
    rclpy.init(args=args)
    node = Node("environment_monitor", enable_rosout=False, start_parameter_services=False)
    publisher = node.create_publisher(String, ENVIRONMENT_TOPIC, 1)
    stop = threading.Event()

    def publish(raw):
        message = String()
        message.data = raw
        publisher.publish(message)

    gate = PublishGate(publish, rclpy.ok, (RCLError, InvalidHandle))
    converter = load_converter()
    if converter is None:
        node.get_logger().info('MQ ppm conversion disabled (HSMIBOT_MQ_DISABLE)')
    else:
        node.get_logger().info('MQ ppm telemetry requires persisted R0 and a verified model')
    battery_calibration = load_battery_calibration()
    if (battery_calibration.mv_scale != 1.0 or battery_calibration.max_millivolts is not None):
        node.get_logger().info(
            'A3 battery millivolt scale='
            f'{battery_calibration.mv_scale:g}'
            + (
                f' max={battery_calibration.max_millivolts}mV'
                if battery_calibration.max_millivolts is not None else ''
            )
        )
    adapter = ConvertingEnvironmentAdapter(
        SerialEnvironmentAdapter(), converter, battery_calibration=battery_calibration)


    reader = EnvironmentReader(adapter, gate.publish, stop)
    worker = threading.Thread(target=reader.run, name="environment-serial", daemon=True)
    worker.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        released = shutdown_runtime(stop, worker, reader, gate, node, rclpy)
        if released:
            owner.close()
        else:
            print('ENVIRONMENT_MONITOR_SERIAL_BUSY: reader still owns the port; '
                  'serial ownership is released by process exit, not here', flush=True)
    return 0 if released else 3


def shutdown_runtime(stop, worker, reader, gate, node, ros, timeout=SHUTDOWN_JOIN_SECONDS):
    """Stop the reader first, then tear ROS down; return True when the serial port is released.

    The publisher must outlive the reader thread, otherwise a publish already under way lands on a
    destroyed handle and raises InvalidHandle. So: stop the loop, wait for it (bounded), close the
    gate so a still-blocked reader can no longer publish, and only then destroy the node and shut
    the context down. Every wait is bounded, so shutdown cannot hang.

    A blocking serial read is bounded by the adapter's own timeout and retry budget, so the join is
    bounded too. If the worker is still reading when it expires, the lock is kept: the port is still
    owned, and the kernel releases the lock when this process exits. Releasing it here would be the
    bug ENV-05 found.
    """
    stop.set()
    released = stop_reader(worker, reader, timeout)
    gate.close()
    node.destroy_node()
    if ros.ok():
        ros.shutdown()
    return released


def stop_reader(worker, reader, timeout):
    """Bounded stop: True only once the worker has exited and the serial port is closed."""
    worker.join(timeout=timeout)
    return reader.released.is_set() and not worker.is_alive()


if __name__ == "__main__":
    raise SystemExit(main())
