"""Independent of ROS timers and the velocity smoother; monotonic and testable."""

import math
import threading
import time

ZERO = [[1, 0.0], [2, 0.0], [3, 0.0], [4, 0.0]]


class MotorWatchdog:
    def __init__(self, write, timeout=0.35, clock=time.monotonic):
        if not math.isfinite(timeout) or not 0.05 <= timeout <= 0.5:
            raise ValueError('motor timeout must be finite, 0.05..0.5 seconds')
        self.write, self.timeout, self.clock = write, timeout, clock
        self.lock = threading.Lock()
        self.last = None
        self.closed = False
        self.stop()

    def command(self, pairs, authorized=True):
        with self.lock:
            valid = (authorized and not self.closed and len(pairs) == 4 and
                     {row[0] for row in pairs} == {1, 2, 3, 4} and
                     all(type(row[0]) is int and type(row[1]) in (int, float) and
                         abs(row[1]) <= 2.0 and math.isfinite(row[1]) for row in pairs))
            self.last = None
            self.write(pairs if valid else ZERO)
            if valid:
                self.last = self.clock()
            return valid

    def tick(self):
        with self.lock:
            if self.last is None or self.clock() - self.last >= self.timeout:
                self.last = None
                self.write(ZERO)

    def stop(self):
        with self.lock:
            self.last = None
            self.write(ZERO)

    def close(self):
        with self.lock:
            self.closed = True
            self.last = None
            self.write(ZERO)
