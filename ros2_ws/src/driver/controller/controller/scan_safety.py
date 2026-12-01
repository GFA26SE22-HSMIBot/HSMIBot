"""ROS-free freshness decision for the FULL LiDAR collision chain."""

import math


class ScanSafety:
    """Require a recent, stamped, usable scan before FULL motion is admitted."""

    # LiDAR ~6.8 Hz: allow ~4 frames. Obstacle replan + Collision Monitor stop under CPU
    # load was hitting ~0.43 s and latching SCAN_STAMP_STALE before PATH_BLOCKED wait.
    SOURCE_TIMEOUT = 0.60
    FUTURE_TOLERANCE = 0.10

    def __init__(self):
        self.received = float('-inf')
        self.stamp = None
        self.frame = None
        self.invalid_reason = 'SCAN_UNAVAILABLE'

    @staticmethod
    def _seconds(stamp):
        try:
            return stamp.sec + stamp.nanosec / 1e9
        except (AttributeError, TypeError):
            return None

    @staticmethod
    def _range(value, minimum, maximum):
        return (type(value) in (int, float) and math.isfinite(value) and
                minimum <= value <= maximum)

    def observe(self, message, now):
        """Replace prior evidence; a malformed new scan invalidates it immediately."""
        try:
            minimum, maximum = message.range_min, message.range_max
            valid = (isinstance(message.header.frame_id, str) and bool(message.header.frame_id) and
                     type(minimum) in (int, float) and type(maximum) in (int, float) and
                     math.isfinite(minimum) and math.isfinite(maximum) and
                     0 <= minimum < maximum and self._seconds(message.header.stamp) is not None and
                     any(self._range(value, minimum, maximum) for value in message.ranges))
        except (AttributeError, TypeError):
            valid = False
        if not valid:
            self.received, self.stamp, self.frame = float('-inf'), None, None
            self.invalid_reason = 'SCAN_INVALID'
            return False
        self.received, self.stamp, self.frame = now, message.header.stamp, message.header.frame_id
        self.invalid_reason = None
        return True

    @classmethod
    def stamp_fresh(cls, stamp, ros_now):
        seconds = cls._seconds(stamp)
        if seconds is None or not math.isfinite(ros_now):
            return False
        age = ros_now - seconds
        return seconds > 0 and -cls.FUTURE_TOLERANCE <= age <= cls.SOURCE_TIMEOUT

    def fresh(self, now, ros_now):
        return self.unready_reason(now, ros_now) is None

    def unready_reason(self, now, ros_now):
        """Explain freshness failure without changing the fail-closed thresholds."""
        if self.frame is None:
            return self.invalid_reason or 'SCAN_UNAVAILABLE'
        receive_age = now - self.received
        if not math.isfinite(receive_age) or receive_age < 0:
            return 'SCAN_RECEIVE_TIME_INVALID'
        if receive_age > self.SOURCE_TIMEOUT:
            return 'SCAN_RECEIVE_STALE age=%.3fs limit=%.3fs' % (receive_age, self.SOURCE_TIMEOUT)
        seconds = self._seconds(self.stamp)
        if seconds is None or not math.isfinite(ros_now) or seconds <= 0:
            return 'SCAN_STAMP_INVALID'
        stamp_age = ros_now - seconds
        if stamp_age < -self.FUTURE_TOLERANCE:
            return 'SCAN_STAMP_FUTURE age=%.3fs tolerance=%.3fs' % (stamp_age, self.FUTURE_TOLERANCE)
        if stamp_age > self.SOURCE_TIMEOUT:
            return 'SCAN_STAMP_STALE age=%.3fs limit=%.3fs' % (stamp_age, self.SOURCE_TIMEOUT)
        return None
