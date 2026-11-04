"""ROS-free freshness decision for the FULL LiDAR collision chain."""

import math


class ScanSafety:
    """Require a recent, stamped, usable scan before FULL motion is admitted."""

    SOURCE_TIMEOUT = 0.35
    FUTURE_TOLERANCE = 0.10

    def __init__(self):
        self.received = float('-inf')
        self.stamp = None
        self.frame = None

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
            return False
        self.received, self.stamp, self.frame = now, message.header.stamp, message.header.frame_id
        return True

    @classmethod
    def stamp_fresh(cls, stamp, ros_now):
        seconds = cls._seconds(stamp)
        if seconds is None or not math.isfinite(ros_now):
            return False
        age = ros_now - seconds
        return seconds > 0 and -cls.FUTURE_TOLERANCE <= age <= cls.SOURCE_TIMEOUT

    def fresh(self, now, ros_now):
        age = now - self.received
        return (self.frame is not None and 0 <= age <= self.SOURCE_TIMEOUT and
                self.stamp_fresh(self.stamp, ros_now))
