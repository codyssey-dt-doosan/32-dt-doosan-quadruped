"""Decimate clock notifications without changing Gazebo's physics or clock values."""
import math


class ClockThrottle:
    def __init__(self, hz):
        if not math.isfinite(hz) or not 0 < hz <= 1000:
            raise ValueError("clock frequency must be in (0, 1000] Hz")
        self.period_ns = round(1_000_000_000 / hz)
        self.last_seen = None
        self.last_sent = None

    def accept(self, stamp_ns):
        reset = self.last_seen is not None and stamp_ns < self.last_seen
        self.last_seen = stamp_ns
        if self.last_sent is None or reset or stamp_ns - self.last_sent >= self.period_ns:
            self.last_sent = stamp_ns
            return True
        return False
