"""IMU-based command governor; never changes Gazebo poses or joint physics."""
import math


def attitude(q, rates):
    """Normalized quaternion -> roll, pitch, largest angular rate (degrees)."""
    if not all(math.isfinite(v) for v in (*q, *rates)):
        return None
    norm = math.sqrt(sum(v*v for v in q))
    if norm < 1e-6:
        return None
    x, y, z, w = (v/norm for v in q)
    return (
        math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))),
        math.degrees(math.asin(max(-1., min(1., 2*(w*y-z*x))))),
        math.degrees(max(abs(rates[0]), abs(rates[1]))),
    )


class StabilityGovernor:
    def __init__(self):
        self.v = self.w = 0.0
        self.last_time = None
        self.hold_until = -math.inf
        self.holding = False

    def stop(self):
        self.v = self.w = 0.0
        self.last_time = None

    def update(self, v, w, now, imu):
        if self.last_time is not None and now < self.last_time:
            self.stop()
            self.holding = False
        dt = 0.1 if self.last_time is None else min(0.2, max(0., now-self.last_time))
        self.last_time = now
        if imu is None or not all(math.isfinite(x) for x in imu):
            self.holding = True
            self.hold_until = now + 0.8
            self.v = self.w = 0.0
            return 0., 0., "imu_unavailable"
        roll, pitch, rate = map(abs, imu)
        if roll >= 22 or pitch >= 32 or rate >= 140:
            self.holding = True
            self.hold_until = now + 0.8
        if self.holding:
            # Require a continuous settled interval; a single upright sample cannot restart.
            if roll > 6 or pitch > 18 or rate > 35:
                self.hold_until = now + 0.8
            if now < self.hold_until:
                self.v = self.w = 0.0
                return 0., 0., "stability_hold"
            self.holding = False

        def scale(value, warn, stop):
            return max(0.25, min(1., 1.-0.75*max(0., value-warn)/(stop-warn)))

        factor = min(scale(roll, 8, 22), scale(pitch, 18, 32), scale(rate, 60, 140))
        v, w = v*factor, w*factor
        # Bound lateral acceleration while turning, retaining in-place turns.
        if abs(w) > 1e-6:
            v = math.copysign(min(abs(v), 0.35/abs(w)), v)
        if v == 0 and w == 0:
            self.v = self.w = 0.0
            return 0., 0., "stopped"

        def slew(current, target, accel, brake):
            limit = brake if current*target < 0 or abs(target) < abs(current) else accel
            value = current + max(-limit*dt, min(limit*dt, target-current))
            # A safety cap or reversal must never leave the previous, faster command active.
            if value*target < 0:
                return 0.
            return math.copysign(min(abs(value), abs(target)), target)

        self.v = slew(self.v, v, 0.6, 1.5)
        self.w = slew(self.w, w, 1.2, 2.4)
        # The yaw slew may lag a decreasing yaw target; constrain the emitted pair too.
        if abs(self.w) > 1e-6:
            self.v = math.copysign(min(abs(self.v), 0.35/abs(self.w)), self.v)
        return self.v, self.w, "attitude_limited" if factor < 1 else "tracking"
