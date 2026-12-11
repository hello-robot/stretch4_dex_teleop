import math


def wrap_angle(angle):
    """Wrap an angle into [-pi, pi)."""
    return ((angle + math.pi) % (2.0 * math.pi)) - math.pi


class WristAngleTracker:
    """Turn a wrapped operator angle into a command for a wrist joint whose
    range is less than a full turn.

    The operator angle is tracked continuously rather than read as an absolute
    angle on the circle, then clipped to the joint's range. Turning past a
    limit therefore holds the joint at that limit no matter how far the
    operator keeps turning, and the joint only moves again once the operator
    has turned back to the limit angle. Reading the angle absolutely would
    instead let it wrap round to the far limit and swing the joint the long
    way.

    After a gap in tracking (the marker out of view) the tracker starts again
    from the operator's absolute angle, as on the first reading, since how the
    tongs turned while unseen is unknown. The exception is a joint held past a
    limit: if the tongs come back still past that same limit, it keeps
    holding, rather than reading them as the far end of the range and swinging
    the joint across it.
    """

    def __init__(self, lower_limit, upper_limit, max_step, max_overshoot,
                 max_gap_s, max_rejections):
        """
        lower_limit, upper_limit -- joint range in radians
        max_step       -- largest change in one frame accepted as real motion
        max_overshoot  -- how far past a limit the tracked angle may run
        max_gap_s      -- a pause between frames longer than this is a gap
                          in tracking, after which the tracker starts again
                          from the absolute angle
        max_rejections -- consecutive frames over max_step after which the
                          new reading is accepted
        """
        self.lower_limit = lower_limit
        self.upper_limit = upper_limit
        self.max_step = max_step
        self.max_overshoot = max_overshoot
        self.max_gap_s = max_gap_s
        self.max_rejections = max_rejections
        self.reset()

    def reset(self):
        self.angle = None          # continuous operator angle, radians
        self.prev_raw = None       # last accepted wrapped reading
        self.last_time = None
        self.rejections = 0
        self.rejected = False      # whether the last update was rejected

    def _seed(self, raw):
        # The range is less than a full turn, so at most one of raw and
        # raw + 2pi lies inside it. Otherwise raw is in the unreachable band;
        # take whichever side is nearer.
        best = None
        for candidate in (raw - 2.0 * math.pi, raw, raw + 2.0 * math.pi):
            distance = max(self.lower_limit - candidate,
                           candidate - self.upper_limit, 0.0)
            if best is None or distance < best[0]:
                best = (distance, candidate)
        return best[1]

    def _reanchor(self, raw):
        # Keep holding if the reading is still past the limit being held, by
        # no more than it was plus the width of the unreachable band. A wider
        # allowance would wrap round to everyday angles and hold the joint
        # while the tongs are back in range.
        unreachable = 2.0 * math.pi - (self.upper_limit - self.lower_limit)
        allowance = min(self.max_overshoot, self.overshoot() + unreachable)
        candidates = (raw - 2.0 * math.pi, raw, raw + 2.0 * math.pi)
        if self.angle > self.upper_limit:
            for candidate in candidates:
                if self.upper_limit < candidate <= self.upper_limit + allowance:
                    return candidate
        elif self.angle < self.lower_limit:
            for candidate in candidates:
                if self.lower_limit - allowance <= candidate < self.lower_limit:
                    return candidate
        return self._seed(raw)

    def command(self):
        """The joint command for the current tracked angle."""
        return min(self.upper_limit, max(self.lower_limit, self.angle))

    def overshoot(self):
        """How far the tracked angle is past a limit, 0.0 when in range."""
        if self.angle > self.upper_limit:
            return self.angle - self.upper_limit
        if self.angle < self.lower_limit:
            return self.lower_limit - self.angle
        return 0.0

    def update(self, raw_angle, now):
        """Take a new operator angle (any wrapping) at time now, in seconds,
        and return the joint command."""
        raw = wrap_angle(raw_angle)

        if self.angle is None:
            self.angle = self._seed(raw)
        elif (now - self.last_time) > self.max_gap_s:
            self.angle = self._reanchor(raw)
        else:
            return self._track(raw, now)
        self.prev_raw = raw
        self.last_time = now
        self.rejections = 0
        self.rejected = False
        return self.command()

    def _track(self, raw, now):
        step = wrap_angle(raw - self.prev_raw)
        self.last_time = now

        # A single wild frame is a marker glitch; hold until it either goes
        # away or persists long enough to be where the hand really is.
        if abs(step) > self.max_step:
            self.rejections += 1
            if self.rejections < self.max_rejections:
                self.rejected = True
                return self.command()

        self.rejections = 0
        self.rejected = False
        self.prev_raw = raw
        self.angle = min(self.upper_limit + self.max_overshoot,
                         max(self.lower_limit - self.max_overshoot,
                             self.angle + step))
        return self.command()
