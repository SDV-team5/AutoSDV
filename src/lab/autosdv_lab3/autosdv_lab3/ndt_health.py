"""Read-only indoor NDT health checks. Times are seconds on the ROS measurement clock."""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Limits:
    nvtl_min: float = 2.0
    max_iterations: int = 30
    max_age_s: float = 0.6
    diagnostic_age_s: float = 2.0
    bad_score_s: float = 0.5
    motion_window_s: float = 2.0
    twist_gap_s: float = 0.25
    position_error_m: float = 0.35
    yaw_error_deg: float = 20.0

    def __post_init__(self):
        if not all(math.isfinite(v) and v > 0 for v in vars(self).values()):
            raise ValueError('NDT health limits must be finite and positive')


def predict(start, end, twists, max_gap):
    """Integrate body-frame signed speed and yaw rate up to the NDT stamp."""
    t, x, y, yaw = start
    active = None
    for stamp, speed, rate in twists:
        if stamp <= t:
            active = (stamp, speed, rate)
            continue
        if stamp >= end:
            break
        if active is None or stamp - active[0] > max_gap:
            return None
        dt = stamp - t
        mid = yaw + active[2] * dt / 2
        x += active[1] * dt * math.cos(mid)
        y += active[1] * dt * math.sin(mid)
        yaw += active[2] * dt
        t = stamp
        active = (stamp, speed, rate)
    if active is None or end - active[0] > max_gap:
        return None
    dt = end - t
    mid = yaw + active[2] * dt / 2
    return x + active[1]*dt*math.cos(mid), y + active[1]*dt*math.sin(mid), yaw + active[2]*dt


class Health:
    def __init__(self, limits):
        self.limits = limits
        self.initialized = None
        self.clock = None
        self.epoch = None
        self.reset()

    def reset(self):
        self.stamps = {}
        self.invalid = {}
        self.poses = deque()
        self.twists = deque()
        self.score = self.iterations = self.low_since = None
        self.matcher = (0, '')
        self.motion_error = None
        self.latched_reason = ''

    def at(self, now):
        if self.clock is not None and now < self.clock:
            self.reset()
            self.initialized = None
            self.epoch = None
        self.clock = now

    def initialization(self, ready):
        if self.initialized != ready:
            self.reset()
            self.epoch = self.clock
        self.initialized = ready

    def accept(self, key, stamp, valid=True):
        # Duplicate and delayed packets must not keep a frozen source healthy.
        if not math.isfinite(stamp) or stamp <= 0 or stamp > self.clock + 0.1:
            self.invalid[key] = 'invalid/future timestamp'
            return False
        if self.epoch is not None and stamp < self.epoch:
            return False
        if stamp <= self.stamps.get(key, -math.inf):
            return False
        previous = self.stamps.get(key)
        self.stamps[key] = stamp
        if key == 'score' and (not valid or previous is None or stamp - previous > self.limits.max_age_s):
            self.low_since = None
        if not valid:
            self.invalid[key] = 'invalid measurement or frame'
            return False
        self.invalid.pop(key, None)
        return True

    def quality(self, stamp, value):
        if self.accept('score', stamp, math.isfinite(value)):
            self.score = value
            if value >= self.limits.nvtl_min:
                self.low_since = None
            elif self.low_since is None:
                self.low_since = stamp

    def twist(self, stamp, speed, rate, valid=True):
        if self.accept('twist', stamp, valid and math.isfinite(speed) and math.isfinite(rate)):
            self.twists.append((stamp, speed, rate))
            cutoff = stamp - self.limits.motion_window_s - 2*self.limits.max_age_s
            while len(self.twists) > 1 and self.twists[1][0] < cutoff:
                self.twists.popleft()

    def pose(self, stamp, x, y, yaw, valid=True):
        if not self.accept('pose', stamp, valid and all(map(math.isfinite, (x, y, yaw)))):
            return
        if self.poses and stamp - self.poses[-1][0] > self.limits.motion_window_s:
            if not self.latched_reason:
                self.latched_reason = 'NDT pose resumed after a gap beyond the motion window'
        while self.poses and stamp - self.poses[0][0] > self.limits.motion_window_s:
            self.poses.popleft()
        self.motion_error = None
        if self.poses:
            expected = predict(self.poses[0], stamp, self.twists, self.limits.twist_gap_s)
            if expected:
                distance = math.hypot(x - expected[0], y - expected[1])
                angle = abs(math.degrees(math.remainder(yaw - expected[2], 2*math.pi)))
                self.motion_error = (distance, angle)
                if distance > self.limits.position_error_m or angle > self.limits.yaw_error_deg:
                    if not self.latched_reason:
                        self.latched_reason = f'NDT/motion disagreement: {distance:.2f} m, {angle:.1f} deg'
        self.poses.append((stamp, x, y, yaw))

    def status(self, now):
        if self.initialized is not True:
            return 3, 'waiting for localization initialization'
        errors, stale, warnings = [], [], []
        if self.latched_reason:
            errors.append(self.latched_reason + ' (check pose and reinitialize)')
        for key in ('pose', 'score', 'twist', 'matcher', 'iterations'):
            limit = self.limits.diagnostic_age_s if key == 'matcher' else self.limits.max_age_s
            if key in self.invalid:
                errors.append(f'{key}: {self.invalid[key]}')
            elif key not in self.stamps:
                stale.append(f'no {key}')
            elif now - self.stamps[key] > limit:
                stale.append(f'{key} stale')
        if self.matcher[0] == 3:
            stale.append('matcher: ' + self.matcher[1])
        elif self.matcher[0] == 2:
            errors.append('matcher: ' + self.matcher[1])
        elif self.matcher[0] == 1:
            warnings.append('matcher: ' + self.matcher[1])
        if self.low_since is not None:
            messages = errors if self.stamps['score'] - self.low_since >= self.limits.bad_score_s else warnings
            messages.append(f'low NVTL {self.score:.2f}')
        if self.iterations is not None and self.iterations >= self.limits.max_iterations:
            warnings.append('iteration limit reached')
        if self.motion_error is None:
            warnings.append('waiting for time-aligned motion')
        reasons = errors + stale + warnings
        level = 2 if errors else 3 if stale else 1 if warnings else 0
        return level, '; '.join(reasons) or 'NDT and independent motion consistent'
