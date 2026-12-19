"""Timestamped pose selection for the Car C elevator trial. No ROS dependencies."""
from collections import deque
import math

import numpy as np

from ndt_entry import wrap
from turn_scan import same_scene

DEG = math.pi/180


class Bias:
    """Learn only small, stable offsets during wheel- and scan-confirmed stops."""

    def __init__(self):
        self.value = 0.
        self.calibrated = False
        self.fault = ''
        self.samples = deque()
        self.reference = None
        self.stationary_rate = None
        self.still = self.last_scan = self.last_wheel = self.last_imu = -math.inf

    def clear(self):
        self.reference = self.stationary_rate = None
        self.samples.clear()

    def wheel(self, t, v):
        if t <= self.last_wheel:
            return
        if not math.isfinite(v):
            self.clear()
            self.fault = 'invalid wheel speed'
            return
        if t-self.last_wheel > .2 or abs(v) >= .03:
            self.still = t
            self.clear()
        self.last_wheel = t

    def scan(self, t, points):
        if t <= self.last_scan:
            return
        if t-self.last_scan > .35:
            self.clear()
        self.last_scan = t
        if t-self.still < .3 or abs(t-self.last_wheel) > .35:
            return
        if self.reference is None or not same_scene(self.reference, points):
            self.clear()
            self.reference = points
            return
        if len(self.samples) < 35:
            return
        span = self.samples[-1][0]-self.samples[0][0]
        rates = np.array([v for _, v in self.samples])
        estimate = np.median(rates)
        # Suppress false rotation at confirmed rest only. A large offset is
        # never learned as a driving correction, even if the signal is stable.
        if span >= .8:
            recent = np.median([v for stamp, v in self.samples if stamp >= self.samples[-1][0]-.8])
            self.stationary_rate = recent
            if abs(recent) > DEG:
                self.fault = 'stationary gyro exceeds 1 deg/s'
        if span < 2.:
            return
        first, last = np.array_split(rates, 2)
        if (abs(estimate) > .3*DEG or abs(np.median(first)-np.median(last)) > .12*DEG
                or 1.4826*np.median(np.abs(rates-estimate)) > .35*DEG):
            # Vibration outliers cannot set an offset. Require a new stable
            # window for a sustained change, even if a past calibration exists.
            if abs(estimate-self.value) > .3*DEG:
                self.calibrated = False
            return
        self.value = float(estimate)
        self.calibrated = True

    def correct(self, t, rate):
        if t <= self.last_imu or not math.isfinite(rate):
            return None
        if t-self.last_imu > .15:
            self.clear()
        self.last_imu = t
        if self.reference is not None and abs(t-self.last_scan) < .35 and abs(t-self.last_wheel) < .2:
            self.samples.append((t, rate))
            while self.samples and t-self.samples[0][0] > 3.2:
                self.samples.popleft()
            if self.stationary_rate is not None and abs(rate-self.stationary_rate) < DEG:
                return 0.
        return rate-self.value


def attitude(p):
    q = p.orientation
    a, b, c, d = q.x, q.y, q.z, q.w
    if not .99 <= a*a+b*b+c*c+d*d <= 1.01:
        raise ValueError('invalid orientation')
    xyz = p.position
    r = math.atan2(2*(d*a+b*c), 1-2*(a*a+b*b))
    pitch = math.asin(max(-1., min(1., 2*(d*b-c*a))))
    yaw = math.atan2(2*(d*c+a*b), 1-2*(b*b+c*c))
    pose = (xyz.x, xyz.y, yaw, xyz.z, r, pitch)
    if not all(map(math.isfinite, pose)):
        raise ValueError('invalid pose')
    return pose


def plausible(fix, ref):
    return (all(map(math.isfinite, fix)) and math.dist(fix[:2], ref[:2]) <= .18
            and abs(wrap(fix[2]-ref[2])) <= 6*DEG and abs(fix[3]-ref[3]) <= .18
            and max(abs(fix[4]), abs(fix[5])) <= 10*DEG
            and max(abs(fix[i]-ref[i]) for i in (4, 5)) <= 6*DEG)


class Selector:
    """Use the gyro/wheel EKF prediction at acquisition time, never as its own fix."""

    def __init__(self, course, mode):
        if mode not in ('adaptive', 'turn_dr'):
            raise ValueError('invalid localization mode')
        self.course, self.mode = course, mode
        self.entry = min(course.seam[2521], course.seam[2489]) - 1.4
        self.exit = course.seam[2512] + 1.35
        self.history = deque(maxlen=100)
        self.phase = 'CHECK'
        self.fault = ''
        self.progress = self.start = self.recovery = None
        self.last = self.good_time = self.processed = -math.inf
        self.good = 0

    def add(self, t, pose):
        if self.history and t <= self.history[-1][0]:
            return
        if max(abs(pose[4]), abs(pose[5])) > 12*DEG:
            self.fault = 'EKF tilt'
        self.history.append((t, pose))

    def prediction(self, stamp):
        for (t, a), (u, b) in zip(reversed(list(self.history)[:-1]), reversed(self.history)):
            if t <= stamp <= u and u-t <= .12:
                f = (stamp-t)/(u-t)
                return tuple(x+f*(wrap(y-x) if i == 2 else y-x)
                             for i, (x, y) in enumerate(zip(a, b)))
        return None

    def choose(self, stamp, fix, match):
        """Return (source, measurement) or nothing. match independently aligns this scan."""
        ref = self.prediction(stamp)
        if self.fault or ref is None or stamp <= self.processed:
            return
        if self.start is not None and stamp-self.last > .5:
            self.fault = 'lost verified turn observations'
            return
        self.processed = stamp
        try:
            s, offset = self.course.project(*ref[:3], previous=self.progress, window=.8)
        except ValueError:
            self.fault = 'lost route projection'
            return
        if (offset > .32 or abs(wrap(ref[2]-self.course.pose(s)[3])) > 30*DEG or
                (self.progress is not None and not -.15 <= s-self.progress <= .45)):
            self.fault = 'off course or discontinuous progress'
            return
        self.progress = s
        inside = self.entry <= s < self.exit
        # A small longitudinal correction around entry is not an exit.
        past_turn = s >= self.exit
        valid = fix is not None and plausible(fix, ref)
        if inside and valid and max(abs(fix[4]), abs(fix[5])) > 6*DEG:
            valid = False
        # Check NDT against the walls while it is still available. An
        # accumulating horizontal error can precede a large roll excursion.
        measured = match(ref[:3]) if inside or self.start is not None else None
        if measured is not None and valid:
            position = math.dist(measured[:2], fix[:2])
            angle = abs(wrap(measured[2]-fix[2]))
            recovering = self.start is not None
            valid = position <= (.09 if recovering else .13) and angle <= (3 if recovering else 5)*DEG
        self.good = (self.good+1 if stamp-self.good_time <= .25 else 1) if valid else 0
        if valid:
            self.good_time = stamp
        if self.mode == 'turn_dr' and self.start is None and inside and self.phase != 'FUSED':
            self.fault = 'initialize on the straight before the turn'
            return
        if self.start is None and self.phase == 'FUSED' and inside and (
                self.mode == 'turn_dr' or not valid):
            self.start = stamp
            self.good = 0
        if self.start is not None:
            if stamp-self.start > 35. or s < self.entry-.15:
                self.fault = 'turn localization time or progress limit'
                return
            if past_turn and self.recovery is None:
                self.recovery = stamp
                self.good = int(valid)
            if self.recovery is not None and stamp-self.recovery > 2.:
                self.fault = 'NDT did not recover on exit'
                return
            hold = self.mode == 'turn_dr' and not past_turn
            if hold:
                self.good = 0
            self.phase = 'TURN_DR' if hold else 'RECOVERY' if valid else 'DEGRADED'
            if measured is None:
                # A straight corridor can lose the longitudinal wall constraint.
                # Only reconnect after four good post-exit scans within the
                # existing 0.5 s observation deadline.
                if not past_turn:
                    self.good = 0
                if self.good < 4:
                    return
            if hold or self.good < 4:
                self.last = stamp
                return 'wall', measured
            self.start = self.recovery = None
        elif not valid or (self.phase != 'FUSED' and self.good < 3):
            self.phase = 'CHECK'
            return
        self.phase = 'FUSED'
        self.last = stamp
        return 'ndt', fix
