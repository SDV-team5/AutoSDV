"""Car C v4.6 trial. Reject a bad 6-DoF fix, never flatten or synthesize it."""
from collections import deque
import math
from statistics import median

import numpy as np

from ndt_entry import wrap

DEG = math.pi / 180
# The measured start offset is a sanity check on calibration, not a fixed map Z.
OFFSET_PRIOR = .264
MAX_Z_ERROR = .12
MAX_TILT = 8 * DEG
MAX_MOTION_ERROR = .20
MAX_YAW_ERROR = 4 * DEG
MAX_GAP = .15


def displacement(imu, wheels, begin, end, heading):
    """Integrate signed wheel speed and yaw rate between two LiDAR acquisitions."""
    if not begin < end:
        return None
    series = []
    for history in (imu, wheels):
        if not history or history[0][0] > begin or history[-1][0] < end:
            return None
        t, value = np.asarray(history).T
        if np.any((np.diff(t) > MAX_GAP) & (t[:-1] < end) & (t[1:] > begin)):
            return None
        series.append((t, value))
    grid = np.linspace(begin, end, 51)
    rate, speed = (np.interp(grid, *samples) for samples in series)
    dt = (end-begin)/50
    dh = (rate[:-1]+rate[1:])*(dt/2)
    yaw = heading + np.cumsum(dh) - dh/2
    ds = (speed[:-1]+speed[1:])*(dt/2)
    return float(ds @ np.cos(yaw)), float(ds @ np.sin(yaw)), float(dh.sum())


class PlaneGuard:
    """One initialization epoch. A fault can only clear with a new stationary initialization."""

    def __init__(self, course):
        self.course = course
        self.wheel, self.imu = deque(maxlen=160), deque(maxlen=512)
        self.calibration = deque(maxlen=60)
        self.accepted = deque(maxlen=16)
        self.offset = self.progress = None
        self.last_seen = -math.inf
        self.fault = ''
        self.wait = 'hold STOP for stationary calibration'
        self.metrics = {}
        self.rejected = 0

    def stop(self, reason):
        self.fault = self.fault or reason
        return False

    def sensor(self, name, stamp, value):
        history = getattr(self, name)
        if not math.isfinite(value) or not math.isfinite(stamp):
            return self.stop('invalid '+name)
        if history and stamp <= history[-1][0]:
            return False
        if history and stamp-history[-1][0] > MAX_GAP and self.offset is None:
            self.calibration.clear()
        history.append((stamp, value))
        while stamp-history[0][0] > 3.:
            history.popleft()
        if name == 'wheel' and abs(value) >= .03 and self.offset is None:
            self.calibration.clear()
        return True

    def reject(self, reason):
        self.calibration.clear()
        self.wait = reason
        self.rejected += 1
        if self.offset is not None and self.rejected >= 2:
            self.stop(reason)
        return False

    def calibrate(self, t, pose, offset, stopped):
        if not stopped:
            return self.stop('left STOP before calibration')
        if abs(offset-OFFSET_PRIOR) > .08:
            return self.reject('unexpected v4.6 height at rest')
        if self.calibration:
            first = self.calibration[0][1]
            if (t-self.calibration[-1][0] > .2 or math.dist(pose[:2], first[:2]) > .06
                    or abs(wrap(pose[2]-first[2])) > 2*DEG):
                self.calibration.clear()
        self.calibration.append((t, pose, offset))
        self.wait = 'need 2 s of stationary NDT, wheel and IMU'
        if len(self.calibration) < 16 or t-self.calibration[0][0] < 2.:
            return False
        if displacement(self.imu, self.wheel, t-2., t, pose[2]) is None:
            return False
        rates = [v for u, v in self.imu if t-2 <= u <= t]
        speeds = [v for u, v in self.wheel if t-2 <= u <= t]
        offsets = [v for _, _, v in self.calibration]
        if (len(rates) < 60 or len(speeds) < 20 or max(map(abs, speeds)) >= .03
                or abs(median(rates)) > .005 or np.percentile(np.abs(rates), 95) > .03
                or max(offsets)-min(offsets) > .06):
            return False
        self.offset = median(offsets)
        self.accepted.extend((u, p) for u, p, _ in self.calibration if t-u <= .75 and u < t)
        return True

    def evaluate(self, t, pose, prediction, stopped):
        """Pose order is x, y, yaw, z, roll, pitch. Predictions must be aligned to t."""
        if self.fault or t <= self.last_seen:
            return False
        self.last_seen = t
        self.metrics = {}
        if not math.isfinite(t) or not all(map(math.isfinite, pose)):
            return self.stop('invalid NDT pose')
        x, y, yaw, z, roll, pitch = pose
        try:
            s, distance = self.course.project(x, y, yaw, previous=self.progress, window=.8)
        except ValueError:
            return self.reject('NDT projection failed')
        road = self.course.pose(s)
        offset = z-road[2]
        tilt = max(abs(roll), abs(pitch))
        dz = offset-(OFFSET_PRIOR if self.offset is None else self.offset)
        self.metrics.update(dz=dz, tilt=tilt/DEG, s=s)
        if distance > .32 or abs(wrap(yaw-road[3])) > 30*DEG:
            return self.reject('NDT outside corridor')
        if abs(dz) > MAX_Z_ERROR or tilt > MAX_TILT:
            return self.reject('NDT height or tilt')
        if prediction is None or not all(map(math.isfinite, prediction)):
            return self.reject('no EKF at scan time')
        if (math.dist(pose[:2], prediction[:2]) > .18
                or abs(wrap(yaw-prediction[2])) > 6*DEG
                or abs(z-prediction[3]) > .18 or max(map(abs, prediction[4:])) > MAX_TILT):
            return self.reject('NDT and aligned EKF disagree')
        if self.offset is None:
            if not self.calibrate(t, pose, offset, stopped):
                return False
        else:
            # Compare to an accepted observation. Rejected fixes must never become anchors.
            if t-self.accepted[-1][0] > .5:
                return self.stop('verified observation gap')
            u, anchor = min(self.accepted, key=lambda row: abs(t-row[0]-.5))
            if not .35 <= t-u <= .65:
                return self.reject('no motion anchor')
            delta = displacement(self.imu, self.wheel, u, t, anchor[2])
            if delta is None:
                return self.reject('wheel or gyro history gap')
            dx, dy, dh = delta
            err = math.hypot(x-anchor[0]-dx, y-anchor[1]-dy)
            angle = abs(wrap(yaw-anchor[2]-dh))
            self.metrics.update(xy=err, yaw=angle/DEG)
            if err > MAX_MOTION_ERROR or angle > MAX_YAW_ERROR:
                return self.reject('NDT and wheel/gyro motion disagree')
        self.wait, self.rejected = '', 0
        self.progress = s
        self.accepted.append((t, pose))
        return True


class LowSpeed:
    """Shape only the upper bound. Never delay stops, braking or a tighter limit."""
    def __init__(self):
        self.previous = self.over_since = None
        self.cap = 0.

    def step(self, now, speed, requested):
        dt = now-self.previous if self.previous is not None else 0.
        self.previous = now
        if not all(map(math.isfinite, (now, speed, requested))) or not 0 <= requested <= .35:
            raise ValueError('invalid trial speed')
        if dt < 0 or dt > .25:
            raise ValueError('speed heartbeat gap')
        if requested == 0.:
            self.cap = 0.
            self.over_since = None
            return 0.
        # Initial ceiling is just above the 0.25 m/s smoother engagement parameter.
        if abs(speed) < .03 or not self.cap:
            self.cap = min(requested, .26)
        else:
            self.cap = min(requested, self.cap+.06*dt)
        if abs(speed) > requested+.14:
            if self.over_since is None:
                self.over_since = now
            if now-self.over_since >= .25:
                raise ValueError('sustained wheel overspeed')
        else:
            self.over_since = None
        return self.cap
