"""Session-local yaw-rate calibration and independent motion checks for Car C."""
from collections import deque
import math

import numpy as np

from ndt_entry import wrap
from turn_scan import same_scene

DEG = math.pi / 180
SMALL = .3 * DEG
MAX_TRIAL_BIAS = 6. * DEG
IMU_TIMEOUT = .30
WHEEL_TIMEOUT = .25
STALE_IMU = 'stale IMU'
STALE_WHEEL = 'stale wheel'
INPUT_TIMEOUTS = (STALE_IMU, STALE_WHEEL, 'gyro stream interrupted', 'wheel stream interrupted')


class Bias:
    """Qualify a bias in STOP only. Never adjust the bias during a drive."""

    def __init__(self):
        self.value = 0.
        self.calibrated = False
        self.stopped = False
        self.recheck = False
        self.fault = ''
        self.raw = self.output = self.estimate = None
        self.last_scan = self.last_wheel = self.last_imu = -math.inf
        self.still = math.inf
        self.samples = deque()
        self.fixes = deque()
        self.rates = deque()
        self.speeds = deque()
        self.track = deque()
        self.clear()

    def clear(self):
        self.samples.clear()
        self.fixes.clear()
        self.reference = self.stationary_rate = self.estimate = None
        self.wait = 'hold still for wheel and LiDAR checks'

    def set_stop(self, stopped):
        if self.stopped != stopped:
            self.stopped = stopped
            self.recheck = False
            self.clear()

    def fail(self, reason):
        self.recheck = False
        if not self.fault:
            self.fault = reason
        self.calibrated = False
        self.clear()
        self.track.clear()

    def stale_input(self, now):
        if not -.05 <= now-self.last_imu <= IMU_TIMEOUT:
            return STALE_IMU
        if not -.05 <= now-self.last_wheel <= WHEEL_TIMEOUT:
            return STALE_WHEEL
        return ''

    def wheel(self, t, v):
        if t <= self.last_wheel:
            return
        if not math.isfinite(v):
            self.fail('invalid wheel speed')
            return
        if self.calibrated and t-self.last_wheel > WHEEL_TIMEOUT:
            self.fail('wheel stream interrupted')
        if t-self.last_wheel > .2 or abs(v) >= .03:
            self.still = t
            self.clear()
        self.last_wheel = t
        self.speeds.append((t, v))
        while self.speeds and t-self.speeds[0][0] > 3.:
            self.speeds.popleft()

    def scan(self, t, points):
        if t <= self.last_scan:
            return
        if self.calibrated and t-self.last_scan > .5:
            self.fail('LiDAR stream interrupted')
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
        start, end = self.samples[0][0], self.samples[-1][0]
        if end-start < .8 or abs(t-end) > .3:
            return
        recent = np.array([v for stamp, v in self.samples if stamp >= end-.8])
        median = float(np.median(recent))
        self.estimate = median
        # Zero-rate updates only at scan-confirmed rest. Keep checking the
        # unmodified input so a sensor reset cannot hide behind the zero.
        self.stationary_rate = median if self.quiet(recent) else None
        if abs(median) > MAX_TRIAL_BIAS:
            self.fail('stationary gyro exceeds trial range')
            return
        if self.calibrated:
            if abs(median-self.value) > SMALL:
                self.fail('stationary gyro changed')
            elif self.stationary_rate is None:
                self.fail('stationary gyro unstable')
                # In STOP, vibration can interrupt verification of an already
                # learned offset. Only the same offset may be revalidated.
                self.recheck = self.stopped
            return
        if not self.stopped:
            self.wait = 'select STOP before gyro calibration'
            return
        if self.stationary_rate is None:
            self.wait = 'unstable stationary gyro'
            return
        self.qualify(end)

    @staticmethod
    def quiet(rates):
        deviations = np.abs(rates-np.median(rates))
        return (1.4826*np.median(deviations) <= .35*DEG and
                np.percentile(deviations, 95) <= .8*DEG)

    def qualify(self, end):
        # Use successive, disjoint time intervals. Reserve the final interval
        # for validation, including after a fault or a camera restart.
        if abs(self.estimate-self.value) > .12*DEG:
            self.recheck = False
        extended = not self.recheck and (abs(self.estimate) > SMALL or bool(self.fault))
        count, duration = (3, 2.) if extended else (2, 1.5)
        span = count*duration
        begin = end-span
        self.wait = f'collecting {span:g} s of stationary data'
        if self.samples[0][0] > begin:
            return
        samples = np.array(self.samples)
        medians = []
        for i in range(count):
            lo = begin+i*duration
            rates = samples[(samples[:, 0] > lo) & (samples[:, 0] <= lo+duration), 1]
            if len(rates) < 30*duration or not self.quiet(rates):
                self.wait = 'insufficient or noisy IMU samples'
                return
            medians.append(float(np.median(rates)))
        candidate = float(np.mean(medians[:-1]))
        if self.recheck:
            candidate = self.value
        if (max(medians)-min(medians) > .12*DEG
                or max(abs(x-candidate) for x in medians) > .12*DEG
                or abs(candidate) > (MAX_TRIAL_BIAS if extended or self.recheck else SMALL)):
            self.wait = 'inconsistent gyro windows'
            return
        if np.ptp(samples[samples[:, 0] > begin, 1]) < .01*DEG:
            self.wait = 'constant gyro signal, check sensor'
            return
        # Only actual accepted NDT observations qualify a stop. A wall
        # fallback or an EKF prediction cannot authorize recalibration.
        self.wait = 'need stable NDT observations throughout calibration'
        fixes = [(t, p) for t, p in self.fixes if begin-.2 <= t <= end+.1]
        if (len(fixes) < 7*span or fixes[0][0] > begin+.2 or end-fixes[-1][0] > .3
                or any(b[0]-a[0] > .3 for a, b in zip(fixes, fixes[1:]))):
            return
        anchor = fixes[0][1]
        if any(math.dist(p[:2], anchor[:2]) > .04 or abs(wrap(p[2]-anchor[2])) > .75*DEG
               for _, p in fixes):
            return
        self.value = candidate
        self.calibrated = True
        self.recheck = False
        self.fault = ''
        self.wait = ''
        self.track.clear()

    def correct(self, t, rate):
        if t <= self.last_imu:
            return None
        if not math.isfinite(rate):
            self.fail('nonfinite gyro')
            return None
        if self.calibrated and t-self.last_imu > IMU_TIMEOUT:
            self.fail('gyro stream interrupted')
        if t-self.last_imu > .15:
            self.clear()
        self.raw, self.last_imu = rate, t
        self.output = rate-self.value
        if self.reference is not None and abs(t-self.last_scan) < .35 and abs(t-self.last_wheel) < .2:
            self.samples.append((t, rate))
            while self.samples and t-self.samples[0][0] > 6.4:
                self.samples.popleft()
            if self.stationary_rate is not None and abs(rate-self.stationary_rate) < DEG:
                self.output = 0.
        self.rates.append((t, self.output))
        while self.rates and t-self.rates[0][0] > 3.:
            self.rates.popleft()
        return self.output

    @staticmethod
    def integral(samples, start, end):
        if not samples or samples[0][0] > start or samples[-1][0] < end:
            return None
        times, values = np.asarray(samples).T
        if np.any((np.diff(times) > .15) & (times[:-1] < end) & (times[1:] > start)):
            return None
        x = np.r_[start, times[(times > start) & (times < end)], end]
        y = np.interp(x, times, values)
        return float(np.dot(np.diff(x), (y[:-1]+y[1:])*.5))

    def observation(self, t, source, pose):
        """Compare acquisition-time LiDAR motion with wheel and gyro integrals."""
        if source == 'ndt' and self.stopped and self.reference is not None:
            self.fixes.append((t, pose))
            while self.fixes and t-self.fixes[0][0] > 7.:
                self.fixes.popleft()
        if not self.calibrated:
            return
        if self.track and t <= self.track[-1][0]:
            return
        self.track.append((t, pose))
        while self.track and t-self.track[0][0] > 1.6:
            self.track.popleft()
        # IMU delivery can lag the scan. Evaluate the latest common timestamp.
        common = min(self.last_imu, self.last_wheel)
        end = next(((u, p) for u, p in reversed(self.track) if u <= common), None)
        if end is None or end[0]-self.track[0][0] < 1.:
            return
        start, a = self.track[0]
        u, b = end
        yaw = self.integral(self.rates, start, u)
        distance = self.integral(self.speeds, start, u)
        if yaw is None or distance is None:
            if not self.stopped:
                self.fail('gap in gyro or wheel history')
            return
        # Compare displacement with a constant-curvature chord. Do not
        # interpret normal steering as gyro drift.
        observed = wrap(b[2]-a[2])
        chord = abs(distance)*np.sinc(observed/(2*math.pi))
        if abs(wrap(observed-yaw)) > 4.*DEG:
            self.fail('gyro and LiDAR heading disagree')
        elif abs(math.dist(a[:2], b[:2])-chord) > .20:
            self.fail('wheel and LiDAR displacement disagree')
