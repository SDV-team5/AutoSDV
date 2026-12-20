"""Time-aligned NDT correction checks for manual localization tests."""
from collections import deque
import math
import xml.etree.ElementTree as ET

from stage_course import Course


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_xy_yaw(msg):
    pose = msg.pose.pose
    q = pose.orientation
    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if msg.header.frame_id != 'map' or not .99 <= norm <= 1.01:
        return None
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), norm-2*(q.y*q.y+q.z*q.z))
    point = (pose.position.x, pose.position.y, yaw)
    if (all(map(math.isfinite, point)) and math.isfinite(pose.position.z)
            and all(map(math.isfinite, msg.pose.covariance))):
        return point
    return None


class GuardedGate:
    """Manual trial only. Reject inconsistent fixes anywhere, including the elevator."""

    def __init__(self):
        self.reset(False)

    def reset(self, initialized):
        self.initialized = initialized
        self.phase = 'CHECK' if initialized else 'WAIT'
        self.history = deque(maxlen=100)
        self.pending = None
        self.now = self.last_forward = self.first_odom = None
        self.twist = self.last_ndt = self.last_good = -math.inf
        self.good = 0
        self.reason = ''

    def stop(self, reason):
        self.phase, self.reason = 'STOP', reason

    def tick(self, now):
        if self.now is not None and now < self.now-.01:
            self.reset(False)
        self.now = now
        if self.phase in ('WAIT', 'STOP'):
            return
        if self.last_forward is None:
            if self.first_odom is not None and now-self.first_odom > 1.5:
                self.stop('initial NDT fixes inconsistent or missing')
            return
        if now-self.twist > .5 or now-self.history[-1][0] > .5:
            self.stop('stale EKF or wheel/gyro twist')
        elif now-self.last_forward > 1.5:
            self.stop('no verified NDT correction for 1.5 s')
        elif now-self.last_forward > .5 and self.phase == 'FUSED':
            self.phase = 'CHECK'
            self.good = 0

    def odometry(self, stamp, point):
        if self.phase in ('WAIT', 'STOP') or not -.05 <= self.now-stamp <= .3:
            return
        if self.history and stamp <= self.history[-1][0]:
            return
        if point is None:
            return self.stop('invalid EKF pose')
        if self.first_odom is None:
            self.first_odom = stamp
        self.history.append((stamp, *point))
        return True

    def at_scan(self, stamp):
        # Compare poses at the scan time, not the later NDT publication time.
        newer = None
        for a, x, y, h in reversed(self.history):
            if a == stamp:
                return x, y, h
            if a < stamp:
                if newer is None or newer[0]-a > .15:
                    return None
                b, xx, yy, hh = newer
                f = (stamp-a)/(b-a)
                return x+f*(xx-x), y+f*(yy-y), h+f*wrap(hh-h)
            newer = a, x, y, h
        return None

    def consistent(self, stamp, point):
        ref = self.at_scan(stamp)
        return (point is not None and ref is not None and 0. <= self.now-stamp <= .35
                and -.05 <= self.now-self.twist <= .3
                and math.dist(point[:2], ref[:2]) <= .15
                and abs(wrap(point[2]-ref[2])) <= math.radians(6))

    def accept(self, stamp, point):
        if self.phase in ('WAIT', 'STOP') or not self.last_ndt < stamp <= self.now:
            return False
        self.last_ndt = stamp
        if not self.consistent(stamp, point):
            self.good = 0
            self.phase = 'CHECK'
            return False
        self.good = self.good+1 if stamp-self.last_good <= .3 else 1
        self.last_good = stamp
        if self.good < 3:
            self.phase = 'CHECK'
            return False
        self.phase = 'FUSED'
        self.last_forward = stamp
        return True

    def sample(self, key, now, stamp, msg):
        """Return the original NDT message when its timestamp has a matching EKF interval."""
        self.tick(now)
        if self.phase in ('WAIT', 'STOP'):
            return
        if key == 'ekf':
            self.odometry(stamp, pose_xy_yaw(msg))
        elif key == 'twist':
            twist = msg.twist.twist
            if (not math.isfinite(twist.linear.x) or not math.isfinite(twist.angular.z)
                    or twist.linear.x < -.03):
                self.stop('invalid twist or reverse motion')
            elif -.05 <= now-stamp <= .3:
                self.twist = max(self.twist, stamp)
        elif key == 'ndt' and 0. <= now-stamp <= .35 and stamp > self.last_ndt:
            # A fast CUDA result can arrive before the next 50 Hz EKF tick.
            if self.pending is None or stamp > self.pending[0]:
                self.pending = stamp, msg
        if self.phase in ('HOLD', 'STOP'):
            self.pending = None
        if self.pending and self.history and self.pending[0] <= self.history[-1][0]:
            scan, fix = self.pending
            self.pending = None
            if self.accept(scan, pose_xy_yaw(fix)):
                return fix

    def status(self):
        if self.phase == 'STOP':
            return f'STOP | {self.reason} | take manual control and reinitialize'
        if self.phase == 'WAIT':
            return 'Waiting for initialization'
        if self.phase == 'CHECK':
            return f'CHECK | corrections withheld | {self.good}/3 consistent fixes'
        return 'FUSED | verified NDT corrections'


class EntryGate(GuardedGate):
    """Keep matching throughout. Only pass fresh, consistent fixes to this test's EKF."""

    def __init__(self, folder):
        self.course = Course(folder)
        osm = ET.parse(folder / 'lanelet2_map.osm')

        def station(lane, node):
            way = osm.find(f"relation[@id='{lane}']/member[@role='centerline']").get('ref')
            refs = [int(n.get('ref')) for n in osm.findall(f"way[@id='{way}']/nd")]
            start = int(self.course.s.searchsorted(self.course.seam[lane]))
            return float(self.course.s[start + refs.index(node)])

        self.start, self.end = station(2424, 6145), station(2435, 31024)
        if not 4.4 < self.end-self.start < 4.8:
            raise ValueError('unexpected 6145 to 31024 section')
        self.reset(False)

    def reset(self, initialized):
        super().reset(initialized)
        self.phase = 'APPROACH' if initialized else 'WAIT'
        self.cut = self.exit_stamp = self.progress = None

    def tick(self, now):
        if self.now is not None and now < self.now-.01:
            self.reset(False)
        self.now = now
        tracking = self.phase in ('HOLD', 'CHECK', 'RESUMED') or (
            self.phase == 'ARMED' and math.isfinite(self.last_good))
        if tracking:
            if now-self.twist > .5 or now-self.history[-1][0] > .5:
                return self.stop('stale EKF or wheel/gyro twist')
        if self.phase in ('HOLD', 'CHECK'):
            if now-self.cut > 20.:
                self.stop('20 s without a verified return to NDT')
            elif self.phase == 'CHECK' and now-self.exit_stamp > 2.:
                self.stop('no consistent NDT fixes after 31024')
        elif tracking and now-self.last_good > 2.:
            self.stop('lost consistent NDT fixes')

    def odometry(self, stamp, point):
        if not super().odometry(stamp, point):
            return
        if self.phase == 'RESUMED':
            return
        try:
            s, distance = self.course.project(*point)
        except ValueError:
            return self.stop('EKF heading inconsistent with route')
        if self.phase == 'APPROACH':
            if s < self.course.seam[2424]:
                return
            if s >= self.start:
                return self.stop('initialize upstream of 6145 on the inbound approach')
            self.phase = 'ARMED'
        if (distance > .25 or abs(wrap(point[2]-self.course.pose(s)[3])) > math.radians(30)
                or (self.progress is not None and not -.15 <= s-self.progress <= .30)):
            return self.stop('lost inbound course or implausible EKF step')
        self.progress = max(self.progress or s, s)
        if self.phase == 'ARMED' and s >= self.start:
            if self.now-self.twist > .3 or self.now-self.last_good > .5:
                return self.stop('missing fresh wheel/gyro twist or NDT on approach')
            self.phase, self.cut = 'HOLD', self.now
        if self.phase == 'HOLD' and s >= self.end:
            self.phase, self.exit_stamp = 'CHECK', stamp
            self.good = 0

    def accept(self, stamp, point):
        if (self.phase in ('WAIT', 'STOP', 'HOLD') or stamp <= self.last_ndt
                or stamp > self.now):
            return False
        self.last_ndt = stamp
        if self.exit_stamp is not None and stamp < self.exit_stamp:
            return False
        if not self.consistent(stamp, point):
            self.good = 0
            return False
        self.good = self.good+1 if stamp-self.last_good <= .3 else 1
        self.last_good = stamp
        if self.phase == 'CHECK':
            if self.good < 3:
                return False
            self.phase = 'RESUMED'
        return True

    def status(self):
        if self.phase == 'STOP':
            return f'STOP | {self.reason} | corrections blocked, restart the manual test'
        if self.phase == 'WAIT':
            return 'Waiting for initialization before 6145'
        if self.phase == 'HOLD':
            return 'HOLD | 6145 to 31024 | wheel/gyro only, NDT observed'
        if self.phase == 'CHECK':
            return f'CHECK | past 31024 | {self.good}/3 consistent NDT fixes'
        if self.now-self.last_good > .5:
            return self.phase + ' | no fresh accepted NDT, check data before moving'
        return self.phase + ' | NDT fusion with position and yaw checks'
