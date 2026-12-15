"""Track 1 stage coordinates, permission state and speed ceiling, independent of ROS."""
import hashlib
import math

import numpy as np
import yaml

from marked_bench import road_chain

SLOW = 0.50
APPROACH = 1.0
MAX_SPEED = 2.0
CRUISE = 1.985  # allow a little tracking error below the 2 m/s ceiling
BUMP_HALF = .50  # provisional extra distance each side of the mapped centre
HOLD = .75
STOPPED = .03
STATUS_TOPIC = '/track1/stages/status'


def map_key(folder):
    digest = hashlib.sha256()
    for name in ('lanelet2_map.osm', 'track.yaml', 'pointcloud_map.pcd', 'map_projector_info.yaml'):
        digest.update((folder / name).read_bytes())
    return 'track1-' + digest.hexdigest()[:20]


class Course:
    """Arc length is always in route order, including the two overlapping corridor legs."""
    def __init__(self, folder):
        track = yaml.safe_load((folder / 'track.yaml').read_text())
        lanes = road_chain(folder)
        if track.get('stage_protocol') != 1:
            raise ValueError('staged operation needs v3.1 or v3.2')
        self.key = map_key(folder)
        self.ids = [lane.id for lane in lanes]
        lines = [lane.mapped_centerline for lane in lanes]
        self.points = np.vstack([p[:-1] for p in lines] + [lines[-1][-1:]])
        self.delta = np.diff(self.points[:, :2], axis=0)
        self.ds = np.linalg.norm(self.delta, axis=1)
        self.s = np.r_[0., np.cumsum(self.ds)]
        self.heading = np.arctan2(self.delta[:, 1], self.delta[:, 0])
        seams = np.cumsum([0] + [len(p)-1 for p in lines])
        self.seam = {k: self.s[i] for k, i in zip(self.ids, seams[:-1], strict=True)}
        self.limits = np.array([float(l.tags['speed_limit'])/3.6 for l in lanes])
        self.starts = self.s[seams[:-1]]
        self.start = self.project(**track['start_pose'])[0]
        self.gates = {1: self.start, 2: self.seam[2424], 3: self.seam[2255], 4: self.seam[2385]}
        self.finish = self.project(**track['goal_pose'])[0]
        self.goal = {i: self.gates[i+1]-.85 for i in (1, 2, 3)}
        self.goal[4] = self.finish
        self.bump = self.project(*track['segment4_marks_xy']['bump_centre'])[0]
        self.fast = max(self.bump+BUMP_HALF, self.seam[2410]+.10)
        self.brake_end = self.seam[2417]
        if not self.gates[4] < self.bump < self.fast < self.brake_end < self.finish:
            raise ValueError('inconsistent Stage 4 marks')

    def pose(self, s):
        i = int(np.clip(np.searchsorted(self.s, s, side='right')-1, 0, len(self.ds)-1))
        p = self.points[i] + (s-self.s[i])/self.ds[i]*(self.points[i+1]-self.points[i])
        return (*map(float, p), float(self.heading[i]))

    def project(self, x, y, yaw=None, previous=None, window=1.):
        diff = [x, y] - self.points[:-1, :2]
        f = np.clip(np.sum(diff*self.delta, axis=1)/self.ds**2, 0, 1)
        s = self.s[:-1] + f*self.ds
        dist = np.linalg.norm(diff-f[:, None]*self.delta, axis=1)
        score = dist.copy()
        if yaw is not None:
            cos = np.cos(self.heading-yaw)
            score += .25*(1-cos)
            score[cos < .60] = np.inf
        if previous is not None:
            score[np.abs(s-previous) > window] = np.inf
        i = np.argmin(score)
        if not np.isfinite(score[i]):
            raise ValueError('pose or heading inconsistent with route')
        return float(s[i]), float(dist[i])

    def limit(self, s):
        return float(self.limits[max(0, np.searchsorted(self.starts, s, side='right')-1)])


class Governor:
    """Publish ceilings only. Autoware retains trajectory generation, braking and obstacle stops."""
    def __init__(self, course, first, through):
        if not 1 <= first <= through <= 4:
            raise ValueError('expected 1 <= first <= through <= 4')
        self.course = course
        self.stage, self.through = first, through
        self.waiting = first
        self.rest = None
        self.start_time = None
        self.last = None
        self.ramp = APPROACH
        self.fast_since = None
        self.best_hold = 0.
        self.phase = 'hold'

    def ready(self, t):
        return self.waiting is not None and self.rest is not None and t-self.rest >= HOLD

    def grant(self, t):
        if not self.ready(t):
            raise ValueError('permission requires a fresh stationary hold')
        self.stage = self.waiting
        self.waiting = self.rest = None

    def step(self, t, s, speed):
        if not all(math.isfinite(v) for v in (t, s, speed)):
            raise ValueError('nonfinite observation')
        dt = .0 if self.last is None else min(.10, t-self.last)
        if dt < 0:
            raise ValueError('time reversed')
        self.last = t
        c = self.course
        if self.waiting is None and self.stage < self.through:
            nxt = self.stage+1
            # Start the stop upstream of the seam, including the front overhang.
            if c.gates[nxt]-s <= 1.15 + speed**2/1.6:
                self.waiting = nxt
        if self.waiting is not None:
            if self.waiting > 1 and s > c.gates[self.waiting]-.38:
                raise ValueError('permission line too close or crossed')
            if abs(speed) >= STOPPED:
                self.rest = None
            elif self.rest is None:
                self.rest = t
            self.phase = 'hold'
            return 0.
        if self.stage < 4:
            self.phase = 'course'
            return min(SLOW, c.limit(s))
        if s < c.gates[4]:
            self.phase = 'run-up'
            return min(.69, c.limit(s))
        if self.start_time is None:
            self.start_time = t
        if s < c.fast:
            self.phase = 'bump' if s >= c.bump-BUMP_HALF else 'average'
            # Correct an early arrival. Never catch up by overspeeding on the bump.
            error = (s-c.gates[4])-APPROACH*(t-self.start_time)
            target = APPROACH if self.phase == 'bump' else max(.85, APPROACH-.35*max(0., error))
        else:
            # Bound acceleration and plan the return to the lower 2417 limit.
            # Allow for feedback and selector delay before the terminal lane.
            remaining = max(0., c.brake_end-s-.55-.35*abs(speed))
            braking = math.sqrt(SLOW**2 + 2*.55*remaining)
            self.ramp = min(self.ramp+.88*dt, CRUISE, abs(speed)+.30)
            target = min(self.ramp, braking)
            self.phase = 'brake' if braking < self.ramp or s >= c.brake_end else 'fast'
            # Count only uninterrupted measured time. The stopping envelope
            # wins even if there is insufficient road left for a full second.
            if MAX_SPEED-.05 <= abs(speed) <= MAX_SPEED and s < c.brake_end:
                if self.fast_since is None:
                    self.fast_since = t
                self.best_hold = max(self.best_hold, t-self.fast_since)
                if self.phase == 'fast' and self.best_hold >= 1.:
                    self.phase = 'hold met'
            else:
                self.fast_since = None
        return min(target, c.limit(s), MAX_SPEED)
