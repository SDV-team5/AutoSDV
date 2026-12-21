"""Track 1 stage coordinates, permission state and speed ceiling, independent of ROS."""
import hashlib
import math

import numpy as np
import yaml

from marked_bench import road_chain

SLOW = 0.50
APPROACH = 1.0
MAX_SPEED = 2.5
TARGET_AVERAGE = 1.05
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
            raise ValueError('staged operation needs v3.1, v3.2, v3.3, v3.4, v4.1, v4.2 or v4.3')
        self.key = map_key(folder)
        self.rc_avoidance = track.get('rc_avoidance', False)
        self.ids = [lane.id for lane in lanes]
        lines = [lane.mapped_centerline for lane in lanes]
        self.points = np.vstack([p[:-1] for p in lines] + [lines[-1][-1:]])
        self.delta = np.diff(self.points[:, :2], axis=0)
        self.ds = np.linalg.norm(self.delta, axis=1)
        self.s = np.r_[0., np.cumsum(self.ds)]
        self.heading = np.arctan2(self.delta[:, 1], self.delta[:, 0])
        seams = np.cumsum([0] + [len(p)-1 for p in lines])
        self.seam = {k: self.s[i] for k, i in zip(self.ids, seams[:-1], strict=True)}
        self.turn_dr_entry_lead_m = float(track.get('turn_dr_entry_lead_m', 1.4))
        if not 0. < self.turn_dr_entry_lead_m <= 4.:
            raise ValueError('invalid turn_dr entry distance')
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

    def obstacle_zone(self, s):
        # Only use the straight-ahead clearance check on the Stage 3 straight.
        return self.seam[2355] <= s < self.seam[2365]

    def limit(self, s):
        return float(self.limits[max(0, np.searchsorted(self.starts, s, side='right')-1)])


class Governor:
    """Publish ceilings only. Autoware retains trajectory generation, braking and obstacle stops."""
    def __init__(self, course, first, through, max_speed=MAX_SPEED, course_speed=SLOW,
                 target_average=TARGET_AVERAGE):
        if not 1 <= first <= through <= 4:
            raise ValueError('expected 1 <= first <= through <= 4')
        if not 0. < max_speed <= 3. or not 0. < course_speed <= 1. or not 1. <= target_average <= 3.:
            raise ValueError('invalid speed settings')
        self.max_speed = max_speed
        self.slow = min(course_speed, max_speed)
        self.target_average = target_average
        self.target_time = (course.finish-course.gates[4])/target_average
        self.average = 0.
        self.time_left = self.target_time
        # Bind the heartbeat to the limits too. Mismatched terminals must wait at zero.
        self.key = f'{course.key}/{float(max_speed)}/{float(course_speed)}/{float(target_average)}'
        self.course = course
        self.stage, self.through = first, through
        self.waiting = first
        self.rest = None
        self.start_time = None
        self.last = None
        self.tail_cut = 0.
        self.ramp = APPROACH
        self.peak = 0.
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
            return min(self.slow, c.limit(s))
        if s < c.gates[4]:
            self.phase = 'run-up'
            return min(.69, c.limit(s), self.max_speed)
        self.peak = max(self.peak, abs(speed))
        if self.start_time is None:
            self.start_time = t
        elapsed = t-self.start_time
        self.time_left = self.target_time-elapsed
        self.average = (s-c.gates[4])/elapsed if elapsed > 0 else 0.
        if s < c.fast:
            self.phase = 'bump' if s >= c.bump-BUMP_HALF else 'average'
            target = APPROACH
        elif s >= c.brake_end:
            # Budget the final half second for stopping. Reduce the request
            # further when the car is still coasting above the finish pace.
            self.phase = 'finish'
            needed = max(0., c.finish-s)/max(.05, self.time_left-.5)
            target = min(max(SLOW, needed), max(0., c.limit(s)-.021))
            # Carry excess coasting speed through the seam. The correction
            # can only reduce the pace and decays below the finish speed.
            self.tail_cut = max(0., min(.22, self.tail_cut + dt*.70*(abs(speed)-.54)))
            target = max(.23, target-self.tail_cut-.25*max(0., abs(speed)-target))
        else:
            # Allow 0.84 m and 350 ms for feedback lag before the 2417 seam.
            remaining = max(0., c.brake_end-s-.84-.35*abs(speed))
            # Aim lower while the wheels are still fast. Ease back to the
            # finish pace when the car has actually slowed down.
            coast = .90*max(0., abs(speed)-.49)
            terminal = min(max(.32, .47-coast), c.limit(c.brake_end))
            braking = math.sqrt(terminal**2 + 2*.76*remaining)
            # Back off slightly once close to the peak to limit overshoot.
            reserve = .025 if self.max_speed > APPROACH and self.peak > self.max_speed-.10 else 0.
            # Build speed earlier on the 12.85 m straight, retaining the braking envelope.
            self.ramp = min(self.ramp + 1.60*dt, self.max_speed-reserve, abs(speed) + .60)
            target = min(self.ramp, braking)
            if remaining <= 0.:
                self.tail_cut = min(.22, max(0., self.tail_cut + dt*.70*(abs(speed)-.53)))
            self.phase = 'brake' if braking < self.ramp else 'fast'
        return min(target, c.limit(s), self.max_speed)
