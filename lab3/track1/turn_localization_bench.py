"""Closed-loop bicycle sensitivity test on the elevator map, without ROS or a car."""
import argparse
from collections import deque
import csv
import math
from pathlib import Path
import random

import numpy as np
import yaml

from autosdv_waypoint_lab.kinematic_bench import BenchParams, run
from autosdv_waypoint_lab.path import CoursePath
from autosdv_waypoint_lab.reference.path_tracker import PathTracker
from autosdv_waypoint_lab.tracker_api import VehicleGeometry, VehicleState, TrackerCommand
from bench import footprint
from compare_turns import section
from map_dir import map_directory
from marked_bench import outside_road, turn_metrics, turn_wall_margin
from ndt_entry import GuardedGate, wrap
from stage_course import Course


class LocalizedTracker:
    """Synthetic 10 Hz poses with 100 ms latency. The tracker sees only the estimate."""

    def __init__(self, course, path, mode, bias, scale, accel, seed):
        self.course, self.path, self.mode = course, path, mode
        self.bias, self.scale, self.accel = math.radians(bias), scale, accel
        self.rng = random.Random(seed)
        self.tracker = PathTracker({}, VehicleGeometry())
        self.entry = min(course.seam[i] for i in (2489, 2521))
        self.exit = course.seam[2512]
        self.reset()

    def reset(self):
        self.tracker.reset()
        self.gate = GuardedGate()
        self.gate.reset(True)
        self.previous = self.progress = self.start = self.exit_error = None
        self.tick = 0
        self.queue = deque()
        self.peak = self.duration = self.velocity_error = 0.
        self.rejected = 0

    def step(self, state, path, dt):
        now = 1. + self.tick*dt
        true = (state.x, state.y, state.yaw)
        # Ground truth sets only the experiment boundaries and simulated sensors.
        s, _ = self.course.project(*true[:2], yaw=true[2] if self.progress is None else None,
                                   previous=self.progress, window=.25)
        self.progress = s
        if self.start is None and s >= self.entry:
            self.start = now
        coasting = self.mode in ('wheel', 'imu') and self.start is not None and s < self.exit
        speed = state.speed
        if self.previous is None:
            self.x, self.y, self.yaw = true
        else:
            # Optimistic planar IMU: exact starting speed, perfect gravity compensation,
            # integrated longitudinal acceleration with a constant residual bias.
            if coasting and self.mode == 'imu':
                self.velocity_error += self.accel*dt
            speed = state.speed*(1+self.scale) if self.mode != 'imu' else state.speed+self.velocity_error
            angle = wrap(state.yaw-self.previous.yaw) + self.bias*dt
            self.x += speed*dt*math.cos(self.yaw+angle/2)
            self.y += speed*dt*math.sin(self.yaw+angle/2)
            self.yaw = wrap(self.yaw+angle)
        self.previous = state
        error = math.hypot(self.x-state.x, self.y-state.y)
        if self.start is not None and self.exit_error is None:
            self.duration = now-self.start
            if s >= self.exit:
                self.exit_error = error
                if self.mode in ('wheel', 'imu'):
                    self.gate.reset(True)
                    self.queue.clear()
        if self.mode in ('guarded', 'wheel', 'imu') and not coasting:
            self.gate.tick(now)
        else:
            self.gate.now = now
        self.gate.twist = now
        self.gate.odometry(now, (self.x, self.y, self.yaw))
        if self.tick % 3 == 0:
            # A 28 cm stretch near 2476 is about eight scans at 0.35 m/s.
            bad = self.mode != 'clean' and self.course.seam[2476] <= s < self.course.seam[2476]+.28
            fix = (state.x+self.rng.gauss(0, .01), state.y+self.rng.gauss(0, .01)+(.60 if bad else 0.),
                   wrap(state.yaw+self.rng.gauss(0, .01)))
            if not coasting:
                self.queue.append((now, fix))
        self.tick += 1
        if self.queue and now-self.queue[0][0] >= .1-1e-8:
            stamp, fix = self.queue.popleft()
            if not coasting and (self.mode in ('clean', 'raw') or self.gate.accept(stamp, fix)):
                # Approximate the delayed position and yaw update with a fixed gain.
                x, y, yaw = self.gate.at_scan(stamp)
                self.x += .4*(fix[0]-x)
                self.y += .4*(fix[1]-y)
                self.yaw = wrap(self.yaw+.4*wrap(fix[2]-yaw))
            else:
                self.rejected += 1
        self.peak = max(self.peak, math.hypot(self.x-state.x, self.y-state.y))
        if self.gate.phase == 'STOP':
            return TrackerCommand(0., 0.)
        self.path.update_progress(self.x, self.y)
        return self.tracker.step(VehicleState(self.x, self.y, self.yaw, speed),
                                 self.path.window(1., 6.), dt)


def trial(folder, mode, bias=.09, scale=.02, accel=.01, lag=.27, seed=1):
    points, limits, start = section(folder, True)

    def path():
        return CoursePath(*points.T, limits, closed=False, v_max=.35, decel=.6)

    tracker = LocalizedTracker(Course(folder), path(), mode, bias, scale, accel, seed)
    out = run(tracker, path(), start, params=BenchParams(timeout=65., steer_time_constant=lag))
    if out.faults:
        raise RuntimeError(f'{out.faults} tracker faults in {mode}')
    poses = np.column_stack([out.x, out.y, out.yaw])
    gap = turn_wall_margin(folder, poses)
    bodies = [footprint(*pose) for pose in poses]
    outside = bool(outside_road(bodies, folder).any())
    track = yaml.safe_load((folder/'track.yaml').read_text())
    crossed, turn_s, margin, _ = turn_metrics(track, np.array(out.t), *poses.T, bodies)
    return dict(map=folder.name, mode=mode, bias_dps=bias, scale_error=scale, accel_bias=accel,
                lag_s=lag, seed=seed, finished=out.finished, outside=outside, wall_gap_m=gap,
                turn_s=turn_s, box_gap_m=margin, loop_s=tracker.duration, exit_error_m=tracker.exit_error, peak_error_m=tracker.peak,
                peak_cross_track_m=out.cross_track_max, rejected=tracker.rejected,
                passed=bool(out.finished and tracker.exit_error is not None and not outside and gap
                            and gap > 0 and crossed and margin >= 0 and tracker.peak <= .15
                            and tracker.gate.phase != 'STOP'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=map_directory, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('w', newline='') as output:
        writer = None
        for mode in ('clean', 'raw', 'guarded', 'wheel', 'imu'):
            passed = 0
            for bias, scale, accel in ((0., 0., 0.), (.09, .02, .01), (-.09, -.02, -.01),
                                       (.5, .05, .02), (-.5, -.05, -.02)):
                for seed, lag in enumerate((.10, .27, .40), 1):
                    row = trial(args.map, mode, bias, scale, accel, lag, seed)
                    if writer is None:
                        writer = csv.DictWriter(output, fieldnames=row)
                        writer.writeheader()
                    writer.writerow(row)
                    passed += row['passed']
            print(f'{args.map.name} {mode} {passed}/15', flush=True)


if __name__ == '__main__':
    main()
