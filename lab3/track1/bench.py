"""Continuous corridor rehearsal using the repository's closed-loop bicycle bench."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from autosdv_waypoint_lab.kinematic_bench import BenchParams, run
from autosdv_waypoint_lab.reference.path_tracker import PathTracker
from autosdv_waypoint_lab.tracker_api import VehicleGeometry
from challenge import MIN_OBSTACLE_GAP, peak_points, turn_points
from field_config import load_config
from course import (BOX_SIZE, BOX_X, BOX_Y, BUMP_X, END, FRONT, HALF_WIDTH, PARK_BOX,
                    PARK_GOAL, REAR, SPEED_START, TURN_BOX, bench_path, write_map)

DWELL = 3.0  # project choice for "wait a few seconds"
STOPPED = 0.03  # m/s, measurement tolerance


def footprint(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + dx*c - dy*s, y + dx*s + dy*c)
            for dx in (-REAR, FRONT) for dy in (-HALF_WIDTH, HALF_WIDTH)]


def clearance(points, box, yaw=0.):
    """Signed margin inside a rectangle rotated about its centre."""
    xmin, xmax, ymin, ymax = box
    if yaw:
        cx, cy = (xmin + xmax)/2, (ymin + ymax)/2
        c, s = math.cos(yaw), math.sin(yaw)
        points = [(cx + c*(x-cx) + s*(y-cy), cy - s*(x-cx) + c*(y-cy)) for x, y in points]
    return min(min(x-xmin, xmax-x, y-ymin, ymax-y) for x, y in points)


class MissionTracker(PathTracker):
    """Speed supervision for the practice path. The obstacle is a test fixture."""
    def __init__(self, vehicle, keep_obstacle):
        super().__init__({}, vehicle)
        self.keep_obstacle = keep_obstacle
        self.stop_margin = load_config().obstacle_stop_margin_m
        self.reset()

    def reset(self):
        self.parked = False
        self.park_wait = 0.
        self.obstacle_present = True
        self.box_wait = 0.
        self.presence = []

    def step(self, state, path, dt):
        cmd = super().step(state, path, dt)
        self.presence.append(self.obstacle_present)
        body = footprint(state.x, state.y, state.yaw)
        if not self.parked:
            gap = PARK_GOAL[0] - state.x
            cmd.speed = min(cmd.speed, max(0., 1.1 * gap))
            stopped_in_bay = clearance(body, PARK_BOX) >= 0 and state.speed < STOPPED
            self.park_wait = self.park_wait + dt if stopped_in_bay else 0.
            self.parked = self.park_wait >= DWELL
        if self.obstacle_present and abs(state.x - BOX_X) < 0.65 and state.y < 1.3:
            gap = min(y for _, y in body) - (BOX_Y + BOX_SIZE/2)
            cmd.speed = min(cmd.speed, max(0., 1.1 * (gap - self.stop_margin)))
            stopped_at_box = state.speed < STOPPED and 0.0 < gap < self.stop_margin + 0.25
            self.box_wait = self.box_wait + dt if stopped_at_box else 0.
            if self.box_wait >= 2.0 and not self.keep_obstacle:
                self.obstacle_present = False
        return cmd


def longest_hold(t, mask):
    start = None
    best = 0.
    for stamp, ok in zip(t, mask):
        if ok:
            if start is None:
                start = stamp
            best = max(best, stamp - start)
        else:
            start = None
    return best


def assess(rows):
    """Score measured poses and speed. Time is in seconds, distances in metres."""
    data = np.asarray(rows, dtype=float)
    if data.ndim != 2 or data.shape[1] != 6 or len(data) < 2 or not np.isfinite(data).all():
        raise ValueError('need at least two finite samples of t, x, y, yaw, speed, obstacle presence')
    t, x, y, yaw, speed, present = data.T
    intervals = np.diff(t)
    timely = bool(np.all((intervals > 0) & (intervals <= .25)))
    bodies = [footprint(*p) for p in zip(x, y, yaw)]
    parked = np.array([clearance(body, PARK_BOX) >= 0 for body in bodies])
    dwell = longest_hold(t, parked & (speed <= STOPPED))
    # Require crossings of the same gate in opposite directions.
    entry = np.flatnonzero((y[:-1] < TURN_BOX[2]) & (y[1:] >= TURN_BOX[2]) & (abs(x[1:] - 24.) < 0.5))
    exit_ = np.flatnonzero((y[:-1] >= TURN_BOX[2]) & (y[1:] < TURN_BOX[2]) & (abs(x[1:] - BOX_X) < 0.5))
    turn_margin = None
    heading_change = turn_s = None
    if len(entry) and len(exit_) and entry[0] < exit_[0]:
        a, b = entry[0]+1, exit_[0]+1
        turn_s = float(t[b]-t[a])
        # The body straddles the entry edge while crossing the gate. Check all
        # four box edges during the turn and the other three during crossings.
        margins = []
        for i in range(a, b + 1):
            # The marked opening has an inbound and an outbound lane.
            crossing_gate = ((abs(x[i]-24.) < .5 and math.sin(yaw[i]) > .96) or
                             (abs(x[i]-BOX_X) < .5 and math.sin(yaw[i]) < -.96))
            lower = -math.inf if crossing_gate else TURN_BOX[2]
            margins.append(clearance(bodies[i], (*TURN_BOX[:2], lower, TURN_BOX[3])))
        turn_margin = min(margins)
        heading_change = math.degrees(math.acos(np.clip(math.cos(yaw[b]-yaw[a]), -1., 1.)))

    corridor = (np.abs(x-BOX_X) < 0.6) & (y < 0) & (y > -23.7)
    obstacle_gap = np.array([min(py for _, py in body) - (BOX_Y+BOX_SIZE/2) for body in bodies])
    approach = corridor & (present > 0)
    gap = float(obstacle_gap[approach].min()) if approach.any() else None
    waited = longest_hold(t, approach & (speed <= STOPPED) & (obstacle_gap < 6.5) & (obstacle_gap > 0))
    cleared = np.any(corridor & (present == 0) & (y < BOX_Y-1))
    # The first three segments end before entry to the westbound speed straight.
    west = (np.abs(y-END[1]) < 0.5) & (np.cos(yaw) < -0.95) & (x <= SPEED_START[0] + 0.02)
    bump = west & (abs(x-BUMP_X) <= 0.25)
    segment = np.flatnonzero(west)
    full_avg = peak = None
    if len(segment) > 1 and t[segment[-1]] > t[segment[0]]:
        a, b = segment[[0, -1]]
        full_avg = float((x[a]-x[b])/(t[b]-t[a]))
        peak = float(max(speed[segment]))
    slow_leg = west & (x >= BUMP_X)
    # Use elapsed time over the first 10 m (rather than the mean of waypoint targets).
    slow_indices = np.flatnonzero(slow_leg)
    avg = None
    if len(slow_indices) > 1:
        a, b = slow_indices[[0,-1]]
        avg = (x[a]-x[b])/(t[b]-t[a])
    bump_error = float(max(abs(speed[bump]-1.))) if bump.any() else None
    pre_max = float(max(speed[~west])) if (~west).any() else None
    stop_error = math.hypot(x[-1]-END[0], y[-1]-END[1])
    at_rest = np.flatnonzero(parked & (speed <= STOPPED))
    approached = departed = False
    if len(at_rest):
        a, b = at_rest[0], at_rest[-1]
        approached = bool(np.any((y[:a] < -0.3) & (yaw[:a] < -0.05) & (speed[:a] > 0.3)))
        departed = (bool(np.any((y[b:] < -0.3) & (yaw[b:] > 0.05) & (x[b:] < 17.)))
                    and bool(np.any((x[b:] > 17.) & (abs(y[b:]) < 0.3))))
    checks = {
        'continuous_odometry': timely,
        'park_wait_and_depart': dwell >= DWELL-0.1 and approached and departed,
        'uturn_in_box': turn_margin is not None and turn_margin >= 0 and heading_change >= 165,
        'stop_wait_and_continue': gap is not None and gap >= MIN_OBSTACLE_GAP and waited >= 1.8 and bool(cleared),
        'speed_cap_segments_1_to_3': pre_max is not None and pre_max <= 1.01,
        'bump_and_peak': bump_error is not None and bump_error <= .05
                         and peak_points(full_avg, peak) > 0 and peak <= 3.00001,
        'finish_stopped': stop_error <= .3 and speed[-1] < STOPPED,
    }
    return dict(checks=checks, parking_s=dwell, uturn_margin_m=turn_margin,
                uturn_heading_deg=heading_change, obstacle_gap_m=gap, obstacle_wait_s=waited,
                uturn_s=turn_s, uturn_points_of_20=turn_points(turn_s, checks['uturn_in_box']),
                slow_leg_avg_mps=avg, bump_max_error_mps=bump_error, full_avg_mps=full_avg,
                peak_mps=peak, peak_points_of_10=peak_points(full_avg, peak),
                final_error_m=stop_error, elapsed_s=float(t[-1]-t[0]))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True, help='output directory for trace, map and metrics')
    ap.add_argument('--keep-obstacle', action='store_true', help='negative control: the box stays on route')
    ap.add_argument('--pose-noise', type=float, default=0, help='simulated localization std dev (m)')
    ap.add_argument('--seed', type=int, default=1)
    args = ap.parse_args()
    if not math.isfinite(args.pose_noise) or args.pose_noise < 0:
        ap.error('--pose-noise must be finite and nonnegative')
    vehicle = VehicleGeometry()
    tracker = MissionTracker(vehicle, args.keep_obstacle)
    result = run(tracker, bench_path(), (0., 0., 0.), vehicle,
                 BenchParams(pose_noise_std=args.pose_noise, seed=args.seed))
    rows = list(zip(result.t, result.x, result.y, result.yaw, result.speed, tracker.presence, strict=True))
    report = assess(rows)
    report.update(model='kinematic bicycle', finished=result.finished, tracker_faults=result.faults,
                  keep_obstacle=args.keep_obstacle, seed=args.seed, pose_noise_m=args.pose_noise)
    if args.keep_obstacle:
        ok = (not result.finished and tracker.obstacle_present and report['obstacle_wait_s'] >= 2.
              and report['obstacle_gap_m'] >= MIN_OBSTACLE_GAP and result.speed[-1] < STOPPED)
    else:
        ok = result.finished and all(report['checks'].values())
    report['passed'] = bool(ok and result.faults == 0)
    write_map(args.out / 'map')
    save_results(args.out, rows, report)
    return 0 if report['passed'] else 1


def save_results(out, rows, report):
    with (out / 'trace.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('t','x','y','yaw','speed_mps','obstacle_present'))
        writer.writerows(rows)
    text = json.dumps(report, indent=2, allow_nan=False, default=lambda value: value.item())
    (out / 'metrics.json').write_text(text + '\n')
    print(text)


if __name__ == '__main__':
    raise SystemExit(main())
