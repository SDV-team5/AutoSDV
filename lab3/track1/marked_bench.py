"""Offline two-bay rehearsal for the hand-marked MTK corridor."""
import argparse
import math
from pathlib import Path

import numpy as np
import yaml

from autosdv_lab3.route import polyline_length, read_lanelets, resample
from autosdv_waypoint_lab.kinematic_bench import run
from autosdv_waypoint_lab.path import CoursePath
from autosdv_waypoint_lab.reference.path_tracker import PathTracker
from autosdv_waypoint_lab.tracker_api import VehicleGeometry
from bench import STOPPED, clearance, footprint, longest_hold, save_results
from autosdv_lab3.pointcloud_io import read_pcd
from course import BOX_SIZE, FRONT, REAR, HALF_WIDTH
from map_dir import map_directory
from challenge import MIN_OBSTACLE_GAP, peak_points, turn_points
from field_config import DEFAULT_CONFIG, load_config


def sampled_centerline(left, right, resolution):
    """Sample the midpoint between the two boundaries of a lanelet."""
    if not math.isfinite(resolution) or resolution <= 0.:
        raise ValueError('center_line_resolution_m must be finite and positive')
    length = max(polyline_length(left), polyline_length(right))
    count = max(1, math.ceil(length / resolution)) + 1
    return (resample(left[:, :2], count) + resample(right[:, :2], count)) / 2


def reference_centerline(lane, resolution):
    """Use an authored centerline where the marked map supplies one."""
    if lane.mapped_centerline is None:
        return sampled_centerline(lane.left, lane.right, resolution)
    if not math.isfinite(resolution) or resolution <= 0.:
        raise ValueError('center_line_resolution_m must be finite and positive')
    points = lane.mapped_centerline[:, :2]
    count = max(2, math.ceil(polyline_length(points) / resolution) + 1)
    return resample(points, count)


def road_chain(folder):
    """Order the single open road by shared boundary nodes, never by XY proximity."""
    lanes = list(read_lanelets(str(folder / 'lanelet2_map.osm')).values())
    starts = [b for b in lanes if not any(b.follows(a) for a in lanes)]
    if len(starts) != 1:
        raise ValueError('expected one start on the open MTK route')
    chain = starts
    for _ in range(len(lanes) - 1):
        successors = [b for b in lanes if b.follows(chain[-1])]
        if len(successors) != 1 or any(a.id == successors[0].id for a in chain):
            raise ValueError('expected a continuous route without forks')
        chain.append(successors[0])
    if any(a.follows(chain[-1]) for a in chain):
        raise ValueError('expected an open route without loops')
    return chain


def course_from_map(folder, track):
    chain = road_chain(folder)
    centers = [a.centre for a in chain]
    if 'center_line_resolution_m' in track:
        centers = [reference_centerline(a, track['center_line_resolution_m']) for a in chain]
    p = np.vstack([c[:-1] for c in centers] + [centers[-1][-1:]])
    v = np.concatenate([np.full(len(c)-1, float(a.tags['speed_limit']) / 3.6)
                        for a, c in zip(chain, centers, strict=True)] + [[float(chain[-1].tags['speed_limit']) / 3.6]])
    def nearest(pose):
        return np.linalg.norm(p - [pose['x'], pose['y']], axis=1).argmin()
    a, b = nearest(track['start_pose']), nearest(track['goal_pose'])
    p = p[a:b+1].copy()
    p[0], p[-1] = ([track[k]['x'], track[k]['y']] for k in ('start_pose', 'goal_pose'))
    return CoursePath(*p.T, v[a:b+1], closed=False, v_max=3., decel=.6)


class MarkedTracker(PathTracker):
    def __init__(self, vehicle, track, stop_margin, max_speed=2.):
        super().__init__({}, vehicle)
        self.track = track
        self.stop_margin = stop_margin
        self.max_speed = max_speed

    def reset(self):
        self.bay = 0
        self.dwell = 0.
        self.wait = 0.
        self.present = True
        self.presence = []

    def step(self, state, path, dt):
        cmd = super().step(state, path, dt)
        cmd.speed = min(cmd.speed, self.max_speed)
        self.presence.append(self.present)
        bays = self.track['parking_poses']
        if self.bay < len(bays):
            pose = bays[self.bay]
            dx, dy = pose['x'] - state.x, pose['y'] - state.y
            gap = dx * math.cos(pose['yaw']) + dy * math.sin(pose['yaw'])
            cmd.speed = min(cmd.speed, max(0., gap))
            box = self.track['parking_boxes_xmin_xmax_ymin_ymax'][self.bay]
            parked = (clearance(footprint(state.x, state.y, state.yaw), box,
                                self.track.get('course_yaw_rad', 0.)) >= 0
                      and abs(gap) < .20 and state.speed < STOPPED)
            self.dwell = self.dwell + dt if parked else 0.
            if self.dwell >= self.track['parking_dwell_s']:
                self.bay += 1
                self.dwell = 0.
        ox, oy = self.track['temporary_obstacle_xy']
        if self.present and self.bay == len(bays) and abs(state.x - ox) < .6 and state.y > 1.:
            front_y = max(y for _, y in footprint(state.x, state.y, state.yaw))
            gap = oy - BOX_SIZE / 2 - front_y
            cmd.speed = min(cmd.speed, max(0., gap - self.stop_margin))
            stopped = state.speed < STOPPED and 0. < gap <= self.stop_margin + .15
            self.wait = self.wait + dt if stopped else 0.
            if self.wait >= 2.:
                self.present = False
        return cmd


def turn_wall_margin(folder, poses):
    """Minimum planar distance from a sampled vehicle body to observed wall returns."""
    from scipy.spatial import cKDTree
    cloud = read_pcd(str(folder / 'pointcloud_map.pcd')).points
    track = yaml.safe_load((folder / 'track.yaml').read_text())
    height = cloud[:, 2]
    low, high = .55, 1.6
    if 'wall_height_above_road_m' in track:
        # A fixed map-Z slice misses the walls where the scan slopes away.
        low, high = track['wall_height_above_road_m']
        line = np.vstack([lane.mapped_centerline for lane in road_chain(folder)])
        indices = cKDTree(line[:, :2]).query(cloud[:, :2])[1]
        height = height - line[indices, 2]
    walls = cloud[(height >= low) & (height <= high), :2]
    if not len(walls) or not len(poses):
        return None
    tree = cKDTree(walls)
    nearest = tree.query(poses[:, :2])[0]
    radius = math.hypot(max(FRONT, REAR), HALF_WIDTH)
    best = math.inf
    for (x, y, yaw), dist in zip(poses, nearest):
        # The closest point to any part of the body is within this radius.
        pts = walls[tree.query_ball_point([x, y], dist + 2 * radius)] - [x, y]
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = pts @ [c, s], pts @ [-s, c]
        longitudinal = np.maximum(0., np.maximum(dx - FRONT, -REAR - dx))
        lateral = np.maximum(0., abs(dy) - HALF_WIDTH)
        best = min(best, np.hypot(longitudinal, lateral).min())
    return float(best)


def outside_road(bodies, folder):
    """Flag samples with any body edge outside the union of the marked lanelets."""
    return outside_lanes(bodies, read_lanelets(folder / 'lanelet2_map.osm').values())


def outside_lanes(bodies, lanes):
    """Sample all four vehicle edges against the specified set of lanelets."""
    corners = np.asarray(bodies)[:, [0, 1, 3, 2, 0]]
    fractions = np.linspace(0, 1, 9, endpoint=False)
    edges = corners[:, :-1, None] + np.diff(corners, axis=1)[:, :, None] * fractions[None, None, :, None]
    x, y = edges.reshape(-1, 2).T
    inside = np.zeros(len(x), dtype=bool)
    for lane in lanes:
        poly = lane.polygon[:, :2]
        left, bottom = poly.min(axis=0)
        right, top = poly.max(axis=0)
        idx = np.flatnonzero((x >= left) & (x <= right) & (y >= bottom) & (y <= top))
        px, py = x[idx], y[idx]
        hit = np.zeros(len(idx), dtype=bool)
        for (x1, y1), (x2, y2) in zip(poly, np.roll(poly, 1, axis=0)):
            if y1 != y2:
                hit ^= ((y1 > py) != (y2 > py)) & (px < (x2-x1)*(py-y1)/(y2-y1) + x1)
        inside[idx] |= hit
    return (~inside).reshape(len(bodies), -1).any(axis=1)


def turn_offsets(track, x, y):
    """Metres from the elevator loop centre across and along the corridor."""
    cx, cy = track['turn_area_centre_xy']
    heading = track.get('course_yaw_rad', 0.)
    c, s = math.cos(heading), math.sin(heading)
    return c*(x-cx) + s*(y-cy), -s*(x-cx) + c*(y-cy)


def turn_metrics(track, t, x, y, yaw, bodies):
    heading = track.get('course_yaw_rad', 0.)
    dx, dy = turn_offsets(track, x, y)
    inside = np.flatnonzero(dy <= track['nominal_turn_area_width_m'] / 2)
    crossed = (len(inside) > 1 and inside[0] > 0 and inside[-1] < len(y)-1
               and np.all(np.diff(inside) == 1)
               and abs(dx[inside[0]]) < 2 and abs(dx[inside[-1]]) < 2
               and np.sin(yaw[inside[0]]-heading) < -.8 and np.sin(yaw[inside[-1]]-heading) > .8)
    turn_s = turn_gap = None
    if crossed:
        turn_s = float(t[inside[-1]+1]-t[inside[0]])
        # The car may straddle the open gate during entry and exit.
        corners = np.asarray(bodies)[inside]
        tx, ty = turn_offsets(track, corners[:, :, 0], corners[:, :, 1])
        half = track['nominal_turn_area_width_m']/2
        turn_gap = float(min(half-abs(tx).max(), ty.min()+half))
    return crossed, turn_s, turn_gap, dy


def assess_marked(rows, track, folder, field=False):
    data = np.asarray(rows, dtype=float)
    if data.ndim != 2 or data.shape[1] != 6 or len(data) < 2 or not np.isfinite(data).all():
        raise ValueError('expected at least two finite odometry samples')
    t, x, y, yaw, v, present = data.T
    bodies = [footprint(*row) for row in data[:, 1:4]]
    heading = track.get('course_yaw_rad', 0.)
    dwell = [longest_hold(t, (abs(v) < STOPPED) & [clearance(body, box, heading) >= 0 for body in bodies])
             for box in track['parking_boxes_xmin_xmax_ymin_ymax']]
    c, s = math.cos(heading), math.sin(heading)
    marks = track['segment4_marks_xy']
    sx, sy = marks['start']
    bx, by = marks['bump_centre']
    along = c*(x-sx) + s*(y-sy)
    lateral = -s*(x-sx) + c*(y-sy)
    bump_at = c*(bx-sx) + s*(by-sy)
    straight = (np.abs(lateral) < .3) & (np.cos(yaw-heading) > .95) & (along >= 0.)
    bump = straight & (np.abs(along-bump_at) <= .25)
    slow = np.flatnonzero(straight & (along <= bump_at))
    average = None
    if len(slow) > 1:
        a, b = slow[[0, -1]]
        average = (along[b]-along[a]) / (t[b]-t[a])
    segment = np.flatnonzero(straight)
    full_avg = peak = None
    if len(segment) > 1 and t[segment[-1]] > t[segment[0]]:
        a, b = segment[[0, -1]]
        full_avg = float((along[b]-along[a])/(t[b]-t[a]))
        peak = float(max(v[segment]))
    crossed, turn_s, turn_gap, dy = turn_metrics(track, t, x, y, yaw, bodies)
    margin = turn_wall_margin(folder, data[dy < 8.15, 1:4])
    ox, oy = track['temporary_obstacle_xy']
    gaps = np.array([oy - BOX_SIZE/2 - max(py for _, py in body) for body in bodies])
    approach = (abs(x-ox) < .65) & (y > 1.) & (present > 0)
    gap = float(min(gaps[approach])) if approach.any() else None
    wait = longest_hold(t, approach & (gaps >= MIN_OBSTACLE_GAP) & (gaps <= 2.5) & (v < STOPPED))
    passed_box = ((present == 0) & (abs(x-ox) < .65) & (y > oy+1.)).any()
    goal = track['goal_pose']
    error = math.hypot(x[-1]-goal['x'], y[-1]-goal['y'])
    pre_straight_peak = float(v[~straight].max()) if (~straight).any() else None
    checks = dict(continuous_odometry=bool(np.all((np.diff(t)>0) & (np.diff(t)<=.25))),
                  both_parking_dwells=len(dwell)==2 and min(dwell) >= track['parking_dwell_s']-.1,
                  uturn_clear_of_observed_walls=crossed and margin is not None and margin > 0.,
                  uturn_in_box=turn_gap is not None and turn_gap >= 0.,
                  obstacle_wait_and_depart=wait >= 1.8 and passed_box and gap is not None and gap >= MIN_OBSTACLE_GAP,
                  speed_before_straight=pre_straight_peak is not None and pre_straight_peak <= 1.01,
                  steady_to_bump=bump.any() and max(abs(v[bump]-1.)) <= .05,
                  speed_control=peak_points(full_avg, peak) > 0 and peak <= 3.00001,
                  finish_stopped=error <= .3 and v[-1] < STOPPED)
    extra = {}
    if field:
        del checks['steady_to_bump'], checks['speed_control']
        checks['measured_speed_within_cap'] = bool(max(abs(v)) <= .50 + 1e-4)
        outside = np.flatnonzero(outside_road(bodies, folder))
        checks['footprint_within_road'] = len(outside) == 0
        extra['outside_road_samples'] = len(outside)
        if len(outside):
            extra['first_outside_t_xy'] = data[outside[0], :3].tolist()
    return dict(**extra, checks=checks, parking_hold_s=dwell, observed_uturn_wall_margin_m=margin,
                simulated_obstacle_wait_s=wait, pre_straight_peak_mps=pre_straight_peak,
                obstacle_gap_m=gap, uturn_s=turn_s, uturn_margin_m=turn_gap,
                uturn_points_of_20=turn_points(turn_s, checks['uturn_in_box']),
                peak_mps=peak, full_avg_mps=full_avg, peak_points_of_10=peak_points(full_avg, peak),
                slow_leg_average_mps=average, finish_error_m=error)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--map', type=map_directory, required=True)
    ap.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    track = yaml.safe_load((args.map / 'track.yaml').read_text())
    cfg = load_config(args.config)
    tracker = MarkedTracker(VehicleGeometry(), track, cfg.obstacle_stop_margin_m, cfg.max_speed_mps)
    start = track['start_pose']
    result = run(tracker, course_from_map(args.map, track), (start['x'], start['y'], start['yaw']))
    rows = list(zip(result.t, result.x, result.y, result.yaw, result.speed, tracker.presence, strict=True))
    report = assess_marked(rows, track, args.map)
    report.update(model='MTK marked route, reference kinematic bicycle, nominal poses',
                  finished=result.finished, tracker_faults=result.faults,
                  moving_cross_track_max_m=result.cross_track_max)
    report['passed'] = all(report['checks'].values()) and result.finished and not result.faults
    args.out.mkdir(parents=True, exist_ok=True)
    save_results(args.out, rows, report)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
