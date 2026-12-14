"""Compare the corridor entry or elevator loop with a perturbed bicycle model."""
import argparse
import csv
from itertools import product
from pathlib import Path

import numpy as np
import yaml

from autosdv_waypoint_lab.kinematic_bench import BenchParams, run
from autosdv_waypoint_lab.path import CoursePath
from autosdv_waypoint_lab.reference.path_tracker import PathTracker
from autosdv_waypoint_lab.tracker_api import VehicleGeometry
from bench import footprint
from map_dir import map_directory
from marked_bench import course_from_map, outside_road, turn_offsets, turn_wall_margin


def section(folder, elevator, track=None):
    if track is None:
        track = yaml.safe_load((folder / 'track.yaml').read_text())
    start = track['parking_poses'][1]
    course = course_from_map(folder, dict(track, start_pose=start))
    points = np.column_stack([course.x, course.y])
    # Use the same gates in metres from the elevator on rotated maps.
    _, along = turn_offsets(track, *points.T)
    if elevator:
        # Follow route order through the pinch, even where the two lanes overlap.
        span = np.flatnonzero(along < 6.3)
        if len(span) < 2 or span[-1] == len(points)-1 or not np.all(np.diff(span) == 1):
            raise ValueError(f'Expected a single elevator loop in {folder}')
        a, b = span[0], span[-1]+1
        dx, dy = points[a+1]-points[a]
        return points[a:b], course.v[a:b], (*points[a], np.arctan2(dy, dx))
    end = np.flatnonzero(along < 5.2)
    if not len(end):
        raise ValueError(f'No southbound corridor in {folder}')
    return points[:end[0]+1], course.v[:end[0]+1], (start['x'], start['y'], start['yaw'])


def trials(folder, elevator=False):
    track = yaml.safe_load((folder / 'track.yaml').read_text())
    points, limits, start = section(folder, elevator, track)
    vehicle = VehicleGeometry()
    for lag, noise, seed in product((.10, .27, .40), (0., .02, .05), range(1, 6)):
        if noise == 0. and seed > 1:
            continue
        params = BenchParams(timeout=70. if elevator else 40., steer_time_constant=lag, pose_noise_std=noise,
                             yaw_noise_std=noise, seed=seed)
        path = CoursePath(*points.T, limits, closed=False, v_max=.5, decel=.6)
        result = run(PathTracker({}, vehicle), path, start, params=params)
        poses = np.column_stack([result.x, result.y, result.yaw])
        outside = outside_road([footprint(*pose) for pose in poses], folder)
        _, along = turn_offsets(track, poses[:, 0], poses[:, 1])
        yield dict(map=folder.name, steer_lag_s=lag, xy_noise_m=noise, yaw_noise_rad=noise,
                   seed=seed, entered_corridor=min(along) < 6., finished=result.finished, faults=result.faults,
                   max_cross_track_m=result.cross_track_max, road_edge_miss=bool(outside.any()),
                   pcd_gap_m=turn_wall_margin(folder, poses))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=map_directory, action='append', help='repeat to compare maps')
    parser.add_argument('--elevator', action='store_true', help='test the elevator loop instead of the corridor entry')
    parser.add_argument('--out', type=Path, required=True, help='output CSV file')
    args = parser.parse_args()
    folders = args.map or [map_directory(name) for name in ('draft', 'v2.1', 'v2.2')]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('w', newline='') as handle:
        writer = None
        for folder in folders:
            rows = list(trials(folder, args.elevator))
            if writer is None:
                writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
                writer.writeheader()
            writer.writerows(rows)
            entries = sum(r['finished' if args.elevator else 'entered_corridor'] for r in rows)
            misses = sum(r['road_edge_miss'] for r in rows)
            stage = 'completed the loop' if args.elevator else 'entered the corridor'
            print(f'{folder.name} {stage} in {entries}/{len(rows)}, footprint outside in {misses} trials', flush=True)


if __name__ == '__main__':
    main()
