"""Provisional simulation-frame geometry from Final challenge.pdf, pp. 5–8."""
import math
from pathlib import Path

import numpy as np
import yaml

from autosdv_lab3.fixtures import _Osm
from autosdv_lab3.pointcloud_io import PointCloud, write_pcd
from autosdv_waypoint_lab.path import CoursePath

# Bounds in this simulation frame, pending a survey on the rebuilt MTK map.
PARK_BOX = (8.0, 12.0, -2.5, -1.5)
TURN_BOX = (23.1, 27.1, 1.3, 5.3)
PARK_GOAL = (10.0, -2.0, 0.0)
BOX_X, BOX_Y, BOX_SIZE = 26.2, -12.0, 0.3
SPEED_START = (25.1, -24.8)
BUMP_X = SPEED_START[0] - 10.0
END = (BUMP_X - 17.5, SPEED_START[1], math.pi)
# base_link is at the rear axle. RC vehicle_info lengths and half width (m).
FRONT, REAR, HALF_WIDTH = 0.319 + 0.043, 0.059, 0.333 / 2


def straight(start, end):
    length = math.dist(start, end)
    return np.linspace(start, end, math.ceil(length / 0.1) + 1)


def arc(cx, cy, radius, a, b):
    theta = np.linspace(a, b, math.ceil(abs(b - a) * radius / 0.1) + 1)
    return np.column_stack((cx + radius * np.cos(theta), cy + radius * np.sin(theta)))


def parking_shift(start_x, end_x, entering):
    x = np.linspace(start_x, end_x, 51)
    t = (x - start_x) / (end_x - start_x)
    shift = t**3 * (10 - 15*t + 6*t*t)
    return np.column_stack((x, -2 * (shift if entering else 1 - shift)))


def sections():
    """Joined centrelines. Each section becomes one road lanelet."""
    return [
        ('approach', straight((0, 0), (3, 0)), 1.0),
        ('park_right', parking_shift(3, 8, True), 1.0),
        ('bay', straight((8, -2), (12, -2)), 1.0),
        ('leave_left', parking_shift(12, 17, False), 1.0),
        ('parking_end', straight((17, 0), (23, 0)), 1.0),
        ('junction', arc(23, 1, 1, -math.pi/2, 0), 1.0),
        ('elevator_in', straight((24, 1), (24, 2.6)), 1.0),
        ('uturn', arc(25.1, 2.6, 1.1, math.pi, 0), 1.0),
        ('elevator_out', straight((26.2, 2.6), (26.2, 1.3)), 1.0),
        ('obstacle_corridor', straight((26.2, 1.3), (26.2, -23.7)), 1.0),
        ('speed_entry', arc(25.1, -23.7, 1.1, 0, -math.pi/2), 1.0),
        # Keep 1 m/s until the rear of the car has cleared the nominal bump.
        ('bump', straight(SPEED_START, (BUMP_X-0.5, END[1])), 1.0),
        ('fast', straight((BUMP_X-0.5, END[1]), (END[0]-1, END[1])), 3.0),
    ]


def bench_path():
    paths = sections()
    # End at the stop mark. The ROS map continues 1 m past it for the footprint.
    paths[-1] = ('fast', straight(paths[-1][1][0], END[:2]), 3.0)
    points = np.vstack([p[:-1] for _, p, _ in paths] + [paths[-1][1][-1:]])
    v = [limit for _, p, limit in paths for _ in p[:-1]] + [3.0]
    return CoursePath(*points.T, v, closed=False, v_max=3.0, decel=0.6)


def write_map(out: Path):
    """Planning-sim road map and synthetic edge cloud, never a localization map."""
    out.mkdir(parents=True, exist_ok=True)
    osm_file = out / 'lanelet2_map.osm'
    if any(out.iterdir()) and not (out / '.track1-simulation-map').is_file():
        raise ValueError(f'{out} already contains files; choose a fresh simulation output directory')
    (out / '.track1-simulation-map').touch()
    parts = [('lead_in', straight((-1, 0), (0, 0)), 1.0)] + sections()
    points = np.vstack([p[:-1] for _, p, _ in parts] + [parts[-1][1][-1:]])
    tangent = np.gradient(points, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    osm = _Osm()
    left, right = points + 0.5 * normal, points - 0.5 * normal
    lnodes, rnodes = [[osm.node(*p) for p in side] for side in (left, right)]
    start = 0
    for _, line, speed in parts:
        stop = start + len(line)
        osm.lanelet(osm.way(lnodes[start:stop]), osm.way(rnodes[start:stop]), speed * 3.6)
        start = stop - 1
    osm_file.write_text(osm.text())
    (out / 'map_projector_info.yaml').write_text('projector_type: Local\n')
    edges = np.vstack((left, right))
    write_pcd(str(out / 'pointcloud_map.pcd'), PointCloud(np.c_[edges, np.zeros(len(edges))],
                                                         np.ones(len(edges))))
    def pose(p):
        return dict(zip(('x', 'y', 'yaw'), p))
    (out / 'track.yaml').write_text(yaml.safe_dump({
        'start_pose': pose((0., 0., 0.)), 'goal_pose': pose(END),
        'parking_pose': pose(PARK_GOAL), 'obstacle_xy': [BOX_X, BOX_Y],
    }))
