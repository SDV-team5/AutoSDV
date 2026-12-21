"""Prepare a private Track 1 map for an authored, single-path rehearsal."""
import argparse
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from autosdv_waypoint_lab.tracker_api import VehicleGeometry
from bench import footprint
from course import FRONT, REAR
from marked_bench import outside_lanes, reference_centerline, road_chain
from map_dir import map_directory
from steering_trial import UTURN_CAP

# Trial values for the RC plant. Leave braking and the final speed profile to Autoware.
TIGHT_CURVATURE = .70  # 1/m
BEND_KMH = 1.26       # 0.35 m/s


def checked_curvatures(lanes):
    """Check the rear-axle reference, including bends spanning lanelet joins."""
    curves = []
    for lane in lanes:
        if lane.mapped_centerline is None:
            raise ValueError(f'lanelet {lane.id} needs an authored centerline')
        curve = lane.mapped_centerline[:, :2]
        if not np.isfinite(curve).all():
            raise ValueError(f'invalid centerline in lanelet {lane.id}')
        if curves and np.linalg.norm(curves[-1][-1] - curve[0]) > .0001:
            raise ValueError(f'disconnected centerline at lanelet {lane.id}')
        curves.append(curve)
    pts = np.vstack([c[:-1] for c in curves] + [curves[-1][-1:]])
    step = np.diff(pts, axis=0)
    length = np.linalg.norm(step, axis=1)
    chord = np.linalg.norm(pts[2:] - pts[:-2], axis=1)
    if (len(pts) < 3 or np.any(length < 1e-6)
            or np.any(np.sum(step[:-1] * step[1:], axis=1) <= 0)):
        raise ValueError('centerline has a duplicate point, sharp corner or reversal')
    cross = step[:-1, 0]*step[1:, 1] - step[:-1, 1]*step[1:, 0]
    k = np.r_[0., 2*abs(cross)/(length[:-1]*length[1:]*chord), 0.]
    vehicle = VehicleGeometry()
    seams = np.cumsum([0] + [len(c)-1 for c in curves])
    peaks = {}
    for lane, a, b in zip(lanes, seams, seams[1:]):
        peak = k[a:b+1].max()
        if np.arctan(vehicle.wheel_base * peak) > vehicle.max_steer_angle:
            raise ValueError(f'centerline exceeds modeled steering angle in lanelet {lane.id}')
        peaks[lane.id] = peak
    return peaks


def check_body(lanes):
    """Only adjacent roads can contain the body. An overlapping return cannot excuse a cut."""
    samples = [reference_centerline(lane, .05)[:-1] for lane in lanes]
    pts = np.vstack(samples)
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    dx, dy = np.gradient(pts, axis=0).T
    yaw = np.arctan2(dy, dx)
    owner = np.repeat(np.arange(len(lanes)), list(map(len, samples)))
    # The reference extends beyond the mission at both open ends.
    for i, lane in enumerate(lanes):
        indices = np.flatnonzero((owner == i) & (s > REAR) & (s < s[-1]-FRONT))
        if not len(indices):
            continue
        bodies = [footprint(*pts[j], yaw[j]) for j in indices]
        bad = outside_lanes(bodies, lanes[max(0, i-1):i+2])
        if bad.any():
            x, y = pts[indices[bad][0]]
            raise ValueError(f'footprint leaves lanelet {lane.id} near ({x:.2f}, {y:.2f})')


def prepare_map(source, dest, *, slow_uturn=False):
    """Preserve every path, lane ID, stop and lower limit. Write only into a new folder."""
    track = yaml.safe_load((source / 'track.yaml').read_text())
    if track.get('track1_cornering') is not True:
        raise ValueError('follow-line requires the Track 1 cornering profile')
    lanes = road_chain(source)
    peaks = checked_curvatures(lanes)
    check_body(lanes)
    osm = ET.parse(source / 'lanelet2_map.osm')
    limited = []
    corridor = set()
    if slow_uturn:
        ids = [lane.id for lane in lanes]
        corridor = set(ids[ids.index(2424):ids.index(2255)])
        if not {2435, 2521, 2512} <= corridor:
            raise ValueError('unexpected Stage 2 lane order')
        print(f'Stage 2 private map | cap {UTURN_CAP*3.6:.3f} km/h on {sorted(corridor)}', flush=True)
    for relation in osm.findall('relation'):
        lane_id = int(relation.attrib['id'])
        if lane_id not in peaks:
            continue
        limits = relation.findall("tag[@k='speed_limit']")
        if len(limits) != 1:
            raise ValueError(f'expected one speed limit on lanelet {lane_id}')
        current = float(limits[0].attrib['v'])
        if not np.isfinite(current) or current <= 0:
            raise ValueError(f'invalid speed limit on lanelet {lane_id}')
        if lane_id in corridor:
            if current > UTURN_CAP*3.6:
                limits[0].set('v', f'{UTURN_CAP*3.6:.3f}')
        elif peaks[lane_id] >= TIGHT_CURVATURE and current > BEND_KMH:
            limits[0].set('v', str(BEND_KMH))
            limited.append(lane_id)
    dest.mkdir()
    for name in ('pointcloud_map.pcd', 'map_projector_info.yaml', 'track.yaml'):
        shutil.copyfile(source / name, dest / name)
    osm.write(dest / 'lanelet2_map.osm', encoding='utf-8', xml_declaration=True)
    print(f'Checked {len(lanes)} authored lanelets. Reduced to {BEND_KMH} km/h on {limited}.', flush=True)
    return dest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=map_directory)
    parser.add_argument('dest', type=Path)
    parser.add_argument('--slow-uturn', action='store_true')
    args = parser.parse_args()
    try:
        prepare_map(args.source, args.dest, slow_uturn=args.slow_uturn)
    except (ValueError, OSError, ET.ParseError) as exc:
        parser.error(str(exc))
