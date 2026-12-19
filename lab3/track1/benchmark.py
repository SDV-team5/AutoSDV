"""Grade one Stage 4 attempt using measured wheel speed and timestamped map odometry."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from map_dir import map_directory
from challenge import peak_points
from stage_course import APPROACH, BUMP_HALF, Course, STATUS_TOPIC, STOPPED
from autosdv_speed_limit.speed_limit import SELECTED_TOPIC, STAGE_REQUEST, TOPIC, track1_ceiling

ODOM = '/localization/kinematic_state'
WHEEL = '/vehicle/status/velocity_status'
COMMAND = '/control/command/control_cmd'
FOLLOWER = '/control/trajectory_follower/control_cmd'
LIMITS = {STAGE_REQUEST: 'request', TOPIC: 'default_limit', SELECTED_TOPIC: 'selected_limit',
          '/planning/scenario_planning/current_max_velocity': 'smoother_limit'}
GAP = .25


def hold(t, ok):
    """Longest contiguous run of true samples without bridging a telemetry gap."""
    best, start, last = 0., None, None
    for stamp, valid in zip(t, ok, strict=True):
        if not valid:
            start = None
        elif start is None or stamp-last > GAP:
            start = stamp
        if start is not None:
            best = max(best, stamp-start)
        last = stamp
    return float(best)


def crossing(t, s, gate):
    hits = np.flatnonzero((s[:-1] < gate) & (s[1:] >= gate))
    if len(hits) != 1:
        raise ValueError(f'expected one forward crossing at s={gate:.2f}, found {len(hits)}')
    i = hits[0]
    return float(t[i]+(t[i+1]-t[i])*(gate-s[i])/(s[i+1]-s[i]))


def grade(course, poses, wheels, events):
    """poses are (time, route distance, lateral error), wheels are (time, signed m/s)."""
    for rows in (poses, wheels):
        if len(rows) < 3 or not np.isfinite(rows).all() or np.any(np.diff(np.asarray(rows)[:, 0]) <= 0):
            raise ValueError('missing, invalid or unordered samples')
    t, s, error = np.asarray(poses).T
    tw, speed = np.asarray(wheels).T
    v = abs(speed)
    start = course.gates[4]
    entry = crossing(t, s, start)
    bump = crossing(t, s, course.bump)
    if bump <= entry:
        raise ValueError('bump precedes stage entry')
    sw = np.interp(tw, t, s)
    grants = [e for e in events if e.get('event') == 'permission' and e.get('stage') == 4
              and e.get('key') == course.key]
    grant = grants[0]['stamp'] if len(grants) == 1 else None
    rviz = [e for e in events if e.get('mode') == 'rviz' and entry-GAP <= e['stamp'] <= t[-1]]
    using_rviz = bool(rviz) and not any(e.get('event') == 'permission' for e in events)
    # Preserve the settings used on the car even if launch.yaml changes after recording.
    settings = rviz[0] if using_rviz else grants[0] if grant is not None else {}
    # Legacy permission messages predate configurable ceilings.
    ceiling = track1_ceiling(settings.get('max_speed_mps', 2.0))
    target = settings.get('target_average_mps')
    if target is not None and (type(target) not in (int, float) or not 1. <= target <= 3.):
        raise ValueError('invalid average target in permission')
    before = min(grant, entry) if grant is not None else entry
    initial = (tw >= t[0]) & (tw <= before) & (sw < start-.36) & (sw >= start-2.5)
    stops = np.flatnonzero(initial & (v < STOPPED))
    pre = 0.
    if len(stops):
        first = last = stops[-1]
        while (first > 0 and initial[first-1] and v[first-1] < STOPPED
               and tw[first]-tw[first-1] <= GAP):
            first -= 1
        pre = float(tw[last]-tw[first])
    final = (tw >= bump) & (tw <= t[-1]) & (abs(sw-course.finish) <= .30) & (v < STOPPED)
    ends = np.flatnonzero(final)
    if not len(ends):
        raise ValueError('no measured stop within 0.30 m of the Stage 4 goal')
    end = tw[ends[0]]
    begin = tw[stops[-1]]-.5 if len(stops) and not using_rviz else entry
    active = (tw >= entry) & (tw <= end)
    at_bump = active & (abs(sw-course.bump) <= BUMP_HALF)
    high = active & (sw >= course.fast) & (sw < course.brake_end)
    tail = active & (sw >= course.brake_end)
    if not at_bump.any() or not high.any() or not tail.any():
        raise ValueError('incomplete Stage 4 coverage')
    section = (t >= begin) & (t <= end)
    ts, ss = t[section], s[section]
    def continuous(stamps):
        part = stamps[(stamps >= begin-GAP) & (stamps <= end+GAP)]
        return (len(part) > 2 and part[0] <= begin and part[-1] >= end and
                np.diff(part).max() <= GAP)
    leg = course.bump-start
    average = leg/(bump-entry)
    full_avg = float((sw[ends[0]]-start)/(end-entry))
    peak = float(v[active].max())
    points = peak_points(full_avg, peak)
    checks = dict(
        coverage=continuous(t) and continuous(tw),
        pose_consistency=len(ss) > 2 and error[section].max() <= .32 and
            np.all(np.abs(np.diff(ss)) <= .10+(ceiling+.30)*np.diff(ts)) and np.all(np.diff(ss) >= -.08),
        stopped_before_start=pre >= .5,
        permission=grant is not None and len(stops) > 0 and 0 <= grant-tw[stops[-1]] <= GAP and
            grant < entry and all(e.get('key') == course.key and
                                  e.get('max_speed_mps', ceiling) == ceiling for e in events),
        segment_average=full_avg >= 1.,
        bump_steady=np.max(abs(v[at_bump]-APPROACH)) <= .05,
        speed_ceiling=peak <= ceiling+1e-5,
        peak_earns_points=points > 0.,
        slowed_down=v[tail].min() < v[high].max() and v[tail].max() <= course.limit(course.finish)+.05,
        lane_limits=all(v[i] <= course.limit(sw[i])+.05 for i in np.flatnonzero(active)),
        stopped_at_goal=hold(tw, final & (tw <= end+.75)) >= .5)
    if using_rviz:
        # RViz mode has no terminal permission or compulsory pre-start stop.
        del checks['permission'], checks['stopped_before_start']
        samples = [e for e in rviz if e['stamp'] <= end]
        checks['rviz_profile'] = (
            any(e.get('phase') == 'fast' for e in samples)
            and all(e.get('key') == course.key and e.get('max_speed_mps') == ceiling
                    and e.get('target_average_mps') == target for e in samples))
    checks = {key: bool(value) for key, value in checks.items()}
    evidence = checks['coverage'] and checks['pose_consistency']
    slowdown = 5 if checks['segment_average'] and checks['slowed_down'] else 0
    return dict(passed=all(checks.values()), checks=checks, mode='rviz' if using_rviz else 'staged',
                approach_m=float(leg),
                approach_s=bump-entry, approach_avg_mps=average, peak_mps=peak,
                bump_range_mps=[float(v[at_bump].min()), float(v[at_bump].max())],
                max_speed_mps=ceiling, peak_points_of_10=points if evidence else None,
                slowdown_points_of_5=slowdown if evidence else None,
                estimated_points_of_15=points+slowdown if evidence else None, pre_start_hold_s=pre,
                finish_error_m=float(sw[ends[0]]-course.finish),
                full_avg_mps=full_avg, average_margin_mps=full_avg-1., elapsed_s=float(end-entry),
                target_average_mps=target, met_target=full_avg >= target if target is not None else None,
                permissions=[e.get('stage') for e in events if e.get('event') == 'permission'])


def read_bag(path, course):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    meta = yaml.safe_load((path/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=meta['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    names = [ODOM, WHEEL, STATUS_TOPIC, *LIMITS, FOLLOWER, COMMAND]
    types = {i.name: get_message(i.type) for i in reader.get_all_topics_and_types() if i.name in names}
    if not {ODOM, WHEEL} <= types.keys():
        raise ValueError('bag requires map odometry and vehicle velocity reports')
    reader.set_filter(rosbag2_py.StorageFilter(topics=names))
    poses, wheels, events = [], [], []
    diagnostics = {name: [] for name in (*LIMITS.values(), 'follower', 'commanded', 'odometry', 'wheel')}
    while reader.has_next():
        topic, data, received = reader.read_next()
        msg = deserialize_message(data, types[topic])
        if topic in LIMITS or topic in (FOLLOWER, COMMAND):
            stamp = msg.stamp
            t = stamp.sec + stamp.nanosec*1e-9 or received*1e-9
            if topic in LIMITS:
                diagnostics[LIMITS[topic]].append((t, msg.max_velocity))
            else:
                diagnostics['commanded' if topic == COMMAND else 'follower'].append((t, msg.longitudinal.velocity))
            continue
        if topic == STATUS_TOPIC:
            event = json.loads(msg.data)
            if event['event'] != 'sample' or event.get('mode') == 'rviz':
                events.append(event)
            continue
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec*1e-9
        if topic == WHEEL:
            wheels.append((t, msg.longitudinal_velocity))
            diagnostics['wheel'].append(wheels[-1])
        else:
            if msg.header.frame_id != 'map':
                raise ValueError(f'expected odometry in map frame, got {msg.header.frame_id}')
            p = msg.pose.pose.position
            s, dist = course.project(p.x, p.y)
            poses.append((t, s, dist))
            diagnostics['odometry'].append((t, msg.twist.twist.linear.x))
    if not poses:
        raise ValueError('no map poses')
    times, progress, errors = np.asarray(poses).T
    try:
        report = grade(course, poses, wheels, events)
        start = crossing(times, progress, course.gates[4])
        end = start+report['elapsed_s']
    except ValueError as exc:
        # A partial RViz run can still diagnose limits. Never award it a grade.
        indices = np.flatnonzero((progress >= course.gates[4]) & (errors <= .32))
        if not len(indices):
            raise
        start, end = times[indices[[0, -1]]]
        report = dict(passed=False, reason=str(exc), partial=True)
        # An RViz goal can produce an early stop. Report the observed interval
        # separately, without counting it as full Stage 4 coverage.
        if (len(indices) > 1 and end > start and np.all(np.diff(indices) == 1)
                and np.all(np.diff(times) > 0) and np.diff(times[indices]).max() <= GAP
                and np.all(np.diff(progress[indices]) >= -.08)
                and np.all(np.diff(progress[indices]) <= .10+3.3*np.diff(times[indices]))):
            # Exclude the parked recording tail if the controller stops short in 2417.
            stop = next((t for t, v in wheels if start <= t <= end and abs(v) < STOPPED
                         and np.interp(t, times, progress) >= course.brake_end), end)
            if stop > start:
                end = stop
                report['observed_distance_m'] = float(np.interp(end, times, progress)-progress[indices[0]])
                report['observed_elapsed_s'] = float(end-start)
                report['observed_avg_mps'] = report['observed_distance_m']/report['observed_elapsed_s']
    report['stage4_peaks_mps'] = {
        key: max((abs(value) for t, value in samples if start <= t <= end and np.isfinite(value)),
                 default=None) for key, samples in diagnostics.items()}
    if report.get('partial'):
        report['peak_mps'] = report['stage4_peaks_mps']['wheel']
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--map', type=map_directory, required=True)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    try:
        result = read_bag(args.bag, Course(args.map))
    except (ValueError, OSError, RuntimeError, KeyError, ImportError) as exc:
        result = dict(passed=False, reason=str(exc))
    output = json.dumps(result, indent=2, allow_nan=False)
    print(output)
    if args.out:
        args.out.write_text(output+'\n')
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
