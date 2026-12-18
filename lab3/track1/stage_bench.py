"""Run the staged limits against the RC simulator's longitudinal plant and speed controller."""
import argparse
from collections import deque
import json
import math
from pathlib import Path

import numpy as np
import yaml
from autosdv_rc_sim.lockstep import Lockstep, load_actuator_params
from autosdv_rc_sim.params import load_vehicle, variant_names
from autosdv_rc_sim.track import default_track_dir, load_track

from benchmark import grade
from map_dir import map_directory
from stage_course import Course, Governor, MAX_SPEED, SLOW, TARGET_AVERAGE
from field_config import DEFAULT_CONFIG, load_config, configured_map


class Straight:
    name = 'stage4'

    def __init__(self, course, runup, max_speed, course_speed, target_average, delay_ms):
        self.gov = Governor(course, 4, 4, max_speed, course_speed, target_average)
        self.pending = deque([0.] * (delay_ms // 50))
        self.origin = course.gates[4]-runup
        self.grant = None

    def command(self, t_ns, position, speed):
        # Sample progress at 20 Hz. The RC plant simulates 1 kHz motor and chassis dynamics.
        if t_ns % 50_000_000 == 0:
            now = t_ns/1e9
            s = self.origin+position
            self.pending.append(self.gov.step(now, s, speed))
            ceiling = self.pending.popleft()
            if self.gov.ready(now):
                self.gov.grant(now)
                self.grant = now
            # Stand-in for the trajectory planner's terminal stop at the inset goal.
            remaining = max(0., self.gov.course.finish-s-.08)
            self.target = min(ceiling, math.sqrt(2*.6*remaining))
        return self.target, False, self.gov.phase

    def done(self, t_ns, position, speed, target):
        return False


def simulate(folder, variant='nominal', runup=1.15, ki=None, max_speed=MAX_SPEED, course_speed=SLOW,
             target_average=TARGET_AVERAGE, delay_ms=0):
    course = Course(folder)
    if ki is None:
        ki = yaml.safe_load((folder/'track.yaml').read_text())['sim_ki_speed']
    scenario = Straight(course, runup, max_speed, course_speed, target_average, delay_ms)
    plant = Lockstep(load_vehicle(variant=variant), load_actuator_params(), dict(ki_speed=ki),
                     load_track(default_track_dir()), variant)
    trace = plant.run(scenario, max_time=39.)
    t = np.asarray(trace.column('t'))[::5]
    s = np.asarray(trace.column('s'))[::5]+scenario.origin
    poses = np.c_[t, s, np.zeros_like(t)]
    events = [dict(stamp=scenario.grant, key=course.key, event='permission', stage=4,
                   max_speed_mps=max_speed, target_average_mps=target_average)]
    report = dict(variant=variant, sim_ki_speed=ki, runup_m=runup, delay_ms=delay_ms,
                  peak_requested_mps=float(max(trace.column('target'))))
    for metric in ('measured', 'speed'):
        try:
            report[metric] = grade(course, poses, np.c_[t, trace.column(metric)[::5]], events)
        except ValueError as exc:
            report[metric] = dict(passed=False, reason=str(exc))
    report['passed'] = all(report[k]['passed'] for k in ('measured', 'speed'))
    return report, trace, scenario


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--map', type=map_directory)
    parser.add_argument('--variant', choices=[*variant_names(), 'all'], default='nominal')
    parser.add_argument('--delay-ms', type=int, choices=range(0, 351, 50), default=0,
                        help='additional delay on speed requests in the simulated plant')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    variants = variant_names() if args.variant == 'all' else [args.variant]
    try:
        cfg = load_config(args.config)
        folder = args.map or configured_map(cfg)
        results = [simulate(folder, variant, max_speed=cfg.max_speed_mps,
                            course_speed=cfg.course_speed_mps, target_average=cfg.target_average_mps,
                            delay_ms=args.delay_ms)[0]
                   for variant in variants]
    except (ValueError, argparse.ArgumentTypeError) as exc:
        parser.error(str(exc))
    output = json.dumps(results, indent=2, allow_nan=False)
    if args.out:
        args.out.write_text(output+'\n')
    print(output)
    return 0 if all(r['passed'] for r in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
