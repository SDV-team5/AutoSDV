"""ROS-independent checks on the field monitor and recorder."""
import math
import os
from pathlib import Path
import subprocess
from types import SimpleNamespace as Msg

import pytest

from live_log import Monitor, TOPICS, display, path_stats


def stamp(value):
    return Msg(sec=int(value), nanosec=round(1e9*(value-int(value))))


def trajectory(entries, time=2.):
    points = [Msg(pose=Msg(position=Msg(x=x, y=y)), longitudinal_velocity_mps=v,
                  time_from_start=stamp(.2*i)) for i, (x, y, v) in enumerate(entries)]
    return Msg(header=Msg(stamp=stamp(time)), points=points)


def test_elevator_geometry_and_zero_behind_car():
    # The return runs closer to the car but in the opposite direction.
    plan = trajectory([(0, 0, 0), (1, 0, .5), (2, 0, 0), (2, .1, .5), (0, .1, .5)])
    stats = path_stats(plan, (.8, .08, 0.))
    assert stats['cross_track_m'] == pytest.approx(.08)
    assert stats['target_mps'] == pytest.approx(.4)
    assert stats['stop_ahead_m'] == pytest.approx(1.2)
    assert path_stats(plan, (.8, .08, math.pi))['cross_track_m'] == pytest.approx(.02)
    assert path_stats(plan, (0., 12., 0.))['target_mps'] is None


def test_prediction_measures_arc_and_times_and_expires():
    m = Monitor(lambda _: None)
    m.receive('prediction', trajectory([(0, 0, .5), (1, 0, .5), (1, 1, .5)]), 2.)
    sample = m.sample(2.1)
    assert sample['mpc_points'] == 3
    assert sample['mpc_arc_m'] == 2.
    assert sample['mpc_span_s'] == pytest.approx(.4)
    assert m.sample(2.6)['mpc_arc_m'] is None
    m.receive('prediction', trajectory([], 3.), 3.)
    assert m.sample(3.)['mpc_points'] == 0 and m.sample(3.)['mpc_arc_m'] is None
    assert '0 pts' in display(m.sample(3.))
    assert m.sample(4.1)['mpc_hz'] == 0
    assert m.sample(4.1)['ndt_hz'] is None


def test_control_signals_and_no_fallback_to_unvalidated_stale_plan():
    m = Monitor(lambda _: None)
    for key, speed in [('follower', .25), ('gate', 0.)]:
        cmd = Msg(stamp=stamp(2.), lateral=Msg(steering_tire_angle=.1),
                  longitudinal=Msg(velocity=speed, acceleration=0.))
        m.receive(key, cmd, 2.)
    m.receive('scenario', trajectory([]), 2.)
    sample = m.sample(2.)
    assert sample['follower_mps'] == .25 and sample['gate_mps'] == 0.
    assert sample['gate_steer_deg'] == pytest.approx(math.degrees(.1))
    assert sample['plan_source'] == 'scenario'
    m.receive('plan', trajectory([]), 2.)
    m.receive('scenario', trajectory([], 3.2), 3.2)
    assert m.sample(3.2)['plan_source'] is None
    assert m.sample(3.2)['gate_mps'] is None


def test_rapid_mrm_and_fault_evidence():
    events = []
    m = Monitor(events.append)
    enter = Msg(stamp=stamp(4.), state=2, behavior=2, MRM_OPERATING=2, EMERGENCY_STOP=2)
    m.receive('mrm', enter, 4.)
    assert events[-1]['mrm_evidence'] == 'unknown'
    diag = Msg(name='camera', level=b'\x02', message='unrelated')
    m.receive('diagnostics', Msg(header=Msg(stamp=stamp(4.)), status=[diag]), 4.)
    assert events[-1]['mrm_evidence'] == 'unknown'
    hazard = Msg(emergency=True, diag_latent_fault=[], diag_single_point_fault=[
        Msg(name='/localization', message=''), Msg(name='/localization/transform', message='timeout')])
    m.receive('hazard', Msg(stamp=stamp(4.05), status=hazard), 4.05)
    assert events[-1]['mrm_evidence'] == '/localization/transform timeout'
    m.receive('mrm', Msg(stamp=stamp(4.1), state=1, behavior=1, NORMAL=1, NONE=1), 4.1)
    assert events[-1]['mrm_state'] == 'NORMAL' and not events[-1]['mrm_evidence']
    assert m.sample(6.)['single_point_faults'] is None
    assert m.sample(0.)['mrm_state'] is None and events[-1]['event'] == 'clock_reset'


def test_obstacle_factor_and_missing_perception_are_distinct():
    events = []
    m = Monitor(events.append)
    fp = Msg(module='obstacle_stop', behavior=3, STOP=3, control_points=[Msg(distance=.85)], detail='test')
    m.receive('obstacle_stop', Msg(header=Msg(stamp=stamp(1)), factors=[fp]), 1.)
    assert m.sample(1.)['obstacle_stop'] == 'obstacle_stop STOP 0.85m test'
    assert m.sample(1.)['tracked_objects'] is None
    m.receive('objects', Msg(header=Msg(stamp=stamp(1.)), objects=[]), 1.)
    assert m.sample(1.)['tracked_objects'] == 0
    assert m.sample(2.2)['tracked_objects'] is None


def test_recorder_includes_monitor_inputs(tmp_path):
    ros = tmp_path / 'ros2'
    ros.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
    ros.chmod(0o755)
    args = subprocess.check_output([Path(__file__).resolve().parents[1]/'record_track1.sh', tmp_path/'bag'],
                                   text=True, env=dict(os.environ, PATH=f"{tmp_path}:{os.environ['PATH']}"))
    assert not {topic for _, topic, _ in TOPICS}.difference(args.splitlines())
