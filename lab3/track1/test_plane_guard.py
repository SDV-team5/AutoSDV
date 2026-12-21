"""Stationary qualification, independent motion checks and failure isolation."""
import math
from types import SimpleNamespace as Msg

import numpy as np
import pytest

from field_config import ROOT
from localization_bridge import planar_pose
import localization_profile as profile
from map_dir import map_directory
from ndt_test import arguments, stack_options
from plane_bridge import PlaneBridge, wired
from plane_guard import DEG, LowSpeed, PlaneGuard, displacement
from stage_course import Course

COURSE = Course(map_directory('v4.6'))


def pose(s=30., dz=0., roll=0., pitch=0.):
    x, y, z, yaw = COURSE.pose(s)
    return (x, y, yaw, z+.265+dz, roll*DEG, pitch*DEG)


def feed(g, i, v=0., rate=0.):
    for k in range(10*i-9, 10*i+1):
        g.sensor('imu', k/100, rate+.0001*math.sin(k))
        if k % 5 == 0:
            g.sensor('wheel', k/100, v)


def calibrated():
    g = PlaneGuard(COURSE)
    for i in range(1, 24):
        feed(g, i)
        g.evaluate(i/10, pose(), pose(), True)
    assert g.offset == pytest.approx(.265) and not g.fault
    return g


@pytest.mark.parametrize('fix', [pose(dz=-.53), pose(dz=.15), pose(pitch=-31), pose(roll=10)])
def test_reject_whole_pose_even_if_ekf_agrees(fix):
    g = calibrated()
    for i in (24, 25):
        feed(g, i)
        assert not g.evaluate(i/10, fix, fix, False)
    assert g.fault == 'NDT height or tilt'
    assert g.accepted[-1][0] == 2.3
    assert not g.evaluate(2.6, pose(), pose(), True)


def test_bad_location_or_offset_cannot_seed_baseline():
    for p in (pose(dz=-.2), pose(pitch=13), (12., 3., 0., .265, 0., 0.)):
        g = PlaneGuard(COURSE)
        for i in range(1, 38):
            feed(g, i)
            assert not g.evaluate(i/10, p, p, True)
        assert g.offset is None


@pytest.mark.parametrize('drift', ['xy', 'yaw'])
def test_motion_disagreement_when_ndt_and_ekf_drift_together(drift):
    g = calibrated()
    p = list(pose())
    p[1 if drift == 'xy' else 2] += .23 if drift == 'xy' else 5*DEG
    feed(g, 24)
    assert not g.evaluate(2.4, p, p, False)
    assert 'motion disagree' in g.wait
    assert not g.fault and g.accepted[-1][0] == 2.3


def test_wheel_gyro_turn_and_gap():
    t = np.linspace(0, .5, 51)
    rates = [(v, -math.pi) for v in t]
    speeds = [(v, .28) for v in t]
    assert displacement(rates, speeds, 0., .5, 0.) == pytest.approx(
        (.28/math.pi, -.28/math.pi, -math.pi/2), abs=.00001)
    assert displacement(rates[:15]+rates[40:], speeds, 0., .5, 0.) is None
    assert displacement(rates, speeds[:-1], 0., .5, 0.) is None


def test_valid_motion_on_graded_map_and_across_yaw_wrap():
    g = PlaneGuard(COURSE)
    start = 30.
    prev = pose(start)
    for i in range(1, 505):
        moving = i > 25
        current = pose(start+max(i-25, 0)*.028)
        dh = current[2]-prev[2]
        feed(g, i, .28 if moving else 0., math.atan2(math.sin(dh), math.cos(dh))*10)
        ok = g.evaluate(i/10, current, current, not moving)
        if i > 22:
            assert ok, (i, g.wait, g.metrics)
        prev = current
    assert g.progress > 43.


def test_speed_cap_restarts_slowly_and_never_delays_reductions():
    speed = LowSpeed()
    assert speed.step(0, 0., .35) == .26
    assert speed.step(.1, .2, .35) == pytest.approx(.266)
    assert speed.step(.2, .25, .21) == .21
    assert speed.step(.3, .25, 0.) == 0.
    assert speed.step(.4, .05, .28) == .26
    for i in range(5, 15):
        assert speed.step(i/10, .28, .28) <= .28
    assert speed.cap == .28
    speed.step(1.5, .53, .28)
    speed.step(1.6, .5, .28)
    speed.step(1.7, .47, .28)
    with pytest.raises(ValueError, match='overspeed'):
        speed.step(1.8, .45, .28)


def message():
    q = Msg(x=0., y=0.)
    return Msg(header=Msg(), pose=Msg(pose=Msg(position=Msg(), orientation=q), covariance=[0.]*36))


def bridge():
    b = PlaneBridge.__new__(PlaneBridge)
    b.now = lambda: b.clock
    b.clock = 0.
    b.course, b.ready, b.graph, b.manual, b.stopped = COURSE, None, True, False, True
    b.reset(True)
    b.node = Msg(get_logger=lambda: Msg(info=lambda text: None))
    b.sent = []
    b.status, b.text, b.pose_out = Msg(publish=lambda m: None), Msg, Msg(publish=b.sent.append)
    b.gate = calibrated()
    return b


def deliver(b, t, p):
    b.clock = t+.1
    b.ekf.add(t-.01, p)
    b.ekf.add(t+.01, p)
    feed(b.gate, round(t*10))
    header = Msg(stamp=Msg(sec=int(t), nanosec=round((t-int(t))*1e9)))
    msg = planar_pose(message, header, p[:3], p[3])
    b.ndt(msg)
    return msg


def test_bridge_no_retimestamp_or_clamp_and_stop_required():
    b = bridge()
    fix = deliver(b, 2.4, pose())
    assert b.sent == [fix] and b.checked_pose(2.50) is fix
    b.set_stop(False)
    deliver(b, 2.5, pose(dz=-.53))
    assert b.gate.fault
    deliver(b, 2.6, pose())
    assert b.sent == [fix]
    with pytest.raises(ValueError, match='height'):
        b.checked_pose(2.60)
    b.set_stop(True)
    assert b.gate.fault
    b.reset(False)
    b.reset(True)
    assert not b.gate.fault and not b.gate.accepted


def test_stopped_retry_resets_ramp_and_active_error_latches():
    b = bridge()
    assert b.limit(2., 0., .35) == .26
    b.block('waiting in STOP')
    assert not b.gate.fault and b.speed.cap == 0.
    assert b.limit(3., 0., .35) == .26
    b.set_stop(False)
    with pytest.raises(ValueError, match='heartbeat'):
        b.limit(3.3, .2, .35)
    assert b.gate.fault and b.speed.cap == 0.


def test_rejected_manual_scan_latches_after_movement():
    b = bridge()
    b.manual = b.moved = True
    b.reject_scan('missing motion data')
    assert b.gate.fault == 'missing motion data'


@pytest.mark.parametrize('moved,stopped', [(False, True), (True, True), (False, False)])
def test_only_stationary_stop_before_first_move_can_recalibrate(moved, stopped):
    b = bridge()
    deliver(b, 2.4, pose())
    b.stopped, b.moved = stopped, moved
    for i in range(49, 56):
        b.gate.sensor('wheel', i*.05, 0.)
    with pytest.raises(ValueError, match='stale imu'):
        b.checked_pose(2.75)
    if stopped and not moved:
        assert b.gate.offset is None and not b.gate.fault and b.last_msg is None
    else:
        assert b.gate.fault


def test_ekf_isolated_stock_gyro_and_no_manual_actuation(tmp_path):
    source = ROOT/'src/localization'/profile.PACKAGE
    target = profile.prepare(source, tmp_path/'trial', pose_only=True)
    assert profile.POSE in (target/'launch'/profile.FUSION).read_text()
    assert (target/'launch'/profile.GYRO).read_bytes() == (source/'launch'/profile.GYRO).read_bytes()
    ekf = Msg(node_namespace='/localization/pose_twist_fusion_filter', node_name='ekf_localizer')
    gyro = Msg(node_namespace='/localization/twist_estimator', node_name='gyro_odometer')
    subscribers = {profile.SENSOR: [gyro], profile.POSE: [ekf]}
    node = Msg(get_subscriptions_info_by_topic=lambda k: subscribers.get(k, []), count_publishers=lambda t: 1)
    assert wired(node, False)
    subscribers[profile.RAW] = [ekf]
    assert not wired(node, False)
    args = arguments(['--car', 'car_c', '--map', 'v4.6', '--mode', 'plane'])
    opts = stack_options(args, tmp_path)
    assert all(opts[key] == 'false' for key in ('launch_planning', 'launch_control',
                                                'launch_vehicle_interface', 'use_speed_limit'))
    with pytest.raises(SystemExit):
        arguments(['--car', 'car_b', '--map', 'v4.6', '--mode', 'plane'])
