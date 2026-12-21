"""Offline Car C localization regression tests. ROS messages use minimal stand-ins."""
import math
from types import SimpleNamespace as Msg
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from field_config import ROOT
from field_localization import Bias, DEG, Selector, attitude, plausible
from localization_bridge import Bridge, wired
import localization_profile as profile
from map_dir import map_directory
from stage_course import Course
from turn_scan import Walls, points


def test_private_ekf_and_gyro(tmp_path):
    source = ROOT/'src/localization'/profile.PACKAGE
    launch = profile.prepare(source, tmp_path/'trial')/'launch'
    for file, key, value in [(profile.FUSION, 'input_pose_with_cov_name', profile.POSE),
                             (profile.GYRO, 'input_imu_topic', profile.IMU)]:
        assert value not in (source/'launch'/file).read_text()
        args = ET.parse(launch/file).findall(f".//include/arg[@name='{key}']")
        assert [arg.get('value') for arg in args] == [value]
    with pytest.raises(ValueError, match='EKF'):
        profile.prepare(launch.parent, tmp_path/'again')


def test_wiring_excludes_duplicates_and_raw_bypass():
    ekf = Msg(node_name='ekf_localizer', node_namespace='/localization/pose_twist_fusion_filter')
    gyro = Msg(node_name='gyro_odometer', node_namespace='/localization/twist_estimator')
    subs = {profile.POSE: [ekf], profile.IMU: [gyro]}
    node = Msg(get_subscriptions_info_by_topic=lambda t: subs.get(t, []), count_publishers=lambda t: 1)
    assert wired(node)
    subs[profile.RAW] = [ekf]
    assert not wired(node)
    subs.pop(profile.RAW)
    node.count_publishers = lambda t: 1 + int(t == profile.IMU)
    assert not wired(node)


def walls():
    a = np.linspace(-2., 2., 201)
    return np.vstack([np.c_[a, a*0+2], np.c_[a*0+2, a]])


def test_pointcloud_format_and_wall_observability():
    xy = walls()
    xyz = np.c_[xy, np.ones(len(xy))].astype('<f4')
    msg = Msg(width=len(xyz), height=1, point_step=12, row_step=xyz.nbytes,
              data=xyz.tobytes(), is_bigendian=False, header=Msg(frame_id='base_link'),
              fields=[Msg(name=k, offset=i*4, count=1, datatype=7) for i, k in enumerate('xyz')])
    scan = points(msg)
    assert np.allclose(xyz, scan)
    assert Walls(xy).match(scan, (.07, -.05, .03)) == pytest.approx((0., 0., 0.), abs=.005)
    assert Walls(xy[:201]).match(scan[:201], (0., 0., 0.)) is None
    assert Walls(xy).match(scan, (.6, -.7, .03)) is None
    msg.data = msg.data[:-1]
    assert points(msg) is None


def feed(b, start, end, rate=.2, speed=0., drift=0., source='ndt', yaw=0., noise=.08, heading=0.):
    cloud = walls()
    for i in range(round(start*100), round(end*100)):
        t = i*.01
        b.wheel(t, speed)
        b.correct(t, (rate+noise*math.sin(4*i))*DEG)
        if i % 10 == 0:
            b.scan(t, cloud+t*drift)
            if source:
                b.observation(t, source, (speed*(t-start), 0., heading+yaw*t))
    return b


def stationary(rate, **kwargs):
    b = Bias()
    b.set_stop(True)
    return feed(b, 0., 7., rate, **kwargs)


def test_static_calibration_and_motion():
    b = stationary(.2)
    assert b.calibrated and b.value == pytest.approx(.2*DEG, abs=.01*DEG)
    assert b.correct(7., .24*DEG) == 0.
    b.wheel(7.01, .2)
    assert b.correct(7.01, .3) == pytest.approx(.3-b.value)
    assert b.correct(7.01, .3) is None
    assert not stationary(.1, speed=.1).calibrated
    assert not stationary(.1, drift=.35).calibrated


@pytest.mark.parametrize('offset', [5., -4.75, .6])
def test_large_bias_requires_holdout_then_freezes(offset):
    b = Bias()
    b.set_stop(True)
    feed(b, 0., 6., offset)
    assert not b.calibrated and b.value == 0.
    feed(b, 6., 7., offset)
    assert b.calibrated and b.value == pytest.approx(offset*DEG, abs=.01*DEG)
    original = b.value
    b.set_stop(False)
    b.wheel(7., .3)
    assert b.correct(7., original+.4) == pytest.approx(.4)
    assert b.value == original


def test_large_offset_needs_independent_continuous_evidence():
    for kwargs in [dict(source=None), dict(source='wall'), dict(noise=0.),
                   dict(drift=.15), dict(yaw=2*DEG), dict(noise=2.)]:
        assert not stationary(5., **kwargs).calibrated
    assert stationary(8.).fault
    for change in ['step', 'gap', 'wheel', 'no_scan']:
        b = Bias()
        b.set_stop(True)
        feed(b, 0., 5., 5.)
        if change == 'step':
            feed(b, 5., 7., 4.5)
        else:
            if change == 'wheel':
                b.wheel(5., .08)
            if change == 'no_scan':
                for i in range(500, 550):
                    b.wheel(i*.01, 0.)
                    b.correct(i*.01, 5*DEG)
            feed(b, 5.5 if change != 'wheel' else 5.01, 7., 5.)
        assert not b.calibrated and b.value == 0.


def test_no_arming_if_auto_requested_early():
    b = Bias()
    b.set_stop(True)
    feed(b, 0., 4., 5.)
    b.set_stop(False)
    feed(b, 4., 12., 5.)
    assert not b.calibrated
    b.set_stop(True)
    feed(b, 12., 16., 5.)
    assert not b.calibrated
    feed(b, 16., 19., 5.)
    assert b.calibrated


def test_camera_reset_requires_new_stop_and_calibration():
    b = stationary(5.)
    b.set_stop(False)
    feed(b, 7., 10., 0.)
    assert b.fault and not b.calibrated
    feed(b, 10., 17., 0.)
    assert not b.calibrated
    b.set_stop(True)
    feed(b, 17., 24., 0.)
    assert b.calibrated and not b.fault and abs(b.value) < .01*DEG


def test_stationary_vibration_rechecks_same_offset_only():
    b = stationary(5.)
    original = b.value
    feed(b, 7., 8., 5., noise=1.6)
    assert b.fault and not b.calibrated
    feed(b, 8., 12., 5.)
    assert b.calibrated and b.value == original
    feed(b, 12., 13., 5., noise=1.6)
    feed(b, 13., 17., 3.)
    assert not b.calibrated


@pytest.mark.parametrize('source', ['ndt', 'wall'])
def test_in_motion_cross_check_and_yaw_wrap(source):
    b = stationary(5., heading=3.)
    b.set_stop(False)
    # A real turn, including a crossing of pi, must retain the learned offset.
    for i in range(700, 950):
        t = i*.01
        b.wheel(t, .32)
        if i % 10 == 0:
            b.scan(t, walls())
        b.correct(t, b.value+.32)
        if i % 10 == 0:
            yaw = 3.+.32*(t-7.)
            b.observation(t, source, (math.sin(yaw)-math.sin(3.), math.cos(3.)-math.cos(yaw),
                                      math.atan2(math.sin(yaw), math.cos(yaw))))
    assert b.calibrated and not b.fault
    # A camera reset during a straight invalidates the driving correction.
    b = stationary(5.)
    b.set_stop(False)
    feed(b, 7., 9.5, 0., speed=.3, source=source)
    assert 'heading' in b.fault and not b.calibrated
    b = stationary(5.)
    b.set_stop(False)
    for i in range(700, 901):
        t = i*.01
        b.wheel(t, .35)
        if i % 10 == 0:
            b.scan(t, walls())
        b.correct(t, b.value)
        if i % 10 == 0:
            b.observation(t, source, (0., 0., 0.))
    assert 'displacement' in b.fault


def sample(s, t, station, tilt=0., wall=True, missing=False):
    x, y, z, yaw = s.course.pose(station)
    ref = (x, y, yaw, z, 0., 0.)
    s.add(t-.01, ref)
    s.add(t+.01, ref)
    return s.choose(t, None if missing else (*ref[:4], tilt, 0.),
                    lambda seed: (x+.01, y, yaw) if wall else None)


@pytest.mark.parametrize('version', ['v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.5', 'v4.6'])
@pytest.mark.parametrize('mode', ['adaptive', 'turn_dr'])
def test_synthetic_traversal_at_trial_speed(version, mode):
    s = Selector(Course(map_directory(version)), mode)
    for i, pos in enumerate(np.arange(s.entry-.3, s.exit+.5, .035)):
        corrupt = s.entry+.4 <= pos < s.entry+1.5
        out = sample(s, .1*i, pos, tilt=74*DEG if corrupt else 0.)
        assert not s.fault
        if i < 2:
            assert out is None
        elif corrupt or (mode == 'turn_dr' and s.entry <= pos < s.exit):
            assert out[0] == 'wall'
        elif pos < s.entry or (mode == 'adaptive' and pos < s.entry+.4):
            assert out[0] == 'ndt'
    assert out[0] == 'ndt' and s.phase == 'FUSED' and s.start is None


def enter():
    s = Selector(Course(map_directory('v3.4')), 'turn_dr')
    for i in range(4):
        sample(s, i*.1, s.entry-.11+i*.04)
    assert s.phase == 'TURN_DR'
    return s


def test_entry_jitter_and_lost_wall():
    s = enter()
    assert sample(s, .4, s.entry-.02, missing=True)[0] == 'wall'
    assert s.recovery is None
    assert sample(s, .5, s.entry+.01, wall=False) is None
    assert sample(s, 1., s.entry+.02) is None
    assert 'lost verified' in s.fault
    assert sample(s, 1.1, s.entry+.03) is None


def test_four_post_exit_fixes_and_recovery_deadline():
    s = enter()
    s.progress = s.exit-.01
    for i in range(3):
        assert sample(s, .4+i*.1, s.exit+.01, wall=False) is None
    assert sample(s, .7, s.exit+.05, wall=False)[0] == 'ndt'
    s = enter()
    s.progress = s.exit-.01
    for i in range(22):
        sample(s, .4+i*.1, s.exit+.01, missing=True)
    assert 'did not recover' in s.fault


def test_jump_and_time_alignment():
    s = enter()
    assert s.prediction(-1.) is None
    assert s.choose(.3, None, lambda ref: ref) is None
    assert sample(s, .4, s.entry+.66) is None and s.fault
    p = (0., 0., math.pi-.01, 0., 0., 0.)
    assert plausible((0., 0., -math.pi+.01, 0., 0., 0.), p)
    assert not plausible((.3, *p[1:]), p)
    assert not plausible((math.nan, *p[1:]), p)


def pose_msg():
    p = Msg(position=Msg(), orientation=Msg(x=0., y=0.))
    return Msg(header=Msg(), pose=Msg(pose=p, covariance=[0.]*36))


def test_bridge_missing_ndt_and_sensor_stale():
    b = Bridge.__new__(Bridge)
    b.now = lambda: .54  # Do not wait for a delayed NDT during hold.
    b.mode, b.course, b.ready = 'turn_dr', Course(map_directory('v3.4')), None
    b.stopped = False
    b.reset(True)
    b.epoch = 0.
    b.selector = enter()
    s = b.selector
    ref = s.history[-1][1]
    s.add(.39, ref)
    s.add(.41, ref)
    out = []
    b.pose_out, b.pose_type = Msg(publish=out.append), pose_msg
    b.scans.append((.4, Msg(stamp=4), 'cloud'))
    b.walls = Msg(match=lambda cloud, seed: (seed[0]+.02, *seed[1:]))
    b.flush()
    assert len(out) == 1 and out[0].header.stamp == 4
    assert attitude(out[0].pose.pose)[0] == pytest.approx(ref[0]+.02)
    assert all(v > 0 for v in out[0].pose.covariance[::7])
    b.status, b.text, b.last_status = Msg(publish=lambda x: None), Msg, None
    b.node = Msg(get_logger=lambda: Msg(info=lambda x: None))
    b.graph = b.bias.calibrated = True
    b.bias.last_wheel = b.bias.last_imu = .7
    assert b.checked_pose(.72) is out[0]
    with pytest.raises(ValueError, match='stale'):
        b.checked_pose(1.1)
    assert s.fault
    b.reset(False)
    assert not b.selector.fault and b.last_msg is None and not b.bias.calibrated


def test_adaptive_preempts_horizontal_drift_before_tilt():
    s = Selector(Course(map_directory('v3.4')), 'adaptive')
    for i in range(4):
        sample(s, i*.1, s.entry-.11+i*.04)
    assert s.phase == 'FUSED'
    ref = s.history[-1][1]
    s.add(.39, ref)
    s.add(.41, ref)
    drift = (ref[0]+.14, *ref[1:])
    assert plausible(drift, ref)
    assert s.choose(.4, drift, lambda seed: (ref[0]-.01, *ref[1:3]))[0] == 'wall'
    assert s.phase == 'DEGRADED'


@pytest.mark.parametrize('version', ['v3.4', 'v4.3', 'v4.5', 'v4.6'])
@pytest.mark.parametrize('mode', ['turn_dr', 'adaptive'])
def test_biased_turn_with_synthetic_ranges_from_map(version, mode):
    # Simulate noisy bearings to nearby map walls. No vehicle dynamics or real EKF.
    folder = map_directory(version)
    course = Course(folder)
    s = Selector(course, mode)
    model = Walls.load(folder, course)
    rng = np.random.default_rng(19)

    def scan_match(seed):
        near = model.tree.query_ball_point([x, y], 5.9)
        delta = model.tree.data[near]-[x, y]
        angle = np.arctan2(delta[:, 1], delta[:, 0])
        order = np.argsort(np.linalg.norm(delta, axis=1))
        ids = order[np.unique(np.round(angle[order]*90), return_index=True)[1]]
        xy = delta[ids] @ [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
        scan = np.c_[xy+rng.normal(0., .012, size=xy.shape), np.ones(len(xy))]
        return model.match(scan, seed)

    x0, y0, _, initial = course.pose(s.entry-.35)
    b = stationary(5., heading=initial)
    assert b.calibrated
    b.set_stop(False)
    for i, pos in enumerate(np.arange(s.entry-.35, s.exit+.4, .035)):
        t = 7.+.1*i
        x, y, z, a = course.pose(pos)
        # Generate gyro samples over [t, t+.1) from the corresponding yaw change.
        following = course.pose(pos+.035)[3]
        rate = math.remainder(following-a, 2*math.pi)/.1
        for step in range(10):
            u = t+.01*step
            b.wheel(u, .35)
            b.correct(u, rate + (5.+rng.normal(0., .1))*DEG)
        b.scan(t, None)  # In motion, wheel feedback prevents static checks.
        ref = (x+.025, y-.02, a+.014, z, 0., 0.)
        s.add(t-.01, ref)
        s.add(t+.01, ref)
        fix = (x, y, a, z, 0., 0.) if pos < s.entry or pos >= s.exit else None
        out = s.choose(t, fix, scan_match)
        if out:
            mx, my, heading = out[1][:3]
            b.observation(t, out[0], (mx-x0, my-y0, heading))
        assert b.calibrated, b.fault
        assert not s.fault
        if s.entry+.1 < pos < s.exit-.1:
            assert out[0] == 'wall' and math.dist(out[1][:2], (x, y)) < .03
    assert s.phase == 'FUSED'


def test_exit_jitter_requires_new_streak():
    s = enter()
    s.progress = s.exit-.02
    for i, offset in enumerate([.02, .03, -.01, .01, .04, .07, .10]):
        out = sample(s, .4+i*.1, s.exit+offset)
        assert out[0] == ('wall' if i < 6 else 'ndt')


def test_no_turn_start_without_straight_and_no_unbounded_fallback():
    s = Selector(Course(map_directory('v3.4')), 'turn_dr')
    assert sample(s, .1, s.entry+.2) is None and s.fault
    s = enter()
    s.start -= 35.
    assert sample(s, .4, s.entry+.03) is None
    assert 'time' in s.fault


@pytest.mark.parametrize('stream', ['imu', 'wheel', 'cloud'])
def test_dropout_requires_reverification(stream):
    b = stationary(5.)
    if stream == 'imu':
        b.correct(7.5, b.value)
    elif stream == 'wheel':
        b.wheel(7.5, 0.)
    else:
        b.scan(7.5, walls())
    assert not b.calibrated and 'interrupted' in b.fault


def test_bridge_reports_estimate_residual_and_waits_for_stop():
    b = Bridge.__new__(Bridge)
    b.mode, b.ready, b.stopped = 'turn_dr', None, False
    b.course = Course(map_directory('v3.4'))
    b.now = lambda: 0.
    b.reset(True)
    out = []
    b.status, b.text, b.last_status = Msg(publish=out.append), Msg, None
    b.node = Msg(get_logger=lambda: Msg(info=lambda x: None))
    b.graph = True
    with pytest.raises(ValueError, match='STOP'):
        b.checked_pose(0.)
    b.set_stop(True)
    feed(b.bias, 0., 7., 5.)
    b.selector.phase, b.selector.last = 'FUSED', 6.9
    b.last_msg = pose_msg()
    assert b.checked_pose(7.) is b.last_msg
    assert all(k in out[-1].data for k in ('FUSED', 'input=', 'estimate=', 'bias=', 'residual=', 'output='))
    b.set_stop(False)
    with pytest.raises(ValueError, match='stale'):
        b.checked_pose(7.4)
    assert not b.bias.calibrated
    feed(b.bias, 7.5, 15., 5.)
    assert not b.bias.calibrated


@pytest.mark.parametrize('version,lead', [('v4.5', 2.8), ('v4.6', 2.89)])
def test_hold_precedes_sparse_scan_and_is_directional(version, lead):
    course = Course(map_directory(version))
    s = Selector(course, 'turn_dr')
    assert course.pose(s.entry)[1] == pytest.approx(-6.58, abs=.02)
    assert Selector(course, 'adaptive').entry == pytest.approx(s.entry+lead-1.4)
    a, _ = course.project(-22., -4.65, -92*DEG)
    assert a < s.entry
    for i, station in enumerate(np.arange(a, s.entry+.22, .035)):
        t = .1*i
        out = sample(s, t, station)
        if station >= s.entry:
            assert s.phase == 'TURN_DR' and out[0] == 'wall'
    assert s.start is not None
    # Even perfect NDT must stay out of the EKF during a wall dropout.
    assert sample(s, t+.1, station+.035, wall=False) is None
    assert sample(s, t+.2, station+.070, wall=True)[0] == 'wall'


def test_v45_recorded_approach_offset_still_latches_stop():
    s = Selector(Course(map_directory('v4.5')), 'turn_dr')
    # Hand-driven approach near 85 s, displaced from the v4.5 centreline.
    ref = (-21.67, -4.97, -90*DEG, 0., 0., 0.)
    s.add(.09, ref)
    s.add(.11, ref)
    assert s.choose(.1, ref, lambda p: p) is None
    assert 'off course' in s.fault
    assert sample(s, .2, s.entry-.5) is None


def test_rejoin_checks_innovation_and_latches_relapse():
    s = enter()
    s.progress = s.exit-.01

    def recovered(i, error=0., dt=0.):
        t = .4+.1*i+dt
        x, y, z, yaw = s.course.pose(s.exit+.035*i+.01)
        ref = (x, y, yaw, z, 0., 0.)
        s.add(t-.01, ref)
        s.add(t+.01, ref)
        return s.choose(t, (x+error, *ref[1:]), lambda _: ref[:3])

    for i, error in enumerate([.08, -.08, .08, -.08, .08, -.08]):
        assert recovered(i, error)[0] == 'wall'
    assert not s.fault
    for i in range(6, 9):
        assert recovered(i)[0] == 'wall'
    assert recovered(9)[0] == 'ndt'
    assert s.phase == 'FUSED'
    assert recovered(10, .14) is None and 'unstable' in s.fault
    assert recovered(11) is None


def test_turn_dr_missing_post_exit_fix_stays_on_walls_until_timeout():
    s = enter()
    s.progress = s.exit-.01
    for i in range(20):
        result = sample(s, .4+i*.1, s.exit+.01, missing=(i%3 == 2))
        assert result[0] == 'wall'
    assert sample(s, 2.51, s.exit+.01) is None
    assert 'did not recover' in s.fault


def test_manual_bridge_motion_before_calibration_latches_fault():
    b = Bridge.__new__(Bridge)
    b.now = lambda: 1.
    b.mode, b.course = 'turn_dr', Course(map_directory('v4.5'))
    b.stopped, b.manual, b.ready = True, True, None
    b.reset(True)
    msg = Msg(header=Msg(stamp=Msg(sec=1, nanosec=0)), longitudinal_velocity=.2)
    b.observe('wheel', msg)
    assert b.moved and not b.stopped
    assert 'motion before' in b.selector.fault
    b.reset(False)
    assert not b.selector.fault and not b.moved


@pytest.mark.parametrize('version', ['v4.5', 'v4.6'])
def test_full_turn_including_bad_ndt_and_first_second_after_exit(version):
    course = Course(map_directory(version))
    s = Selector(course, 'turn_dr')
    t = 0.
    for station in np.arange(s.entry-.5, s.exit+.7, .035):
        x, y, z, heading = course.pose(station)
        ref = (x, y, heading, z, 0., 0.)
        s.add(t-.01, ref)
        s.add(t+.01, ref)
        inside = s.entry <= station < s.exit
        fix = (x+.56, y, heading+.4, z, 0., 0.) if inside else ref
        out = s.choose(t, fix, lambda p: (x+.01, y, heading))
        if inside:
            assert out[0] == 'wall' and s.phase == 'TURN_DR'
        assert not s.fault
        t += .1
    assert s.phase == 'FUSED' and s.rejoined is not None and t-s.rejoined > 1.


def blocked_start():
    """Reproduce a timeout at rest on the v4.6 approach before mode transition."""
    b = Bridge.__new__(Bridge)
    b.mode, b.ready, b.stopped, b.manual = 'turn_dr', None, True, False
    b.course = Course(map_directory('v4.6'))
    b.clock = 0.
    b.now = lambda: b.clock
    b.reset(True)
    b.graph = True
    b.log, b.published = [], []
    b.pose_out = Msg(publish=b.published.append)
    b.status, b.text, b.last_status = Msg(publish=b.log.append), Msg, None
    b.node = Msg(get_logger=lambda: Msg(info=lambda x: None))
    b.bias = stationary(.2)
    for t in (6.7, 6.8, 6.9):
        sample(b.selector, t, 30.42)
    b.clock = 7.32
    for i in range(700, 733):
        b.bias.wheel(i*.01, 0.)
    with pytest.raises(ValueError, match='stale IMU'):
        b.checked_pose(b.now())
    assert 'age_ms imu=330 wheel=0' in b.log[-1].data
    return b


def stationary_updates(b, begin, end):
    from localization_bridge import planar_pose
    x, y, z, yaw = b.course.pose(30.42)
    ref = (x, y, yaw, z, 0., 0.)
    cloud = walls()
    for i in range(begin, end):
        t = b.clock = i*.01
        b.bias.wheel(t, 0.)
        b.bias.correct(t, (.2+.08*math.sin(4*i))*DEG)
        if i % 10 == 0:
            b.bias.scan(t, cloud)
            b.selector.add(t-.01, ref)
            b.selector.add(t+.01, ref)
            header = Msg(stamp=t)
            b.scans.append((t, header, cloud))
            b.fixes[t] = planar_pose(pose_msg, header, ref[:3], z)
            b.flush()


def test_blocked_request_cannot_recover_in_auto_and_needs_new_stop_evidence():
    b = blocked_start()
    b.set_stop(False)
    b.set_stop(False)  # successive operation mode updates
    stationary_updates(b, 733, 1450)
    assert not b.published and not b.selector.fault
    with pytest.raises(ValueError, match='stale IMU'):
        b.checked_pose(b.now())
    b.set_stop(True)
    stationary_updates(b, 1450, 2040)
    assert b.published and not b.bias.calibrated
    with pytest.raises(ValueError, match='stale IMU'):
        b.checked_pose(b.now())
    stationary_updates(b, 2040, 2150)
    assert b.bias.calibrated and b.checked_pose(b.now()) is b.published[-1]


@pytest.mark.parametrize('event', ['motion', 'gap', 'turn', 'prior movement', 'new fault'])
def test_blocked_request_requires_uninterrupted_stationary_feedback(event):
    b = blocked_start()
    if event == 'turn':
        b.selector.start = 7.
    if event == 'prior movement':
        b.moved = True
    if event == 'new fault':
        b.bias.fault = 'gyro and LiDAR heading disagree'
    b.set_stop(False)
    if event == 'motion':
        b.clock = 7.35
        b.observe('wheel', Msg(header=Msg(stamp=Msg(sec=7, nanosec=350000000)),
                               longitudinal_velocity=.1))
    if event == 'gap':
        b.clock = 7.6
    else:
        stationary_updates(b, 736, 751)
    b.set_stop(True)
    assert b.selector.fault and not b.published
    with pytest.raises(ValueError):
        b.checked_pose(b.now())


def test_wheel_timeout_has_its_own_reason():
    b = stationary(.2)
    assert not b.stale_input(7.23)
    assert b.stale_input(7.26) == 'stale wheel'
