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


def stationary(rate, speed=0., drift=0.):
    b = Bias()
    for i in range(320):
        t = i*.01
        b.wheel(t, speed)
        if i % 10 == 0:
            b.scan(t, walls()+t*drift)
        b.correct(t, rate*DEG)
    return b


def test_static_calibration_and_motion():
    b = stationary(.2)
    assert b.calibrated and b.value == pytest.approx(.2*DEG)
    assert b.correct(3.2, .24*DEG) == 0.
    b.wheel(3.21, .2)
    assert b.correct(3.21, .3) == pytest.approx(.3-.2*DEG)
    assert b.correct(3.21, .3) is None
    assert not stationary(.1, speed=.1).calibrated
    assert not stationary(.1, drift=.35).calibrated
    assert not stationary(.6).calibrated
    bad = stationary(-5.)
    assert bad.fault and not bad.calibrated and bad.value == 0.


def sample(s, t, station, tilt=0., wall=True, missing=False):
    x, y, z, yaw = s.course.pose(station)
    ref = (x, y, yaw, z, 0., 0.)
    s.add(t-.01, ref)
    s.add(t+.01, ref)
    return s.choose(t, None if missing else (*ref[:4], tilt, 0.),
                    lambda seed: (x+.01, y, yaw) if wall else None)


@pytest.mark.parametrize('version', ['v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3'])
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


@pytest.mark.parametrize('version', ['v3.4', 'v4.3'])
def test_turn_dr_with_synthetic_ranges_from_map(version):
    # Simulate noisy bearings to nearby map walls. No vehicle dynamics or real EKF.
    folder = map_directory(version)
    course = Course(folder)
    s = Selector(course, 'turn_dr')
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

    for i, pos in enumerate(np.arange(s.entry-.35, s.exit+.4, .035)):
        t = .1*i
        x, y, z, a = course.pose(pos)
        ref = (x+.025, y-.02, a+.014, z, 0., 0.)
        s.add(t-.01, ref)
        s.add(t+.01, ref)
        fix = (x, y, a, z, 0., 0.) if pos < s.entry or pos >= s.exit else None
        out = s.choose(t, fix, scan_match)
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
