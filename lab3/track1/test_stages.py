"""Route geometry, fail-closed permissions and Stage 4 bag grading."""
import math
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from autosdv_speed_limit.speed_limit import staged_limit
from benchmark import grade
from challenge import peak_points, turn_points
from map_dir import map_directory
from marked_bench import road_chain
from stage_course import Course, Governor, MAX_SPEED
from stages import healthy


@pytest.fixture(scope='module')
def course():
    return Course(map_directory('v3.1'))


@pytest.mark.parametrize('version, sign', [('v3.1', 1), ('v3.2', -1)])
def test_signed_arc_and_connectors(version, sign):
    folder = map_directory(version)
    lanes = road_chain(folder)
    assert len(lanes) == 23
    assert not {2462, 2469}.intersection(l.id for l in lanes)
    arcs = [l.mapped_centerline for l in lanes if l.id in (2498, 2476, 2521)]
    points = np.vstack([p[:-1, :2] for p in arcs]+[arcs[-1][-1:, :2]])
    step = np.diff(points, axis=0)
    length = np.linalg.norm(step, axis=1)
    chord = np.linalg.norm(points[2:] - points[:-2], axis=1)
    k = 2*np.cross(step[:-1], step[1:])/(length[:-1]*length[1:]*chord)
    np.testing.assert_allclose(k, sign/1.27, atol=2e-6)
    for lane in lanes:
        if lane.id not in (2435, 2489, 2498, 2476, 2521, 2512):
            continue
        line = lane.mapped_centerline[:, :2]
        left, right = lane.left[:, :2], lane.right[:, :2]
        direction = np.gradient(line, axis=0)
        assert (np.cross(direction, left-line) > 0).all()
        assert (np.cross(direction, right-line) < 0).all()
    old = yaml.safe_load((map_directory('v3.0')/'track.yaml').read_text())
    new = yaml.safe_load((folder/'track.yaml').read_text())
    assert old['parking_poses'][0] == new['parking_poses'][0]
    a, b = [doc['parking_poses'][1] for doc in (new, old)]
    assert math.hypot(a['x']-b['x'], a['y']-b['y']) == pytest.approx(.16)


@pytest.mark.parametrize('version', ['v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3'])
def test_one_route_requires_distinct_stops(version):
    c = Course(map_directory(version))
    assert c.limit(c.fast) == 2.5 and c.limit(c.brake_end) == pytest.approx(2/3.6)
    g = Governor(c, 1, 4)
    t = 0.
    seen = []
    for s in np.arange(c.start, c.finish, .025):
        x, y, _, heading = c.pose(s)
        assert c.project(x, y, heading, s-.025)[0] == pytest.approx(s, abs=.01)
        limit = g.step(t, s, .5)
        assert 0 <= limit <= min(c.limit(s), MAX_SPEED)
        if g.waiting:
            seen.append(g.waiting)
            assert limit == 0.
            if g.waiting != 1:
                assert .4 < c.gates[g.waiting]-s < 1.5
            with pytest.raises(ValueError):
                g.grant(t)
            for _ in range(20):
                t += .05
                assert g.step(t, s, 0.) == 0.
            g.grant(t)
        if s < c.gates[4]:
            assert limit <= .69
        if c.gates[4] <= s <= c.bump+.5:
            assert limit <= 1.
        t += .05
    assert seen == [1, 2, 3, 4]


def test_gate_and_expiring_heartbeat(course):
    g = Governor(course, 4, 4)
    with pytest.raises(ValueError, match='permission line'):
        g.step(0., course.gates[4]-.30, 0.)
    assert staged_limit(2.5, .1, .1, 1, MAX_SPEED) == 2.5
    assert staged_limit(2.51, .1, .1, 1, MAX_SPEED) == 0.
    assert staged_limit(1.98, .1, .1, 1) == 1.98
    for args in [(2.01, 0, 0, 1), (1., .4, 0, 1), (1., 0, .4, 1), (1., 0, -.1, 1),
                 (1., 0, 0, 2), (math.nan, 0, 0, 1), (1., 0, 0, 0)]:
        assert staged_limit(*args) == 0.


def test_stage4_bump_peak_and_early_braking(course):
    g = Governor(course, 4, 4)
    for t in (0., .75):
        assert g.step(t, course.gates[4]-1., 0.) == 0.
    g.grant(.75)
    assert g.step(1., course.gates[4], .69) == 1.
    assert g.step(9.6, course.bump, 1.) == 1.
    assert g.phase == 'bump'
    highest = 0.
    s = course.fast
    for i in range(80):
        v = min(2.38, 1.+i*.045)
        cap = g.step(10.5+i*.05, s, v)
        s += v*.05
        highest = max(highest, cap)
        assert 0 < cap <= MAX_SPEED
    assert g.peak == 2.38 and highest == MAX_SPEED == 2.5 and cap < highest
    assert g.step(15., course.brake_end-.25, 1.) <= course.limit(course.brake_end)
    assert g.phase == 'brake'


def test_stationary_spin_and_stale_input():
    obj = SimpleNamespace
    stamp = obj(sec=5, nanosec=0)
    pose = obj(position=obj(x=1., y=1.), orientation=obj(x=0., y=0., z=0., w=1.))
    sample = obj(header=obj(stamp=stamp, frame_id='map'), pose=obj(pose=pose), longitudinal_velocity=0.,
                 twist=obj(twist=obj(angular=obj(z=.3))))
    with pytest.raises(ValueError, match='rotating'):
        healthy(5., sample, sample, sample)
    sample.twist.twist.angular.z = 0.
    with pytest.raises(ValueError, match='stale'):
        healthy(5.6, sample, sample, sample)


def test_brake_correction_survives_crossing_into_2417(course):
    g = Governor(course, 4, 4)
    g.waiting = None
    g.step(0., course.gates[4], .69)
    for i in range(15):
        assert g.step(19.+.05*i, course.brake_end-.6+.04*i, .8) <= course.limit(course.brake_end)
    # A single slower wheel sample must not undo the coasting correction.
    reduced = g.step(19.75, course.brake_end, .5)
    assert 0. < reduced < .5
    for i in range(1, 30):
        restored = g.step(19.75+.05*i, course.brake_end+.017*i, .34)
        assert reduced <= restored < course.limit(course.brake_end)
    assert restored > .5


def test_benchmark_uses_measured_speed_and_continuous_permission(course):
    # A constant 1 m/s to the bump, 2 m/s over a short section, then a stop.
    v = np.repeat([0., 1., 2., .5], [21, 220, 121, 600])
    t = np.arange(len(v))*.05
    s = course.gates[4]-1.15+np.cumsum(v)*.05
    v[s >= course.finish] = 0.
    s = np.minimum(s, course.finish)
    poses = np.c_[t, s, np.zeros_like(t)]
    wheel = np.c_[t, v]
    grant = [dict(stamp=.95, stage=4, key=course.key, event='permission')]
    result = grade(course, poses, wheel, grant)
    assert result['passed'] and result['approach_avg_mps'] == pytest.approx(1.)
    assert result['peak_points_of_10'] == 6. and result['estimated_points_of_15'] == 11.
    assert not grade(course, poses, wheel, [])['passed']
    bad = wheel.copy()
    bad[245, 1] = 2.12
    assert not grade(course, poses, bad, grant)['checks']['speed_ceiling']
    one = wheel.copy()
    one[one[:, 1] == 2., 1] = 1.99
    one[245, 1] = 2.
    assert grade(course, poses, one, grant)['passed']
    one[245, 1] = 1.999
    assert grade(course, poses, one, grant)['peak_points_of_10'] == 0.
    lower_cap = [dict(grant[0], max_speed_mps=1.9)]
    assert not grade(course, poses, wheel, lower_cap)['checks']['speed_ceiling']
    slow = poses.copy()
    slow[:, 0] = np.where(t > 16, 16+2*(t-16), t)
    slow_wheel = np.c_[slow[:, 0], v]
    result = grade(course, slow, slow_wheel, grant)
    assert result['approach_avg_mps'] == pytest.approx(1.)
    assert result['full_avg_mps'] < 1. and result['estimated_points_of_15'] == 0.
    assert not grade(course, poses, np.delete(wheel, slice(50, 66), axis=0), grant)['checks']['coverage']


def test_v2_scores():
    assert [peak_points(1., v) for v in (1.999, 2., 2.5, 3.)] == [0., 6., 8., 10.]
    assert peak_points(.999, 3.) == 0.
    assert [turn_points(t, True) for t in (49, 50, 60, 90, 150, 170)] == [20, 20, 18, 12, 0, 0]
    assert turn_points(40, False) == 0


def test_run_ceiling_applies_before_and_after_bump(course):
    g = Governor(course, 4, 4, max_speed=.4)
    assert g.key != Governor(course, 4, 4).key
    g.waiting = None
    for i, s in enumerate(np.arange(course.gates[4]-1., course.finish, .05)):
        assert 0 <= g.step(i*.05, s, .4) <= .4
    assert staged_limit(.5, .01, .01, 1, .4) == 0.
    assert staged_limit(2.1, .01, .01, 1, 2.2) == 2.1
    assert staged_limit(2.3, .01, .01, 1, 2.2) == 0.


def test_time_budget_never_raises_a_lane_limit(course):
    g = Governor(course, 4, 4, target_average=1.05)
    g.waiting = None
    g.step(0., course.gates[4], .69)
    assert g.step(10., course.bump, 1.) == 1.
    assert g.step(17., course.brake_end, .5) == .5
    assert .5 < g.step(20., course.brake_end, .5) < course.limit(course.brake_end)
    assert g.step(30., course.brake_end, .5) < course.limit(course.brake_end)
    assert g.time_left < 0
    assert Governor(course, 4, 4, target_average=1.1).key != g.key


@pytest.mark.parametrize('mode', ['staged', 'rviz', 'short'])
def test_v2_bag_one_peak_sample_and_recorded_settings(tmp_path, course, mode):
    rosbag = pytest.importorskip('rosbag2_py')
    import json
    from rclpy.serialization import serialize_message
    from autoware_vehicle_msgs.msg import VelocityReport
    from autoware_internal_planning_msgs.msg import VelocityLimit
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from benchmark import ODOM, STATUS_TOPIC, WHEEL, LIMITS, read_bag

    path = tmp_path/'one_peak'
    writer = rosbag.SequentialWriter()
    writer.open(rosbag.StorageOptions(uri=str(path), storage_id='sqlite3'), rosbag.ConverterOptions('', ''))
    for name, typ in [(ODOM, 'nav_msgs/msg/Odometry'), (WHEEL, 'autoware_vehicle_msgs/msg/VelocityReport'),
                      (STATUS_TOPIC, 'std_msgs/msg/String'),
                      *((key, 'autoware_internal_planning_msgs/msg/VelocityLimit') for key in LIMITS)]:
        writer.create_topic(rosbag.TopicMetadata(name=name, type=typ, serialization_format='cdr'))
    s = course.gates[4]-1.15
    finish = course.finish - (.60 if mode == 'short' else 0.)
    for i in range(0 if mode == 'staged' else 21, 600):
        stamp = 100_000_000_000+i*50_000_000
        if i < 21 or s >= finish:
            v = 0.
        elif i < 241:
            v = 1.
        else:
            v = 1.97 if i < 362 else .5
        if i == 270:
            v = 2.
        if mode != 'staged' or i == 19:
            event = dict(stamp=stamp/1e9, key=course.key, event='permission', stage=4, mode='staged',
                         max_speed_mps=2.1, target_average_mps=1.1)
            if mode != 'staged':
                event.update(mode='rviz', event='sample', phase='fast' if 241 <= i < 362 else 'course')
            writer.write(STATUS_TOPIC, serialize_message(String(data=json.dumps(event))), stamp)
        s = min(finish, s+.05*v)
        odom = Odometry()
        odom.header.frame_id = 'map'
        odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(stamp, 10**9)
        pos = odom.pose.pose.position
        pos.x, pos.y, pos.z, _ = course.pose(s)
        wheel = VelocityReport(header=odom.header, longitudinal_velocity=v)
        writer.write(ODOM, serialize_message(odom), stamp)
        writer.write(WHEEL, serialize_message(wheel), stamp)
        if i == 270:
            for k, key in enumerate(LIMITS):
                msg = VelocityLimit(stamp=odom.header.stamp, max_velocity=2.-.1*k)
                writer.write(key, serialize_message(msg), stamp)
    del writer
    result = read_bag(path, course)
    peaks = result['stage4_peaks_mps']
    assert peaks['request'] == peaks['wheel'] == 2.
    assert peaks['selected_limit'] == pytest.approx(1.8) and peaks['smoother_limit'] == pytest.approx(1.7)
    if mode == 'short':
        assert result['partial'] and not result['passed']
        assert result['peak_mps'] == 2. and 'estimated_points_of_15' not in result
        assert result['observed_avg_mps'] > 1.
        return
    assert result['mode'] == mode
    assert ('permission' in result['checks']) == (mode == 'staged')
    assert result['passed'] and result['peak_points_of_10'] == 6.
    assert result['max_speed_mps'] == 2.1 and result['target_average_mps'] == 1.1
