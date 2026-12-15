"""Route geometry, fail-closed permissions and Stage 4 bag grading."""
import math
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from autosdv_speed_limit.speed_limit import staged_limit
from benchmark import grade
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


@pytest.mark.parametrize('version', ['v3.1', 'v3.2'])
def test_one_route_requires_distinct_stops(version):
    c = Course(map_directory(version))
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
    assert staged_limit(1.98, .1, .1, 1) == 1.98
    for args in [(2.01, 0, 0, 1), (1., .4, 0, 1), (1., 0, .4, 1), (1., 0, -.1, 1),
                 (1., 0, 0, 2), (math.nan, 0, 0, 1), (1., 0, 0, 0)]:
        assert staged_limit(*args) == 0.


def test_stage4_bump_hold_and_early_braking(course):
    g = Governor(course, 4, 4)
    for t in (0., .75):
        assert g.step(t, course.gates[4]-1., 0.) == 0.
    g.grant(.75)
    assert g.step(1., course.gates[4], .69) == 1.
    assert g.step(9.6, course.bump, 1.) == 1.
    assert g.phase == 'bump'
    for i in range(75):
        v = min(1.98, 1.+i*.04)
        cap = g.step(10.5+i*.05, course.fast+i*.09, v)
        assert 0 < cap <= MAX_SPEED
    assert g.best_hold >= 1.
    assert g.step(15., course.brake_end-.25, 1.) <= .5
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


def test_benchmark_uses_measured_speed_and_continuous_permission(course):
    # A constant 1 m/s to the bump, 2 m/s over a short section, then a stop.
    v = np.repeat([0., 1., 2., .5], [21, 220, 50, 600])
    t = np.arange(len(v))*.05
    s = course.gates[4]-1.15+np.cumsum(v)*.05
    v[s >= course.finish] = 0.
    s = np.minimum(s, course.finish)
    poses = np.c_[t, s, np.zeros_like(t)]
    wheel = np.c_[t, v]
    grant = [dict(stamp=.95, stage=4, key=course.key, event='permission')]
    result = grade(course, poses, wheel, grant)
    assert result['passed'] and result['approach_avg_mps'] == pytest.approx(1.)
    assert result['hold_at_2_mps_s'] == pytest.approx(2.45)
    assert not grade(course, poses, wheel, [])['passed']
    bad = wheel.copy()
    bad[245, 1] = 2.12
    assert not grade(course, poses, bad, grant)['checks']['speed_ceiling']
    bad[240:291:15, 1] = 1.7
    assert not grade(course, poses, bad, grant)['checks']['fast_hold']
    assert not grade(course, poses, np.delete(wheel, slice(50, 66), axis=0), grant)['checks']['coverage']
