"""Field speed requests, pre-clustering clearance and manual RViz goals."""
from types import SimpleNamespace as Msg

import numpy as np
import pytest

from live_log import Monitor, display
from map_dir import map_directory
from path_clear import StopHold, corridor
from rviz_speed import FieldLimits, full_straight
from stage_course import Course


def cloud(edge=None):
    points = np.c_[np.full(400, 2.), np.linspace(-1, 1, 400), np.full(400, .3)].astype('<f4')
    if edge is not None:
        points[:3] = [1., edge, .2]
    return scan(points)


def scan(points):
    points = np.asarray(points, dtype='<f4')
    return Msg(width=len(points), height=1, point_step=12, row_step=points.nbytes,
               data=points.tobytes(), is_bigendian=False, header=Msg(frame_id='base_link'),
               fields=[Msg(name=k, offset=i*4, count=1, datatype=7) for i, k in enumerate('xyz')])


def test_v46_guard_against_static_map_and_obstacle():
    """Check geometric intersections only. A PCD has no scan timing or occlusion."""
    import yaml
    from autosdv_lab3.pointcloud_io import read_pcd
    from scipy.spatial import cKDTree

    folder = map_directory('v4.6')
    course = Course(folder)
    points = read_pcd(str(folder/'pointcloud_map.pcd')).points
    tree = cKDTree(points[:, :2])
    reach = StopHold(.65).reach
    obstacle = yaml.safe_load((folder/'track.yaml').read_text())['temporary_obstacle_xy']
    station, _ = course.project(*obstacle)
    for s in np.arange(course.seam[2355], course.seam[2365], .025):
        x, y, z, yaw = course.pose(s)
        nearby = points[tree.query_ball_point([x, y], 3.), :3]
        c, sn = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -sn], [sn, c]])
        xy = (nearby[:, :2]-[x, y]) @ rotation
        slope = course.pose(s+.5)[2]-course.pose(s-.5)[2]
        body = np.c_[xy, nearby[:, 2]-z-slope*xy[:, 0]]
        assert len(body) >= 100
        assert corridor(scan(body), reach) != 'blocked'
        if .5 < station-s < 1.:
            ox, oy = (np.asarray(obstacle)-[x, y]) @ rotation
            box = [[ox, oy, h] for h in (.10, .15, .20)]
            assert corridor(scan(np.vstack([body, box])), reach) == 'blocked'


def test_foot_at_edge_and_partial_cloud():
    reach = StopHold(.65).reach
    assert corridor(cloud(), reach) == 'clear'
    for y in [0., .40, -.40]:
        assert corridor(cloud(y), reach) == 'blocked'
    assert corridor(cloud(.5), reach) == 'clear'
    msg = cloud()
    msg.header.frame_id = 'robin_w'
    assert corridor(msg, reach) == 'unknown'
    msg = cloud()
    msg.data = bytes(msg.row_step)
    assert corridor(msg, reach) == 'unknown'
    msg.data = msg.data[:-4]
    assert corridor(msg, reach) == 'unknown'


def test_clearance_restarts_after_dropout_reentry_and_motion():
    g = StopHold(.65)
    assert not g.hold(0., False, 0.)
    assert g.hold(0., True, 0.)
    g.observe(.1, 'blocked')
    for i in range(2, 15):
        g.observe(i/10, 'clear')
        assert g.hold(i/10, True, 0.)
    # Both frames arrive between successive timer callbacks.
    g.observe(1.45, 'blocked')
    g.observe(1.50, 'clear')
    assert g.hold(1.50, True, 0.)
    for i in range(16, 34):
        g.observe(i/10, 'clear')
        assert g.hold(i/10, True, .04)
    assert g.hold(3.8, True, 0.)  # stale
    for i in range(39, 54):
        g.observe(i/10, 'clear')
        assert g.hold(i/10, True, 0.)
    g.observe(5.5, 'clear')
    assert not g.hold(5.5, True, 0.)
    g.observe(5.5, 'clear')  # duplicated timestamp
    assert g.hold(5.5, True, 0.)
    assert g.hold(5.6, False, 0.)  # a pose jump cannot release a hold


def test_obstacle_restart_waits_for_motion_and_yields_immediately():
    guard = StopHold(.65)

    def update(i, state, speed=0., requested=.35):
        t = i*.1
        guard.observe(t, state)
        return guard.limit(t, True, speed, requested, True)

    assert update(0, 'clear', .35) == .35
    assert update(1, 'blocked', .35) == 0.
    for i in range(2, 12):
        assert update(i, 'clear') == 0.
    assert update(12, 'unknown') == 0.
    for i in range(13, 28):
        assert update(i, 'clear') == 0.
    for i in range(28, 41):
        assert update(i, 'clear') == .26
    assert update(41, 'clear', .1) == pytest.approx(.266)
    assert update(42, 'clear', .1, .20) == .20
    assert update(43, 'blocked', .1) == 0.
    for i in range(44, 60):
        update(i, 'clear')
    for i in range(60, 78):
        assert update(i, 'clear', .1) == pytest.approx(min(.35, .26+.006*(i-59)))
    assert guard.restart is None


def test_route_must_include_speed_lane_and_exit():
    def route(*ids):
        return Msg(segments=[Msg(preferred_primitive=Msg(id=i)) for i in ids])
    assert full_straight(route(2396, 2385, 2410, 2417))
    assert not full_straight(route(2385, 2410))
    assert not full_straight(route(2410, 2417))
    assert not full_straight(None)


@pytest.mark.parametrize('version', ['v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3'])
@pytest.mark.parametrize('ceiling', [2., 2.5, 3.])
def test_rviz_no_enter_and_no_acceleration_after_relocation(version, ceiling):
    c = Course(map_directory(version))
    g = FieldLimits(c, dict(course_speed_mps=.5, target_average_mps=1.05, max_speed_mps=ceiling))
    assert c.obstacle_zone(c.seam[2352]+2.) and not c.obstacle_zone(c.seam[2476])
    assert g.step(0., c.fast, .5, True) == .5 and g.phase == 'no approach'
    assert g.step(.05, c.fast, .5, False) == .5
    peak = 0.
    requested_peak = min(ceiling, 2.5)
    for i, s in enumerate(np.arange(c.gates[4]-1., c.finish, .05)):
        v = 1. if s < c.fast else requested_peak-.2
        cap = g.step(.1+.05*i, s, v, True)
        assert 0 < cap <= min(ceiling, c.limit(s))
        if s < c.fast:
            assert cap <= 1.
        if s > c.brake_end-.25:
            assert cap <= c.limit(c.brake_end)
        peak = max(peak, cap)
    assert peak == requested_peak
    assert g.step(50., c.fast, .5, True) == 0.
    assert g.step(50.05, c.fast, .5, True) == .5
    assert g.step(50.1, c.fast, .5, False) == .5


def test_live_speed_chain_distinguishes_limits():
    m = Monitor(lambda _: None)
    m.receive('track1', Msg(data='{"phase":"fast","scan":"clear"}'), 1.)
    for key, v in [('request', 2.), ('default', 2.), ('selected', .5), ('current', .45)]:
        m.receive(key+'_limit', Msg(sender='test', max_velocity=v), 1.)
    line = display(m.sample(1.2))
    assert 'fast' in line and 'request 2.00 default 2.00 selected 0.50 smoother 0.45' in line
    assert m.sample(2.)['request_limit_mps'] is None
