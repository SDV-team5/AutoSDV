"""Map geometry and a manual inbound pass with delayed and incorrect poses."""
import math
from types import SimpleNamespace as Msg

import numpy as np
import pytest

from map_dir import map_directory
from marked_bench import road_chain
from ndt_entry import EntryGate, pose_xy_yaw
from ndt_test import arguments, stack_options


@pytest.mark.parametrize('version', ['v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3'])
def test_entry_edges_and_manual_launch(version, tmp_path, monkeypatch):
    monkeypatch.delenv('FIELD_CAR', raising=False)
    args = arguments(['--mode', 'entry', '--map', version, '--replay'])
    opts = stack_options(args, tmp_path)
    assert all(opts['launch_'+key] == 'false' for key in
               ('vehicle', 'vehicle_interface', 'planning', 'control', 'system', 'sensing_driver'))
    lanes = {lane.id: lane for lane in road_chain(args.map)}
    for side in ('left', 'right'):
        edge = np.vstack([getattr(lanes[i], side)[:-1, :2] for i in (2157, 2427, 2424, 2438)]
                         + [getattr(lanes[2435], side)[:5, :2]])
        dx, dy = np.diff(edge, axis=0).T
        assert np.max(abs(np.diff(np.unwrap(np.arctan2(dy, dx))))) < math.radians(5)
    for i in (2427, 2424, 2438):
        lane = lanes[i]
        assert len(lane.left) == len(lane.right) == len(lane.mapped_centerline)
        direction = np.gradient(lane.mapped_centerline[:, :2], axis=0)
        for sign, side in ((1, lane.left), (-1, lane.right)):
            offset = (side-lane.mapped_centerline)[:, :2]
            assert np.all(sign*(direction[:, 0]*offset[:, 1]-direction[:, 1]*offset[:, 0]) > 0)


@pytest.mark.parametrize('args', [['--map', 'v3.0'], ['--map', 'v3.1', '--after', '10'],
                                  ['--pcd', 'pointcloud_map.pcd']])
def test_entry_requires_position_and_map(args):
    with pytest.raises(SystemExit):
        arguments(['--mode', 'entry', *args])


def pose(g, s):
    x, y, _, h = g.course.pose(s)
    return x, y, h


def move(g, t, s):
    g.tick(t)
    g.twist = t
    p = pose(g, s)
    g.odometry(t, p)
    return p


def approach(version='v3.1'):
    g = EntryGate(map_directory(version))
    assert not g.accept(1., None)
    g.reset(True)
    for i in range(20):
        t = 10+i*.05
        point = move(g, t, g.start-.5+i*.025)
        assert g.phase == 'ARMED'
        if i % 2:
            assert g.accept(t, point)
    move(g, 11., g.start+.001)
    assert g.phase == 'HOLD'
    return g


@pytest.mark.parametrize('version', ['v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3'])
def test_one_way_hold_and_recovery(version):
    g = approach(version)
    assert g.end-g.start == pytest.approx(4.572, abs=.001)
    if version.startswith('v4.'):
        endpoint = (-22.03234, -2.64024)
        wrong = (-21.75619, 4.37703, math.radians(86.803))  # 6322 in the new frame
    else:
        endpoint = (-22.381, -2.263)
        wrong = (-21.97645, 4.74825, math.radians(85.755))
    assert pose(g, g.end)[:2] == pytest.approx(endpoint, abs=.001)
    for i in range(1, 183):
        t = 11+i*.05
        p = move(g, t, g.start+i*.025)
        assert g.phase == 'HOLD'
        assert not g.accept(t, wrong if 50 <= i < 70 else p)
    p = move(g, 20.15, g.end+.01)
    assert g.phase == 'CHECK' and not g.accept(20.10, p)  # delayed pre-exit fix
    for i in range(1, 8):
        t = 20.15+i*.1
        move(g, t, g.end+.01)
        fix = {1: wrong, 4: (*p[:2], p[2]+.12)}.get(i, p)
        assert g.accept(t-.05, fix) == (i == 7)
        assert not g.accept(t-.05, fix)  # duplicates cannot count toward recovery
    assert g.phase == 'RESUMED'
    move(g, 21., g.end+.01)
    assert not g.accept(20.95, wrong)
    assert g.accept(21., p)
    g.tick(2.)
    assert g.phase == 'WAIT'


@pytest.mark.parametrize('fault', ['stale', 'wrong_branch', 'late_init', 'timeout', 'no_match'])
def test_fault_blocks_corrections_until_new_init(fault):
    g = approach()
    if fault == 'stale':
        g.tick(11.6)
    elif fault == 'wrong_branch':
        move(g, 11.05, g.course.seam[2255]+2.674)
    elif fault == 'late_init':
        g.reset(True)
        move(g, 11.05, g.start+.1)
    elif fault == 'timeout':
        for i in range(52):
            move(g, 11.1+.4*i, g.start+.01)
    else:
        for i in range(1, 51):
            move(g, 11+.25*i, min(g.start+i*.12, g.end+.1))
    assert g.phase == 'STOP' and not g.accept(g.now, pose(g, g.start))
    g.reset(True)
    move(g, 35., g.start-.5)
    assert g.phase == 'ARMED'


def test_wait_for_ekf_tick_and_forward_original_scan():
    g = EntryGate(map_directory('v3.1'))
    g.reset(True)
    x, y, h = move(g, 10., g.start-.5)
    q = Msg(x=0., y=0., z=math.sin(h/2), w=math.cos(h/2))
    p = Msg(position=Msg(x=x, y=y, z=0.), orientation=q)
    fix = Msg(header=Msg(frame_id='map'), pose=Msg(pose=p, covariance=[0.]*36))
    assert g.sample('ndt', 10.015, 10.01, fix) is None
    assert g.sample('ekf', 10.02, 10.02, Msg(header=fix.header, pose=fix.pose)) is fix
    fix.pose.covariance[0] = math.nan
    assert pose_xy_yaw(fix) is None
    fix.pose.covariance[0] = 0.
    q.w = math.nan
    assert pose_xy_yaw(fix) is None
    twist = Msg(twist=Msg(twist=Msg(linear=Msg(x=-.2), angular=Msg(z=0.))))
    g.sample('twist', 10.04, 10.04, twist)
    assert g.phase == 'STOP'


def test_guarded_manual_test_and_dense_candidate(tmp_path):
    args = arguments(['--map', 'v4.1', '--mode', 'guarded', '--candidate'])
    opts = stack_options(args, tmp_path)
    assert all(opts['launch_'+key] == 'false' for key in ('control', 'vehicle_interface', 'planning'))
    assert opts['cuda_ndt_param_file'] == opts['ndt_param_file']
    import yaml
    from pathlib import Path
    def params(key):
        path = Path(opts[key])
        assert path.parent == tmp_path
        return yaml.safe_load(path.read_text())['/**']['ros__parameters']
    ndt = params('ndt_param_file')
    assert ndt['ndt']['resolution'] == 1.45
    assert ndt['score_estimation']['converged_param_nearest_voxel_transformation_likelihood'] == 2.
    grid = params('ndt_voxel_grid_param_file')
    assert all(grid['voxel_size_'+axis] == .16 for axis in 'xyz')
    with pytest.raises(SystemExit):
        arguments(['--map', 'v4.1', '--mode', 'guarded', '--after', '2'])


def test_guarded_recovery_requires_three_fresh_scans_and_times_out():
    from ndt_entry import GuardedGate
    g = GuardedGate()
    g.reset(True)
    good = (0., 0., math.pi-.01)
    def sample(i, point):
        t = 10+i*.1
        g.tick(t)
        g.twist = t
        g.odometry(t, good)
        return g.accept(t, point)
    assert [sample(i, good) for i in range(3)] == [False, False, True]
    assert not sample(3, (.60, 0., math.pi))
    assert not sample(4, good)
    assert not sample(5, (0., 0., 0.))
    assert [sample(i, (0., 0., -math.pi+.01)) for i in range(6, 9)] == [False, False, True]
    for i in range(9, 26):
        assert not sample(i, (.40, 0., math.pi))
    assert g.phase == 'STOP'
    assert not sample(26, good)
    g.reset(True)
    assert g.phase == 'CHECK' and g.last_forward is None
