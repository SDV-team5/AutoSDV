"""Timing, launch isolation and comparison checks, independent of ROS hardware."""
import math
from pathlib import Path
from types import SimpleNamespace as Msg

import pytest
import yaml

from live_log import Monitor, yaw_gap
from ndt_test import arguments, stack_options
from ndt_window import Window


def update(w, t):
    for key in ('ndt', 'ekf', 'twist'):
        w.advance(t, key, t)


@pytest.mark.parametrize('mode', ['off', 'shadow', 'baseline'])
def test_countdown_begins_after_init_and_fresh_inputs(mode):
    w = Window(mode, 10.)
    update(w, 40.)
    assert not w.forward and w.start is None
    w.reset(True)
    w.advance(50., 'ekf', 50.)
    w.advance(50., 'twist', 50.)
    w.advance(50., 'ndt', 47.)
    assert w.start is None
    for i in range(20):
        update(w, 51.+i*.5)
        assert w.forward and w.cut is None
    w.advance(61., 'ndt', 60.9)
    assert w.start == 51. and w.cut == 61.
    assert w.forward == (mode == 'baseline')
    update(w, 70.)
    assert w.cut == 61. and w.forward == (mode == 'baseline')
    w.reset(False)
    assert not w.forward and w.cut is None
    w.reset(True)
    update(w, 100.)
    assert w.start == 100. and w.forward


def test_dropout_and_clock_reset():
    w = Window('shadow', 2.)
    w.reset(True)
    update(w, 1.)
    update(w, 2.)
    w.advance(3.2, 'ndt', 3.2)
    assert w.missing(3.2) == ['ekf', 'twist']
    assert w.forward and w.start is None
    update(w, 4.)
    update(w, 5.)
    assert w.forward
    update(w, 6.)
    assert not w.forward and w.cut == 6.
    w.advance(7.5, 'twist', 7.5)
    assert w.missing(7.5) == ['ndt', 'ekf'] and not w.forward
    update(w, 1.)
    assert not w.initialized and w.start is None and w.cut is None


def test_time_matched_angle_across_wrap_and_test_events():
    hist = [(3., math.radians(179)), (3.04, math.radians(-179))]
    assert yaw_gap((3.02, 0, 0, math.pi/2), hist) == pytest.approx(-90.)
    assert yaw_gap((3.02, 0, 0, -math.pi), hist) == pytest.approx(0.)
    assert yaw_gap((3.2, 0, 0, 0), hist) is None
    events = []
    m = Monitor(events.append)
    m.receive('ndt_test', Msg(data='SHADOW'), 3.)
    assert m.sample(10.)['ndt_test'] == 'SHADOW'
    assert events == [dict(time_s=3., event='ndt_test', status='SHADOW')]


def test_live_and_raw_map_replay_options(tmp_path, monkeypatch):
    monkeypatch.delenv('FIELD_CAR', raising=False)
    args = arguments(['--map', 'v2.1'])
    assert args.mode == 'off' and args.after == 10.
    live = stack_options(args, tmp_path)
    assert live['pose_source'] == 'cuda_ndt' and live['vehicle_id'] == 'car_c'
    assert live['launch_sensing_driver'] == 'true' and live['launch_map'] == 'true'
    pcd = args.map / 'pointcloud_map.pcd'
    replay = stack_options(arguments(['--pcd', str(pcd), '--replay']), tmp_path)
    assert replay['pose_source'] == 'ndt' and replay['use_sim_time'] == 'true'
    assert replay['launch_map'] == replay['launch_sensing_driver'] == 'false'
    for config in (live, replay):
        assert config['ndt_param_file'] == config['cuda_ndt_param_file']
        params = yaml.safe_load(Path(config['ndt_param_file']).read_text())['/**']['ros__parameters']
        assert params['sensor_points']['required_distance'] == 2.5
        assert params['ndt']['resolution'] == 2.0
        assert params['ndt']['max_iterations'] == 30
        assert all(config['launch_'+key] == 'false' for key in
                   ('vehicle', 'vehicle_interface', 'planning', 'control', 'perception', 'system'))
    monkeypatch.setenv('FIELD_CAR', 'car_b')
    with pytest.raises(SystemExit):
        arguments(['--map', 'v2.1'])


@pytest.mark.parametrize('args', [[], ['--pcd', 'absent.pcd'], ['--map', 'draft', '--after', 'nan'],
                                  ['--map', 'v2.1', '--after', '0'], ['--map', 'v2.1', '--pcd', 'x.pcd']])
def test_invalid_input(args):
    with pytest.raises(SystemExit):
        arguments(args)


@pytest.mark.parametrize('version', ['v4.5', 'v4.6'])
def test_manual_dr_no_driving_components(tmp_path, version):
    args = arguments(['--car', 'car_c', '--mode', 'turn_dr', '--map', version])
    opts = stack_options(args, tmp_path)
    for key in ('launch_planning', 'launch_control', 'launch_vehicle_interface', 'use_speed_limit'):
        assert opts[key] == 'false'
    assert opts['launch_sensing_driver'] == 'true'
    for extra in (['--car', 'car_b'], ['--after=4'], ['--candidate']):
        with pytest.raises(SystemExit):
            arguments(['--mode', 'turn_dr', '--map', version, *extra])
    with pytest.raises(SystemExit):
        arguments(['--mode', 'turn_dr', '--map', 'v4.3'])


def test_scope_manual_turn_health_expires():
    m = Monitor(lambda event: None)
    m.receive('turn_status', Msg(data='turn_dr | FUSED'), 1.)
    assert m.sample(1.5)['turn_status'] == 'turn_dr | FUSED'
    assert 'STALE' in m.sample(2.5)['turn_status']
