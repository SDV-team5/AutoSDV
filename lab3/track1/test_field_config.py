"""Check field settings and the independent mapping launch without starting hardware."""
import os
from pathlib import Path
import shlex
import subprocess

import pytest
import yaml

from field_config import DEFAULT_CONFIG, ROOT, configured_map, load_config
from imu_profile import PROFILE, car_c_parameters
from ndt_test import arguments, stack_options


def write_config(tmp_path, **changes):
    config = yaml.safe_load(DEFAULT_CONFIG.read_text())
    config.update(changes)
    path = tmp_path/'custom.yaml'
    path.write_text(yaml.safe_dump(config))
    return path


@pytest.mark.parametrize('changes', [
    {'v46_steer_ratio': 0}, {'v46_localization_mode': 'bad'},
    {'car': 'car_a'}, {'pose_source': 'cuda'}, {'staged': 'false'}, {'from_stage': 3, 'through': 2},
    {'max_speed_mps': 0}, {'max_speed_mps': 3.1}, {'max_speed_mps': float('nan')},
    {'max_speed_mps': True}, {'course_speed_mps': 1.1}, {'obstacle_stop_margin_m': .49},
    {'zed_serial': 0}, {'zed_serial': {'car_c': 12345678}},
    {'zed_serial': {'car_c': 'bad', 'car_b': None}}, {'max_speed_kmh': 8}, {'target_average_mps': .9}, {'planning_hz': 60}, {'planning_hz': True}])
def test_bad_config(tmp_path, changes):
    with pytest.raises(ValueError):
        load_config(write_config(tmp_path, **changes))


def test_duplicate_setting_rejected(tmp_path):
    path = write_config(tmp_path)
    path.write_text(path.read_text()+'car: car_b\n')
    with pytest.raises(ValueError, match='duplicate'):
        load_config(path)


def test_configured_car_and_serial_in_manual_test(tmp_path, monkeypatch):
    monkeypatch.delenv('FIELD_CAR', raising=False)
    monkeypatch.delenv('ZED_SERIAL', raising=False)
    path = write_config(tmp_path, car='car_b', zed_serial=12345678)
    opts = ['--config', str(path), '--map', 'v3.1']
    args = arguments(opts)
    assert args.zed_serial == 12345678
    assert stack_options(args, tmp_path)['vehicle_id'] == 'car_b'
    assert arguments(opts+['--car', 'car_c']).car == 'car_c'
    assert arguments(opts+['--replay']).zed_serial is None


def test_live_and_replay_matcher_selection(tmp_path):
    path = write_config(tmp_path, pose_source='ndt')

    def matcher(*extra):
        args = arguments(['--config', str(path), '--map', 'v3.1', *extra])
        return stack_options(args, tmp_path)['pose_source']

    assert matcher() == 'ndt'
    assert matcher('--pose-source', 'cuda_ndt') == 'cuda_ndt'
    assert matcher('--replay', '--cuda') == 'cuda_ndt'
    with pytest.raises(SystemExit):
        matcher('--pose-source', 'ndt', '--cuda')


def capture(tmp_path, script, *args, **settings):
    for name in ('play_launch', 'ros2'):
        fake = tmp_path/name
        fake.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
        fake.chmod(0o755)
    env = dict(os.environ, PATH=f"{tmp_path}:{os.environ['PATH']}", TMPDIR=str(tmp_path))
    for key in ('FIELD_CAR', 'ZED_SERIAL'):
        env.pop(key, None)
    lines = subprocess.check_output([ROOT/script, *args], cwd=tmp_path,
                                    env=dict(env, **settings), text=True).splitlines()
    return lines


def test_launch_overrides_and_cap(tmp_path):
    (tmp_path/'alt').symlink_to(ROOT/'lab3/maps/track1-v3.2')
    path = write_config(tmp_path, car='car_b', pose_source='ndt', map='alt', staged=True, follow_line=True,
                        from_stage=2, through=3, max_speed_mps=1.65, obstacle_stop_margin_m=.75)
    assert configured_map(load_config(path)).name == 'track1-v3.2'

    def run(*extra):
        lines = capture(tmp_path, 'launch.sh', '--config', path, *extra)
        return dict(line.split(':=', 1) for line in lines[lines.index('launch')+3:])

    opts = run()
    assert opts['vehicle_id'] == 'car_b'
    assert 'imu_corrector_param_file' not in opts
    assert opts['pose_source'] == 'ndt'
    folder = Path(opts['rc_corner_config_dir'])
    assert Path(opts['map_path']) == folder/'map'
    speed = yaml.safe_load(Path(opts['speed_limit_config']).read_text())
    assert speed['max_speed_mps'] == 1.65
    assert speed['track1_stage_key'].endswith('/1.65/0.5/1.05')
    stop = yaml.safe_load((folder/'obstacle_stop.param.yaml').read_text())['/**']['ros__parameters']
    assert stop['obstacle_stop']['stop_planning']['stop_margin'] == .75
    opts = run('--car', 'car_c', '--pose-source', 'cuda_ndt', '--no-staged', '--no-follow-line', '--map', 'v3.1')
    assert opts['pose_source'] == 'cuda_ndt'
    assert opts['vehicle_id'] == 'car_c' and opts['map_path'].endswith('track1-v3.1')
    assert Path(opts['imu_corrector_param_file']) == PROFILE
    assert Path(opts['speed_limit_config']).name == 'track1_stages.yaml'
    assert yaml.safe_load(Path(opts['speed_limit_config']).read_text())['track1_stage_key'].endswith('/rviz')
    lines = capture(tmp_path, 'launch.sh', '--config', path, '--dry-run')
    assert 'launch' not in lines and any('vehicle_id:=car_b' in s for s in lines)
    assert any('pose_source:=ndt' in s for s in lines)
    lines = capture(tmp_path, 'launch.sh', '--config', path, '--dry-run', '--car', 'car_c',
                    '--zed-serial', '12345678')
    prefix = 'Staged mode holds zero. Run in another sourced terminal: '
    stages = shlex.split(next(s.removeprefix(prefix) for s in lines if s.startswith(prefix)))
    assert stages[:2] == [str(ROOT / 'lab3/track1.sh'), 'stages']
    assert stages[stages.index('--car') + 1] == 'car_c'
    assert stages[stages.index('--zed-serial') + 1] == '12345678'


def test_v46_cuda_field_and_manual_profiles(tmp_path):
    lines = capture(tmp_path, 'launch.sh')
    assert any('mpt.weight.lat_error_weight=4.0' in line for line in lines)
    opts = dict(s.split(':=', 1) for s in lines[lines.index('launch')+3:])
    folder = Path(opts['rc_corner_config_dir'])

    def params(file):
        return yaml.safe_load(Path(file).read_text())['/**']['ros__parameters']

    speed = yaml.safe_load(Path(opts['speed_limit_config']).read_text())
    assert speed['track1_stage_key'].endswith('/0.35/0.5/1.05/steer-132/uturn-0.28/rviz')
    assert speed['max_speed_mps'] == speed['course_speed_mps'] == .35
    assert speed['slow_uturn'] and speed['steering_trial_ratio'] == 132
    optimizer = params(folder/'path_optimizer.param.yaml')
    assert optimizer['option']['enable_outside_drivable_area_stop'] is True
    assert optimizer['option']['use_footprint_polygon_for_outside_drivable_area_check'] is True
    assert optimizer['mpt']['option']['steer_limit_constraint'] is True
    assert optimizer['mpt']['weight']['soft_collision_free_weight'] == 100.
    assert optimizer['mpt']['weight']['lat_error_weight'] == 4.
    manual = stack_options(arguments(['--car', 'car_c', '--map', 'v4.6', '--cuda']), tmp_path)
    for key in ('cuda_ndt_param_file', 'ndt_voxel_grid_param_file', 'ndt_random_downsample_param_file'):
        assert params(opts[key]) == params(manual[key])
    ndt = params(opts['cuda_ndt_param_file'])
    assert ndt['sensor_points']['required_distance'] == 2.5
    assert ndt['ndt']['resolution'] == 1.
    assert ndt['score_estimation']['converged_param_nearest_voxel_transformation_likelihood'] == 1.3
    assert ndt['covariance']['covariance_estimation']['covariance_estimation_type'] == 1
    assert params(opts['ndt_voxel_grid_param_file']) == {'voxel_size_'+axis: .2 for axis in 'xyz'}
    assert params(opts['ndt_random_downsample_param_file'])['sample_num'] == 3000
    assert params(opts['ndt_param_file'])['ndt']['resolution'] == 2.
    avoidance = params(folder/'static_obstacle_avoidance.param.yaml')['avoidance']
    assert avoidance['resample_interval_for_output'] == .5
    assert avoidance['target_filtering']['object_check_goal_distance'] == 3.
    assert avoidance['avoidance']['longitudinal']['nominal_avoidance_speed'] == 1.
    assert params(folder/'mpc.param.yaml')['mpc_weight_lat_error'] == 1.
    stop = params(folder/'obstacle_stop.param.yaml')['obstacle_stop']
    assert stop['stop_planning']['stop_margin'] == .65
    assert stop['obstacle_filtering']['lateral_margin']['nominal']['unknown'] == .30


def test_recording_uses_the_car_c_mapping_stack(tmp_path):
    mapping = capture(tmp_path, 'lab3/mapping.sh', FIELD_CAR='car_b')
    assert mapping[-1] == 'vehicle_id:=car_c'
    assert f'imu_corrector_param_file:={PROFILE}' in mapping
    record = capture(tmp_path, 'lab3/record_map.sh')
    assert record[1:3] == ['bag', 'record']
    assert '/tf_static' in record and '/sensing/camera/zedxm/imu/data' in record
    assert '/sensing/imu/imu_data' in record and '/sensing/lidar/iv_points' in record
    assert '/diagnostics' in record


def test_car_c_imu_source_and_replay(tmp_path, monkeypatch):
    monkeypatch.delenv('FIELD_CAR', raising=False)
    params = car_c_parameters()
    assert [params['angular_velocity_offset_'+k] for k in 'xyz'] == [0.] * 3
    assert [params['angular_velocity_stddev_'+k] for k in ('xx', 'yy', 'zz')] == [.00339] * 3
    arg = f'imu_corrector_param_file:={PROFILE}'
    assert arg in capture(tmp_path, 'lab3/run.sh')
    assert arg in capture(tmp_path, 'lab3/replay.sh', '--track1', '--map', 'v3.1', ZED_SERIAL='invalid')
    assert any(arg in line for line in capture(tmp_path, 'launch.sh', '--dry-run', '--car', 'car_c'))
    for extra in ([], ['--replay'], ['--mode', 'entry'], ['--pose-source', 'ndt']):
        opts = arguments(['--map', 'v3.1', '--car', 'car_c', *extra])
        assert stack_options(opts, tmp_path)['imu_corrector_param_file'] == str(PROFILE)
    opts = arguments(['--map', 'v3.1', '--car', 'car_b'])
    assert 'imu_corrector_param_file' not in stack_options(opts, tmp_path)
    for collision in ('vehicle_id:=car_b', 'imu_corrector_param_file:=old.yaml'):
        with pytest.raises(subprocess.CalledProcessError):
            capture(tmp_path, 'lab3/run.sh', '--map', ROOT/'lab3/map', collision)


def test_rviz_launch_and_planning_rate(tmp_path):
    for rate in (10, 15):
        path = write_config(tmp_path, map='v4.1', planning_hz=rate, staged=False)
        lines = capture(tmp_path, 'launch.sh', '--config', path)
        opts = dict(s.split(':=', 1) for s in lines[lines.index('launch')+3:])
        assert any('RViz goal mode | no Enter' in line for line in lines)
        folder = Path(opts['rc_corner_config_dir'])
        speed = yaml.safe_load(Path(opts['speed_limit_config']).read_text())
        assert speed['track1_stage_key'].endswith('/rviz')
        assert speed['max_speed_mps'] == 2.5 and speed['course_speed_mps'] == .5
        def params(name):
            return yaml.safe_load((folder/(name+'.param.yaml')).read_text())['/**']['ros__parameters']
        assert params('behavior_path_planner')['planning_hz'] == rate
        assert params('lanelet2_map_loader')['center_line_resolution'] == .1
        assert params('path_optimizer')['common']['output_delta_arc_length'] == .2
        stop = params('obstacle_stop')['obstacle_stop']
        assert stop['obstacle_filtering']['stop_obstacle_hold_time_threshold'] == 2.
        assert stop['stop_planning']['min_off_duration'] == 2.


@pytest.mark.parametrize('version', ['v4.1', 'v4.6'])
def test_planning_readback_detects_wrong_rate_and_speed_file(tmp_path, monkeypatch, version):
    import check_planning
    from imu_check import compare
    path = write_config(tmp_path, map=version, staged=False, follow_line=True, planning_hz=15)
    cfg = load_config(path)
    lines = capture(tmp_path, 'launch.sh', '--config', path)
    opts = dict(s.split(':=', 1) for s in lines[lines.index('launch')+3:])
    folder = Path(opts['rc_corner_config_dir'])
    def read(node, name, expected, extra=()):
        if name.endswith('/path_optimizer'):
            assert expected['mpt.weight.lat_error_weight'] == (4. if version == 'v4.6' else 12.)
            assert expected['option.enable_outside_drivable_area_stop'] is True
        if 'planning_hz' in expected:
            compare(expected, dict(expected, planning_hz=node))
        if 'lanelet2_map_path' in extra:
            return dict(lanelet2_map_path=Path(opts['map_path'])/'lanelet2_map.osm')
        if 'config_file' in extra:
            return dict(config_file=opts['speed_limit_config'])
        return expected
    monkeypatch.setattr(check_planning, 'check_parameters', read)
    check_planning.verify(15., configured_map(cfg), cfg, False, True)
    with pytest.raises(ValueError, match='planning_hz'):
        check_planning.verify(10., configured_map(cfg), cfg, False, True)
    cfg.max_speed_mps = .3
    with pytest.raises(ValueError, match='speed config'):
        check_planning.verify(15., configured_map(cfg), cfg, False, True)
    (folder/'map'/'lanelet2_map.osm').write_text('old map')
    with pytest.raises(ValueError, match='active map'):
        check_planning.verify(15., configured_map(cfg), cfg, False, True)


def test_v46_driver_preview_and_recorder_use_same_local_dds(tmp_path):
    repo = tmp_path/'repo'
    folder = repo/'lab3/track1'
    folder.mkdir(parents=True)
    for name in ('v46.sh', 'car_c_field.sh'):
        (folder/name).write_bytes((ROOT/'lab3/track1'/name).read_bytes())
    (repo/'install').mkdir()
    (repo/'install/setup.bash').touch()
    (repo/'cyclonedds.xml').touch()
    for name in ('launch.sh', 'lab3/record_track1.sh'):
        script = repo/name
        script.write_text('#!/bin/bash\necho "$RMW_IMPLEMENTATION $ROS_DOMAIN_ID $CYCLONEDDS_URI"\n')
        script.chmod(0o755)
    for action, rmw in [('dry-run-dr', 'rmw_fastrtps_cpp'), ('record', '')]:
        env = dict(os.environ, RMW_IMPLEMENTATION=rmw, ROS_DOMAIN_ID='17',
                   CYCLONEDDS_URI='file:///other.xml')
        result = subprocess.check_output(['bash', str(folder/'v46.sh'), action], env=env, text=True)
        assert result.splitlines()[-1] == f'rmw_cyclonedds_cpp 17 file://{repo}/cyclonedds.xml'
