"""Regression tests for the Jetson CUDA NDT process and ROS readback."""
from pathlib import Path

import pytest

from ndt_readback import NODE, report

PROFILE = Path(__file__).resolve().parents[2] / 'src/lab/autosdv_lab3/config/ndt_indoor_builtin.param.yaml'


@pytest.fixture
def proc(tmp_path):
    pid = tmp_path / '5676'
    base = Path('play_log/2026-12-20_14-28-17/node/ndt_scan_matcher/params_files')
    files = pid / 'cwd' / base
    files.mkdir(parents=True)
    (pid / 'comm').write_text('cuda_ndt_matcher'[:15] + '\n')
    cmd = ['/install/cuda_ndt_matcher/lib/cuda_ndt_matcher/cuda_ndt_matcher', '--ros-args',
           '-r', '__node:=ndt_scan_matcher', '-r', '__ns:=/localization/pose_estimator']
    for name, text in [('ordered-0-inline.yaml', '/**:\n  ros__parameters:\n    front_overhang: 0.043'),
                       ('ordered-1-file.yaml', PROFILE.read_text()),
                       ('ordered-2-inline.yaml', '/**:\n  ros__parameters:\n    divergence.nvtl_median_gate: 0.0')]:
        (files / name).write_text(text)
        cmd.extend(['--params-file', str(base / name)])
    (pid / 'cmdline').write_bytes(('\0'.join(cmd)+'\0').encode())
    return tmp_path, files


def test_only_live_value_can_be_verified(proc):
    root, files = proc
    assert 'VERIFIED' in report(2.5, root)
    assert 'LAUNCH INPUT 2.5 m' in report(None, root)
    for bad in (3., 10., '2.5', False):
        with pytest.raises(ValueError):
            report(bad, root)


@pytest.mark.parametrize('scope,other', [('/**', '3.0'), (NODE, '10.0'), ('/wrong', '2.5')])
def test_conflicting_or_ambiguous_override(proc, scope, other):
    root, files = proc
    (files / 'ordered-2-inline.yaml').write_text(f'{scope}:\n  ros__parameters:\n    sensor_points.required_distance: {other}')
    with pytest.raises(ValueError):
        report(None, root)


def test_no_launch_proof(proc):
    root, files = proc
    (files / 'ordered-1-file.yaml').write_text('/**:\n  ros__parameters: {}\n# required_distance: 2.5')
    with pytest.raises(ValueError, match='No sensor_points'):
        report(None, root)
    (root / '5676/cmdline').unlink()
    with pytest.raises(ValueError, match='found 0'):
        report(None, root)


def test_no_wrong_or_duplicate_pid(proc):
    root, files = proc
    (root / '5677').symlink_to(root/'5676')
    with pytest.raises(ValueError, match='found 2'):
        report(None, root)
    (root/'5677').unlink()
    with (root/'5676/cmdline').open('ab') as f:
        f.write(b'-p\0sensor_points.required_distance:=10.0\0')
    with pytest.raises(ValueError, match='overrides'):
        report(None, root)


@pytest.mark.parametrize('arg', [b'-p\0use_sim_time:=False', b'--param\0use_sim_time:=false',
                                 b'--param=use_sim_time:=false'])
def test_manual_wall_clock_still_requires_distance_file(proc, arg):
    root, files = proc
    cmd = root / '5676/cmdline'
    cmd.write_bytes(cmd.read_bytes().replace(b'--ros-args\0', b'--ros-args\0'+arg+b'\0'))
    assert 'LAUNCH INPUT 2.5 m' in report(None, root)
    (files / 'ordered-1-file.yaml').write_text('/**:\n  ros__parameters: {}')
    with pytest.raises(ValueError, match='No sensor_points'):
        report(None, root)


def test_manual_jetson_car_c_launch(proc, tmp_path):
    root, files = proc
    cmd = root / '5676/cmdline'
    geometry = ('wheel_radius:=0.052 wheel_width:=0.049 wheel_base:=0.319 wheel_tread:=0.263 '
                'front_overhang:=0.043 rear_overhang:=0.059 left_overhang:=0.035 right_overhang:=0.035 '
                'vehicle_height:=0.262 max_steer_angle:=0.349').split()
    args = cmd.read_bytes().decode().split('--params-file')[0].rstrip('\0').split('\0')
    for entry in (['use_sim_time:=False'] + geometry + ['use_sim_time:=False']) * 2:
        args.extend(['-p', entry])
    extra = tmp_path/'launch_params_gg0bf8fl'
    extra.write_text('/**:\n  ros__parameters:\n    divergence.nvtl_median_gate: 0.0')
    args.extend(['--params-file', str(PROFILE), '--params-file', str(extra)])
    cmd.write_bytes(('\0'.join(args)+'\0').encode())
    assert 'LAUNCH INPUT 2.5 m' in report(None, root)
    extra.write_text('/**:\n  ros__parameters:\n    sensor_points.required_distance: 3.0')
    with pytest.raises(ValueError, match='expected 2.5'):
        report(None, root)


@pytest.mark.parametrize('arg', [b'-p', b'-p\0use_sim_time:=True', b'--param=other:=false',
                                 b'-p\0wheel_base:=0.320', b'-p\0max_steer_angle:=0.4',
                                 b'--param\0ndt_scan_matcher:sensor_points.required_distance:=3.0',
                                 b'--param=sensor_points.required_distance:=2.5'])
def test_wall_clock_cannot_mask_extra_parameters(proc, arg):
    root, _ = proc
    with (root / '5676/cmdline').open('ab') as f:
        f.write(b'-p\0use_sim_time:=false\0'+arg+b'\0')
    with pytest.raises(ValueError, match='overrides'):
        report(None, root)


def test_observer_inherits_only_discovery(proc):
    from ndt_readback import observer_settings
    root, _ = proc
    env = root / '5676/environ'
    env.write_bytes(b'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\0CYCLONEDDS_URI=file:///path with space/x.xml\0'
                    b'ROS_DOMAIN_ID=25\0PATH=ignore\0OTHER_KEY=ignore\0')
    rows = observer_settings(root)
    assert 'ROS_DOMAIN_ID=25' in rows
    assert 'CYCLONEDDS_URI=file:///path with space/x.xml' in rows
    assert 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' in rows
    assert 'ROS_LOCALHOST_ONLY' in rows
    assert not any('ignore' in row for row in rows)
    env.write_bytes(b'ROS_DOMAIN_ID=1\nPATH=bad\0')
    with pytest.raises(ValueError, match='Multiline'):
        observer_settings(root)


def test_exact_ndt_publisher():
    from types import SimpleNamespace
    from ndt_readback import publisher_id
    pub = SimpleNamespace(node_namespace='/localization/pose_estimator',
                          node_name='ndt_scan_matcher', endpoint_gid=[1, 2])
    assert publisher_id([pub]) == bytes([1, 2])
    with pytest.raises(ValueError, match='0 publishers'):
        publisher_id([])
    with pytest.raises(ValueError, match='2 publishers'):
        publisher_id([pub, pub])
    pub.node_name = 'other'
    with pytest.raises(ValueError, match='Unexpected publisher .*/other'):
        publisher_id([pub])


def test_v46_requires_fine_grid_score_and_laplace(proc):
    from ndt_candidate import write_v46
    from ndt_readback import V46
    root, files = proc
    with pytest.raises(ValueError, match='ndt.resolution'):
        report(None, root, V46)
    ndt, _, _ = write_v46(files)
    (files/'ordered-1-file.yaml').write_bytes(ndt.read_bytes())
    assert 'LAUNCH INPUT' in report({'ndt.resolution': None}, root, V46)
    assert 'VERIFIED' in report(V46, root, V46)
    with pytest.raises(ValueError, match='ndt.resolution'):
        report({'ndt.resolution': 2.}, root, V46)
    (files/'ordered-2-inline.yaml').write_text('/**:\n  ros__parameters:\n    ndt.resolution: 2.0')
    with pytest.raises(ValueError, match='ndt.resolution'):
        report(None, root, V46)
