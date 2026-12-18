"""Camera selection and gyro monitoring without camera hardware."""
import math
import os
from pathlib import Path
import subprocess
from types import SimpleNamespace as Msg

import pytest
import yaml

from live_log import Monitor, display
from field_config import serial_number
from ndt_test import arguments
from zed_serial import prepare


@pytest.mark.parametrize('value', ['', '0', '-1', '01', '1e6', 'camera', '2147483648'])
def test_invalid_serial_never_selects_automatic(value):
    with pytest.raises(ValueError):
        serial_number(value)


def test_live_selection_and_replay(monkeypatch):
    monkeypatch.delenv('FIELD_CAR', raising=False)
    monkeypatch.delenv('ZED_SERIAL', raising=False)
    args = ['--map', 'v3.1']
    assert arguments(args).zed_serial == 51152367
    assert arguments(args + ['--car', 'car_b']).zed_serial is None
    monkeypatch.setenv('ZED_SERIAL', '50123456')
    assert arguments(args).zed_serial == 50123456
    assert arguments(args + ['--zed-serial', '50987654']).zed_serial == 50987654
    assert arguments(args + ['--replay']).zed_serial is None
    with pytest.raises(SystemExit):
        arguments(args + ['--replay', '--zed-serial', '50123456'])


def test_private_config_works_with_symlink_install(tmp_path):
    share = tmp_path/'installed'
    (share/'config').mkdir(parents=True)
    (share/'urdf').mkdir()
    config = tmp_path/'source.yaml'
    original = '/**:\n  ros__parameters:\n    general:\n      serial_number: 0 # auto\n      camera_flip: false\n'
    config.write_text(original)
    (share/'config/common_stereo.yaml').symlink_to(config)
    (share/'config/zedxm.yaml').write_text('model')
    for serial in (50123456, 50987654):
        prefix = tmp_path/str(serial)
        prepare(share, prefix, serial)
        private = prefix/'share/zed_wrapper'
        assert (private/'config/common_stereo.yaml').read_text() == original.replace(': 0', f': {serial}')
        assert (private/'config/zedxm.yaml').read_text() == 'model'
        assert (private/'urdf').samefile(share/'urdf')
        assert config.read_text() == original
    config.write_text(original.replace('general:', 'something_else:'))
    with pytest.raises(ValueError):
        prepare(share, tmp_path/'bad', 50123456)


@pytest.mark.parametrize('script, args', [('launch.sh', ['--map', 'v3.1']), ('lab3/mapping.sh', [])])
def test_launchers_select_only_in_child(tmp_path, script, args):
    pytest.importorskip('ament_index_python')
    root = Path(__file__).resolve().parents[2]
    config = tmp_path/'share/zed_wrapper/config/common_stereo.yaml'
    config.parent.mkdir(parents=True)
    marker = tmp_path/'share/ament_index/resource_index/packages/zed_wrapper'
    marker.parent.mkdir(parents=True)
    marker.touch()
    config.write_text('/**:\n  ros__parameters:\n    general:\n      serial_number: 0\n')
    launcher = tmp_path/'play_launch'
    launcher.write_text('#!/bin/bash\necho "${AMENT_PREFIX_PATH%%:*}"\n')
    launcher.chmod(0o755)
    env = dict(os.environ, PATH=f"{tmp_path}:{os.environ['PATH']}", TMPDIR=str(tmp_path),
               AMENT_PREFIX_PATH=f"{tmp_path}:{os.environ.get('AMENT_PREFIX_PATH', '')}",
               ZED_SERIAL='50222222', FIELD_CAR='car_c')
    cmd = [root/script, *args, '--zed-serial']
    result = subprocess.check_output([*cmd, '50123456'], env=env, text=True, cwd=tmp_path)
    child = Path(result.splitlines()[-1]) / config.relative_to(tmp_path)
    assert yaml.safe_load(child.read_text())['/**']['ros__parameters']['general']['serial_number'] == 50123456
    env.pop('ZED_SERIAL')
    result = subprocess.check_output(cmd[:-1], env=env, text=True, cwd=tmp_path)
    child = Path(result.splitlines()[-1]) / config.relative_to(tmp_path)
    assert yaml.safe_load(child.read_text())['/**']['ros__parameters']['general']['serial_number'] == 51152367
    if script == 'launch.sh':
        settings = yaml.safe_load((root/'launch.yaml').read_text())
        settings['zed_serial'] = None
        custom = tmp_path/'auto.yaml'
        custom.write_text(yaml.safe_dump(settings))
        result = subprocess.check_output([*cmd[:-1], '--config', custom], env=env, text=True, cwd=tmp_path)
        assert result.splitlines()[-1] == str(tmp_path)
    assert 'serial_number: 0' in config.read_text()
    with pytest.raises(subprocess.CalledProcessError):
        subprocess.check_output([*cmd, '0'], env=env, cwd=tmp_path)


def test_opened_serial_and_fresh_imu_samples():
    events = []
    monitor = Monitor(events.append, expected_zed=50123456)
    assert 'unverified' in display(monitor.sample(0.))
    for t, sn in [(1, 50987654), (2, 50123456), (3, 50123456)]:
        header = Msg(stamp=Msg(sec=t, nanosec=0), frame_id='base_link')
        diag = Msg(name='zedxm', level=0, hardware_id=f"Stereolabs ZED X Mini - 'zedxm' - S/N: {sn}")
        monitor.receive('diagnostics', Msg(header=header, status=[diag]), t)
        if t == 1:
            assert 'MISMATCH' in display(monitor.sample(t))
        for key, z in [('zed_imu', t), ('corrected_imu', -t)]:
            imu = Msg(header=header, angular_velocity=Msg(z=math.radians(z)), angular_velocity_covariance=[0],
                      linear_acceleration=Msg(x=0., y=0., z=9.81), linear_acceleration_covariance=[0])
            monitor.receive(key, imu, t)
    row = monitor.sample(3.)
    assert row['zed_match'] and row['zed_serial'] == 50123456
    assert row['corrected_accel_z_mps2'] == 9.81
    assert row['zed_imu_mean_z_dps'] == pytest.approx(2.5)
    assert row['corrected_imu_mean_z_dps'] == pytest.approx(-2.5)
    assert monitor.sample(4.)['corrected_imu_mean_z_dps'] is None
    assert monitor.sample(7.)['zed_match'] is None
    assert monitor.sample(0.)['zed_expected'] == 50123456
    assert [e['serial'] for e in events if e['event'] == 'zed_camera'] == [50987654, 50123456]
