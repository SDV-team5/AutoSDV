"""Exercise the real speed-file generator with local ROS discovery stand-ins."""
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

import field_launch
import imu_check
import steering_trial as trial
from field_config import ROOT


def install(tmp_path):
    share = tmp_path/'install/share/individual_params'
    target = share/trial.PROFILE
    target.parent.mkdir(parents=True)
    original = tmp_path/'installed.yaml'
    original.write_text(yaml.safe_dump({'/**': {'ros__parameters': dict(
        **trial.BASE, tire_angle_to_steer_ratio=132., init_pwm=385, brake_pwm=375)}}))
    target.symlink_to(original)
    (target.parent/'speed_controller.param.yaml').write_text('speed')
    (share/'config/car_b').mkdir()
    return share


@pytest.mark.parametrize('ratio', trial.RATIOS)
def test_private_profile(tmp_path, ratio):
    source = install(tmp_path)
    old = (source/trial.PROFILE).read_text()
    prefix = tmp_path/'trial'
    dest = trial.prepare(source, prefix, ratio)
    assert dest.read_text() == old.replace('132.0', str(float(ratio)))
    assert not dest.is_symlink() and (source/trial.PROFILE).read_text() == old
    assert dest.with_name('speed_controller.param.yaml').read_text() == 'speed'
    assert (prefix/'share/individual_params/config/car_b').samefile(source/'config/car_b')
    assert (prefix/'share/ament_index/resource_index/packages/individual_params').is_file()


@pytest.mark.parametrize('before,after', [('132.0', '-132.0'), ('400', '401'), ('13\n', '0\n')])
def test_refuse_unexpected_calibration(tmp_path, before, after):
    source = install(tmp_path)
    path = source/trial.PROFILE
    path.write_text(path.read_text().replace(before, after))
    with pytest.raises(ValueError):
        trial.prepare(source, tmp_path/'trial', 150)


@pytest.mark.parametrize('mode', ['baseline', 'adaptive', 'turn_dr', 'turn_drl'])
def test_trial_launch(tmp_path, monkeypatch, mode):
    source = install(tmp_path)
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path/'install'))
    for key in ('FIELD_CAR', 'FIELD_CONFIG', 'FIELD_SPEED_CONFIG', 'FIELD_POSE_SOURCE', 'ZED_SERIAL'):
        monkeypatch.setenv(key, '')
        monkeypatch.delenv(key)

    def lookup(name):
        if name == 'autosdv_launch':
            return str(ROOT/'src/launcher/autosdv_launch')
        for prefix in os.environ['AMENT_PREFIX_PATH'].split(os.pathsep):
            path = Path(prefix)/'share'/name
            if path.exists():
                return str(path)
        assert name == 'tier4_localization_launch'
        return str(ROOT/'src/localization'/name)

    monkeypatch.setitem(sys.modules, 'ament_index_python.packages',
                        SimpleNamespace(get_package_share_directory=lookup))
    work = tmp_path/'work'
    work.mkdir()
    monkeypatch.setattr(field_launch.tempfile, 'mkdtemp', lambda **kw: str(work))
    real = field_launch.subprocess.run

    def run(cmd, **kw):
        if Path(cmd[1]).name != 'planning_params.py':
            return real(cmd, **kw)

    monkeypatch.setattr(field_launch.subprocess, 'run', run)
    args = ['launch.sh', '--map', 'v3.4', '--steer-ratio', '150', '--dry-run']
    if mode != 'baseline':
        args += ['--localization-mode', mode]
    for extra in (['--car', 'car_b'], ['--staged'], ['--steer-ratio', '200']):
        monkeypatch.setattr(sys, 'argv', args + extra)
        with pytest.raises(SystemExit) as exc:
            field_launch.main()
        assert exc.value.code == 2
    monkeypatch.setattr(sys, 'argv', args + ['--car', 'car_c', '--no-staged', '--follow-line'])
    field_launch.main()
    settings = yaml.safe_load((work/'track1_stages.yaml').read_text())
    assert settings['max_speed_mps'] == settings['course_speed_mps'] == .35
    assert settings['max_speed_kmh'] == pytest.approx(1.26)
    canonical = 'turn_dr' if mode == 'turn_drl' else mode
    assert settings.get('localization_mode', 'baseline') == canonical
    suffix = '' if mode == 'baseline' else '/'+canonical
    assert settings['track1_stage_key'].endswith('/steer-150'+suffix+'/rviz')
    assert settings['steering_trial_ratio'] == 150
    assert '150.0' in (Path(lookup('individual_params'))/trial.PROFILE).read_text()
    assert '132.0' in (source/trial.PROFILE).read_text()


def test_readback_rejects_wrong_live_ratio(monkeypatch):
    node = SimpleNamespace(get_service_names_and_types=lambda: [(imu_check.ACTUATOR+'/get_parameters', [])],
                           get_node_names_and_namespaces=lambda: [('actuator_node', '/autosdv')])
    stack = SimpleNamespace(poll=lambda: None)
    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(ok=lambda: True))

    def check(node, name, expected):
        assert name == imu_check.ACTUATOR
        imu_check.compare(expected, dict(expected, tire_angle_to_steer_ratio=150.))

    monkeypatch.setattr(imu_check, 'check_parameters', check)
    trial.verify(node, stack, 150)
    with pytest.raises(ValueError, match=trial.RATIO):
        trial.verify(node, stack, 160)
