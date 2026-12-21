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


@pytest.mark.parametrize('version,mode,ratio', [
    ('v3.4', 'baseline', 150), ('v3.4', 'adaptive', 150), ('v3.4', 'turn_dr', 150),
    ('v3.4', 'turn_drl', 150), ('v4.5', 'baseline', 175), ('v4.5', 'turn_dr', 175),
    ('v4.6', 'baseline', 150), ('v4.6', 'baseline', 175), ('v4.6', 'plane', 175), ('v4.6', 'turn_dr', 175)])
def test_trial_launch(tmp_path, monkeypatch, version, mode, ratio):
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
    args = ['launch.sh', '--map', version, '--steer-ratio', str(ratio), '--dry-run']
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
    slow = version == 'v4.6' and mode in ('baseline', 'plane')
    assert settings.get('slow_uturn', False) is slow
    if slow:
        from stage_course import Course
        from rviz_speed import FieldLimits
        suffix += '/uturn-0.28'
        source_course = Course(Path(settings['source_map']))
        private = Course(work/'map')
        governor = FieldLimits(source_course, settings)
        for lane, s in source_course.seam.items():
            inside = source_course.gates[2] <= s < source_course.gates[3]
            if inside:
                assert private.limit(s+.01) == pytest.approx(.28)
            expected = .28 if inside else min(.35, source_course.limit(s+.01))
            assert governor.step(0., s+.01, 0., False) == pytest.approx(expected)
        assert source_course.limit(source_course.gates[2]) > .28
        assert governor.step(1., source_course.seam[2521], .35, True) == pytest.approx(.28)
        governor.slow = .20
        assert governor.step(2., source_course.seam[2521], .25, True) == .20
    assert settings['track1_stage_key'].endswith(f'/steer-{ratio}'+suffix+'/rviz')
    assert settings['steering_trial_ratio'] == ratio
    assert f'{ratio}.0' in (Path(lookup('individual_params'))/trial.PROFILE).read_text()
    assert '132.0' in (source/trial.PROFILE).read_text()


def test_readback_rejects_wrong_live_ratio(monkeypatch):
    node = SimpleNamespace(get_service_names_and_types=lambda: [(imu_check.ACTUATOR+'/get_parameters', [])],
                           get_node_names_and_namespaces=lambda: [('actuator_node', '/autosdv')])
    stack = SimpleNamespace(poll=lambda: None)
    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(ok=lambda: True))

    def check(node, name, expected, *, startup_deadline):
        assert name == imu_check.ACTUATOR
        imu_check.compare(expected, dict(expected, tire_angle_to_steer_ratio=150.))

    monkeypatch.setattr(imu_check, 'check_parameters', check)
    trial.verify(node, stack, 150)
    with pytest.raises(ValueError, match=trial.RATIO):
        trial.verify(node, stack, 160)


@pytest.fixture
def startup(monkeypatch):
    """Run the actual read/compare path with simulated ROS service delays."""
    state = SimpleNamespace(now=0., attempts=0, destroyed=0, delay=0., available=True,
                            ratio=150., nodes=[('actuator_node', '/autosdv')], exit_code=None)
    clock = SimpleNamespace(monotonic=lambda: state.now)
    monkeypatch.setattr(trial, 'time', clock)
    monkeypatch.setattr(imu_check, 'time', clock)

    def spin(node, timeout_sec):
        state.now += timeout_sec

    def spin_request(node, future, timeout_sec):
        delay = state.delay if state.attempts == 1 else state.next_delay
        state.now += min(delay, timeout_sec)
        future.done = lambda: delay <= timeout_sec

    def wait(timeout_sec):
        state.attempts += 1
        if state.attempts == 1 and not state.available:
            state.now += timeout_sec
            return False
        return True

    def request(req):
        actual = dict(**trial.BASE, vehicle_id='car_c', hardware='real', dry_run=False,
                      use_sim_time=False, wheel_base=.319, max_steer_angle=.349,
                      steer_deadband_min_angle=.01, tire_angle_to_steer_ratio=state.ratio)
        assert set(req.names) == set(actual)
        return SimpleNamespace(result=lambda: SimpleNamespace(values=[actual[n] for n in req.names]))

    def destroy(client):
        state.destroyed += 1

    state.next_delay = 0.
    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(
        ok=lambda: True, spin_once=spin, spin_until_future_complete=spin_request))
    monkeypatch.setitem(sys.modules, 'rclpy.parameter', SimpleNamespace(parameter_value_to_python=lambda v: v))
    monkeypatch.setitem(sys.modules, 'rcl_interfaces.srv', SimpleNamespace(
        GetParameters=SimpleNamespace(Request=SimpleNamespace)))
    state.node = SimpleNamespace(
        get_service_names_and_types=lambda: [(imu_check.ACTUATOR+'/get_parameters', [])],
        get_node_names_and_namespaces=lambda: state.nodes,
        create_client=lambda *_: SimpleNamespace(wait_for_service=wait, call_async=request),
        destroy_client=destroy)
    state.stack = SimpleNamespace(poll=lambda: state.exit_code)
    return state


@pytest.mark.parametrize('available,delay,attempts', [(True, 6., 1), (True, 12., 2), (False, 0., 2)])
def test_startup_recovers(startup, available, delay, attempts):
    startup.available, startup.delay = available, delay
    trial.verify(startup.node, startup.stack, 150)
    assert startup.destroyed == startup.attempts == attempts


def test_startup_unresponsive_keeps_deadline(startup):
    startup.delay = startup.next_delay = 100.
    with pytest.raises(RuntimeError, match='No parameter response'):
        trial.verify(startup.node, startup.stack, 150)
    assert startup.now == pytest.approx(90.)
    assert startup.destroyed == startup.attempts > 1


def test_startup_wrong_ratio_after_timeout_is_fatal(startup):
    startup.delay, startup.ratio = 12., 132.
    with pytest.raises(ValueError, match=trial.RATIO):
        trial.verify(startup.node, startup.stack, 150)
    assert startup.attempts == startup.destroyed == 2


def test_startup_duplicate_is_fatal(startup):
    startup.nodes *= 2
    with pytest.raises(ValueError, match='Expected one'):
        trial.verify(startup.node, startup.stack, 150)
    assert startup.attempts == startup.destroyed == 1


def test_startup_aborts_on_stack_exit(startup):
    startup.stack.poll = lambda: 1 if startup.now > 0 else None
    startup.delay = 12.
    with pytest.raises(RuntimeError, match='steering check failed'):
        trial.verify(startup.node, startup.stack, 150)
    assert startup.attempts == startup.destroyed == 1
