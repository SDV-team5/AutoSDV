"""Per-launch steering calibration trials for the measured Car C configuration."""
import os
from pathlib import Path
import re
import time

import yaml

RATIOS = (132, 150, 160, 165, 175)
SPEED_CAP = .35
# v4.6 baseline only. Stay above the configured 0.25 m/s engage velocity.
UTURN_CAP = .28
PROFILE = Path('config/car_c/autosdv_vehicle/actuator.param.yaml')
BASE = dict(init_steer=400, min_steer=320, max_steer=480, steer_deadband=13)
RATIO = 'tire_angle_to_steer_ratio'


def prepare(source, prefix, ratio):
    """Mirror the last-loaded individual_params file, even under --symlink-install."""
    if ratio not in RATIOS:
        raise ValueError('Unsupported Car C steering trial')
    original = (source / PROFILE).read_text()
    expected = yaml.safe_load(original)
    try:
        params = expected['/**']['ros__parameters']
        if any(params[key] != value for key, value in BASE.items()) or params[RATIO] != 132.:
            raise ValueError('Car C steering calibration differs from the 132 baseline')
    except (TypeError, KeyError) as exc:
        raise ValueError(f'Incomplete Car C steering profile: {source / PROFILE}') from exc
    params[RATIO] = float(ratio)
    # Preserve comments, motor settings and all ROS parameter types.
    updated, count = re.subn(r'(?m)^([ \t]+tire_angle_to_steer_ratio:[ \t]*)132(?:\.0+)?(?=[ \t#]|$)',
                             lambda m: m[1] + str(float(ratio)), original)
    if count != 1 or yaml.safe_load(updated) != expected:
        raise ValueError('Cannot uniquely override the Car C steering ratio')

    share = prefix / 'share'
    dest = share / 'individual_params'
    dest.mkdir(parents=True)
    for part in PROFILE.parts:
        for item in source.iterdir():
            if item.name != part:
                (dest / item.name).symlink_to(item)
        source, dest = source / part, dest / part
        if source.is_dir():
            dest.mkdir()
    dest.write_text(updated)
    marker = share / 'ament_index/resource_index/packages/individual_params'
    marker.parent.mkdir(parents=True)
    marker.touch()
    return dest


def select(prefix, ratio):
    from ament_index_python.packages import get_package_share_directory
    if ratio == 175:
        print('Car C calibration trial 175 | estimated full-lock PWM 325/475. '
              'Check physical travel in both directions before use.', flush=True)
    source = Path(get_package_share_directory('individual_params'))
    profile = prepare(source, prefix, ratio)
    os.environ['AMENT_PREFIX_PATH'] = str(prefix) + os.pathsep + os.environ['AMENT_PREFIX_PATH']
    if Path(get_package_share_directory('individual_params')) / PROFILE != profile:
        raise RuntimeError('Car C steering profile not selected')
    print(f'Car C steering trial | {RATIO}={ratio}.0 | {profile}', flush=True)


def verify(node, stack, ratio):
    """Withhold the speed heartbeat until the live actuator confirms the trial."""
    import rclpy
    from imu_check import ACTUATOR, ParameterTimeout, check_parameters, unique_node
    expected = dict(
        **BASE, vehicle_id='car_c', hardware='real', dry_run=False, use_sim_time=False,
        wheel_base=.319, max_steer_angle=.349, steer_deadband_min_angle=.01,
        tire_angle_to_steer_ratio=float(ratio))
    deadline = time.monotonic() + 90.
    reason = f'waiting for {ACTUATOR}/get_parameters'
    print(f'Car C steering check | {reason} | 90 s budget', flush=True)
    while rclpy.ok() and stack.poll() is None and time.monotonic() < deadline:
        # DDS may advertise the service before discovery of its node name.
        names = [ns.rstrip('/') + '/' + name for name, ns in node.get_node_names_and_namespaces()]
        if ACTUATOR in names and ACTUATOR + '/get_parameters' in dict(node.get_service_names_and_types()):
            try:
                check_parameters(node, ACTUATOR, expected, startup_deadline=deadline)
            except ParameterTimeout as exc:
                reason = str(exc)
                remaining = deadline - time.monotonic()
                if remaining <= 0 or not rclpy.ok() or stack.poll() is not None:
                    break
                print(f'Car C steering retry | {reason} | {remaining:.1f} s left', flush=True)
            else:
                unique_node(node, ACTUATOR)
                if not rclpy.ok() or stack.poll() is not None or time.monotonic() >= deadline:
                    reason = 'verification interrupted or response arrived too late'
                    break
                print(f'Verified Car C steering ratio {ratio}.0 and 0.349 rad limit', flush=True)
                return
        remaining = deadline - time.monotonic()
        if remaining > 0:
            rclpy.spin_once(node, timeout_sec=min(.2, remaining))
    raise RuntimeError(f'Car C steering check failed ({reason}). Check actuator logs in play_log/latest/node/')
