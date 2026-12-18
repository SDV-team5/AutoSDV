"""Select the Car C ZED gyro parameters from the current checkout."""
from pathlib import Path

import yaml

PROFILE = Path(__file__).resolve().parents[2] / 'src/lab/autosdv_lab3/config/localization/imu_car_c.param.yaml'
OFFSETS = tuple('angular_velocity_offset_' + a for a in 'xyz')
NOISE = tuple('angular_velocity_stddev_' + a*2 for a in 'xyz')


def car_c_parameters():
    try:
        params = yaml.safe_load(PROFILE.read_text())['/**']['ros__parameters']
    except (OSError, yaml.YAMLError, KeyError, TypeError) as exc:
        raise ValueError(f'Cannot read Car C IMU profile {PROFILE}: {exc}') from exc
    if (not isinstance(params, dict) or set(params) != set(OFFSETS + NOISE)
            or any(type(v) is not float for v in params.values())
            or any(params[k] != 0. for k in OFFSETS)
            or any(params[k] != .00339 for k in NOISE)):
        raise ValueError(f'Invalid Car C IMU profile {PROFILE}. Expected zero offsets and 0.00339 stddev.')
    return params


def vehicle_options(car):
    # The sensor kit passes this argument to both the corrector and bias estimator.
    if car == 'car_c':
        car_c_parameters()
        return dict(imu_corrector_param_file=str(PROFILE), vehicle_id=car)
    return dict(vehicle_id=car)


def describe(options):
    if 'imu_corrector_param_file' in options:
        return f"Car C ZED | gyro offsets 0/0/0 rad/s | imu_corrector_param_file:={options['imu_corrector_param_file']}"
    return f"IMU profile from individual_params for {options['vehicle_id']}"
