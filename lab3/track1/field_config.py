"""Shared, validated Track 1 field configuration. No ROS dependencies."""
import argparse
import math
import os
from pathlib import Path
import re

import yaml

from map_dir import map_directory
import steering_trial

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = ROOT / 'launch.yaml'
V46 = ROOT / 'lab3/maps/track1-v4.6'
CARS = ('car_b', 'car_c')
POSE_SOURCES = ('ndt', 'cuda_ndt')


def serial_number(value):
    if not re.fullmatch(r'[1-9][0-9]{0,9}', value) or int(value) > 2147483647:
        raise ValueError('ZED serial must be a positive decimal number. Use null in the config for automatic selection.')
    return int(value)


class _Loader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        data = super().construct_mapping(node, deep)
        if len(node.value) != len(data):
            raise ValueError('duplicate setting in launch config')
        return data


def load_config(path=DEFAULT_CONFIG):
    path = path.expanduser().resolve()
    try:
        data = yaml.load(path.read_text(), Loader=_Loader)
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f'cannot read {path}: {exc}') from exc
    ranges = {'course_speed_mps': (0., 1.), 'max_speed_mps': (0., 3.), 'target_average_mps': (1., 3.),
              'obstacle_stop_margin_m': (.50, 2.)}
    if isinstance(data, dict):
        data.setdefault('planning_hz', 10)  # keep existing launch files usable
        data.setdefault('v46_steer_ratio', 132)
        data.setdefault('v46_localization_mode', 'baseline')
    keys = {'v46_steer_ratio', 'v46_localization_mode', 'car', 'pose_source', 'map', 'follow_line', 'staged', 'from_stage', 'through', 'zed_serial',
            'planning_hz', *ranges}
    if not isinstance(data, dict) or set(data) != keys:
        diff = keys.symmetric_difference(data) if isinstance(data, dict) else keys
        raise ValueError(f'{path}: missing or unknown settings {sorted(map(str, diff))}')
    if data['car'] not in CARS:
        raise ValueError('car must be car_b or car_c')
    if data['pose_source'] not in POSE_SOURCES:
        raise ValueError('pose_source must be ndt or cuda_ndt')
    if type(data['v46_steer_ratio']) is not int or data['v46_steer_ratio'] not in steering_trial.RATIOS:
        raise ValueError(f'v46_steer_ratio must be one of {steering_trial.RATIOS}')
    if data['v46_localization_mode'] not in ('baseline', 'plane', 'turn_dr'):
        raise ValueError('v46_localization_mode must be baseline, plane or turn_dr')
    if data['planning_hz'] not in (10, 15):
        raise ValueError('planning_hz must be 10 or 15')
    if not isinstance(data['map'], str) or not data['map'].strip():
        raise ValueError('map must be a name or folder')
    for flag in ('follow_line', 'staged'):
        if type(data[flag]) is not bool:
            raise ValueError(f'{flag} must be true or false')
    if (any(type(data[k]) is not int for k in ('from_stage', 'through'))
            or not 1 <= data['from_stage'] <= data['through'] <= 4):
        raise ValueError('expected 1 <= from_stage <= through <= 4')
    for name, (low, high) in ranges.items():
        v = data[name]
        if type(v) not in (int, float) or not low <= v <= high or v == 0 or not math.isfinite(v):
            raise ValueError(f'invalid {name}, see ranges in launch.yaml')
        data[name] = float(v)
    serials = data['zed_serial']
    if isinstance(serials, dict):
        if set(serials) != set(CARS):
            raise ValueError('zed_serial needs an entry for each of car_b and car_c')
        data['zed_serial'] = {k: serial_number(str(v)) if v is not None else None for k, v in serials.items()}
    elif serials is not None:
        data['zed_serial'] = serial_number(str(serials))
    return argparse.Namespace(**data, folder=path.parent)


def configured_map(cfg):
    return map_directory(cfg.map, base=cfg.folder)


def select_car(cfg, override):
    car = override or cfg.car
    if os.environ.get('FIELD_CAR', car) != car:
        raise ValueError(f'FIELD_CAR disagrees with {car}. Unset FIELD_CAR and select the chassis explicitly.')
    return car


def select_serial(cfg, override, car=None):
    default = cfg.zed_serial
    if isinstance(default, dict):
        default = default.get(car or cfg.car)
    value = override if override is not None else os.environ.get('ZED_SERIAL', default)
    return serial_number(str(value)) if value is not None else None


def driving_profile(cfg, car, folder, rviz_speed, follow, ratio=None, mode=None):
    v46 = car == 'car_c' and folder.resolve() == V46
    if v46 and rviz_speed and follow:
        ratio = cfg.v46_steer_ratio if ratio is None else ratio
        mode = mode or cfg.v46_localization_mode
    mode = 'turn_dr' if mode == 'turn_drl' else mode or 'baseline'
    trial = mode != 'baseline' or ratio is not None
    ceiling = min(cfg.max_speed_mps, steering_trial.SPEED_CAP) if trial else cfg.max_speed_mps
    slow_uturn = v46 and trial and follow and mode in ('baseline', 'plane')
    suffix = f'/steer-{ratio}' if ratio is not None else ''
    if mode != 'baseline':
        suffix += f'/{mode}'
    if slow_uturn:
        suffix += f'/uturn-{steering_trial.UTURN_CAP:g}'
    return argparse.Namespace(ratio=ratio, mode=mode, ceiling=ceiling, slow_uturn=slow_uturn,
                              trial=trial, suffix=suffix)


def configure_v46_dds(folder):
    if folder.resolve() == V46:
        uri = ROOT / 'cyclonedds.xml'
        if not uri.is_file():
            raise ValueError(f'Missing {uri}')
        os.environ.update(RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', CYCLONEDDS_URI=uri.as_uri())
