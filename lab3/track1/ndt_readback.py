"""Read-only NDT check for the field monitor. Never sets ROS parameters."""
from pathlib import Path
import os
import sys
import time

import yaml

from imu_check import check_parameters, compare, full_name, unique_node

NODE = '/localization/pose_estimator/ndt_scan_matcher'
TOPIC = '/localization/pose_estimator/pose_with_covariance'
KEY = 'sensor_points.required_distance'
EXPECTED = 2.5
V46 = {KEY: EXPECTED, 'ndt.resolution': 1.0,
       'score_estimation.converged_param_nearest_voxel_transformation_likelihood': 1.3,
       'covariance.covariance_estimation.covariance_estimation_type': 1}
# In manual mode ros2 launch repeats these Car C settings when it includes
# another launch description. play_launch normally writes them into YAML.
FIELD_ARGS = frozenset((
    'use_sim_time:=false', 'use_sim_time:=False',
    'wheel_radius:=0.052', 'wheel_width:=0.049', 'wheel_base:=0.319', 'wheel_tread:=0.263',
    'front_overhang:=0.043', 'rear_overhang:=0.059', 'left_overhang:=0.035',
    'right_overhang:=0.035', 'vehicle_height:=0.262', 'max_steer_angle:=0.349',
))
DISCOVERY = ('RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY',
             'CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE',
             'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER',
             'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS')


def matcher(proc):
    """Use the running CUDA node's exact arguments, never play_log/latest."""
    found = []
    for pid in proc.glob('[0-9]*'):
        try:
            if pid.stat().st_uid != os.getuid():
                continue
            if (pid / 'comm').read_text().strip() not in ('cuda_ndt_matche', 'cuda_ndt_matcher'):
                continue
            args = os.fsdecode((pid / 'cmdline').read_bytes()).rstrip('\0').split('\0')
        except (OSError, UnicodeError):
            continue
        if (args[0].endswith('/cuda_ndt_matcher/lib/cuda_ndt_matcher/cuda_ndt_matcher')
                and '__node:=ndt_scan_matcher' in args
                and '__ns:=/localization/pose_estimator' in args):
            found.append((pid, args))
    if len(found) != 1:
        raise ValueError(f'Expected one local CUDA NDT process for {NODE}, found {len(found)}')
    return found[0]


def observer_settings(proc):
    """Emit only discovery variables for the monitor, never shell code."""
    pid, args = matcher(proc)
    env = {}
    for entry in (pid / 'environ').read_bytes().split(b'\0'):
        key, sep, value = entry.partition(b'=')
        if sep and os.fsdecode(key) in DISCOVERY:
            if b'\n' in value or b'\r' in value:
                raise ValueError(f'Multiline {os.fsdecode(key)} not supported')
            env[os.fsdecode(key)] = os.fsdecode(value)
    if matcher(proc) != (pid, args):
        raise ValueError('CUDA NDT restarted during environment check')
    print(f'CUDA NDT PID {pid.name} | RMW {env.get("RMW_IMPLEMENTATION", "default")} | '
          f'domain {env.get("ROS_DOMAIN_ID", "0")} | localhost {env.get("ROS_LOCALHOST_ONLY", "default")}',
          file=sys.stderr)
    return [key + '=' + env[key] if key in env else key for key in DISCOVERY]


def publisher_id(pubs):
    names = [full_name(pub.node_namespace, pub.node_name) for pub in pubs]
    if not names:
        raise ValueError(f'0 publishers on {TOPIC}. Check NDT process and ROS discovery settings.')
    if len(names) != 1:
        raise ValueError(f'{len(names)} publishers on {TOPIC}: {names}')
    if names[0] != NODE:
        raise ValueError(f'Unexpected publisher {names[0]} on {TOPIC}, expected {NODE}')
    return bytes(pubs[0].endpoint_gid)


def parameter_items(mapping, prefix=''):
    """ROS accepts both dotted and nested keys. Check every occurrence."""
    for name, value in mapping.items():
        key = prefix + name
        if isinstance(value, dict):
            yield from parameter_items(value, key + '.')
        else:
            yield key, value


def launch_input(proc, expected=None):
    expected = expected or {KEY: EXPECTED}
    pid, args = matcher(proc)
    found = set()
    for i, arg in enumerate(args):
        if arg in ('-p', '--param') or arg.startswith('--param='):
            if arg.startswith('--param='):
                assignment = arg.partition('=')[2]
            else:
                assignment = args[i+1] if i+1 < len(args) else ''
            if assignment not in FIELD_ARGS:
                key = assignment.partition(':=')[0] or '<missing>'
                raise ValueError(f'Unexpected CUDA NDT parameter overrides ({key}). Check PID {pid.name}.')
            continue
        if arg != '--params-file':
            continue
        if i + 1 == len(args):
            raise ValueError('Missing NDT parameter file path')
        path = pid / 'cwd' / args[i+1]
        data = yaml.safe_load(path.read_text())
        if not isinstance(data, dict):
            raise ValueError(f'Invalid ROS parameter file {path}')
        for scope, block in data.items():
            if not isinstance(block, dict) or 'ros__parameters' not in block:
                raise ValueError(f'Unexpected ROS scope in {path}')
            params = block['ros__parameters'] or {}
            for key, value in parameter_items(params):
                if key not in expected:
                    continue
                if scope not in ('/**', NODE):
                    raise ValueError(f'Cannot confirm NDT scope {scope} in {path}')
                print(f'CUDA NDT PID {pid.name} | {path} | {key}={value!r}', flush=True)
                compare({key: expected[key]}, {key: value})
                found.add(key)
    for key in expected:
        if key not in found:
            raise ValueError(f'No {key} in PID {pid.name} launch files')
    if matcher(proc) != (pid, args):
        raise ValueError('CUDA NDT restarted during the check')


def report(value, proc=Path('/proc'), expected=None):
    expected = expected or {KEY: EXPECTED}
    values = value if isinstance(value, dict) else {KEY: value}
    available = {key: default for key, default in expected.items() if values.get(key) is not None}
    compare(available, values)
    if len(available) == len(expected):
        return f'NDT VERIFIED {EXPECTED} m (ROS parameters) {expected}'
    # Some rclrs matchers drop parameter handles after reading startup values.
    launch_input(proc, expected)
    return f'NDT LAUNCH INPUT {EXPECTED} m | runtime readback incomplete. {expected}'


def main():
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node('v45_readback')
    try:
        deadline = time.monotonic() + 12.
        while True:
            rclpy.spin_once(node, timeout_sec=.2)
            pubs = node.get_publishers_info_by_topic(TOPIC)
            if pubs or time.monotonic() >= deadline:
                break
        print(f'ROS graph | {len(node.get_node_names())} nodes | {len(pubs)} publishers on {TOPIC}', flush=True)
        before = publisher_id(pubs)
        expected = V46 if sys.argv[1:] == ['v4.6'] else {KEY: EXPECTED}
        values = check_parameters(node, NODE, {}, extra=tuple(expected), startup_deadline=time.monotonic()+20.)
        result = report(values, expected=expected)
        unique_node(node, NODE)
        after = node.get_publishers_info_by_topic(TOPIC)
        if publisher_id(after) != before:
            raise ValueError('NDT publisher changed during check')
        print(result, flush=True)
    except (ValueError, RuntimeError, OSError, yaml.YAMLError, TypeError, AttributeError) as exc:
        raise SystemExit(f'NDT check failed. Keep STOP. {exc}') from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    if sys.argv[1:] == ['--observer-env']:
        try:
            print(*observer_settings(Path('/proc')), sep='\n')
        except (ValueError, OSError) as exc:
            raise SystemExit(f'NDT discovery failed. Keep STOP. {exc}') from exc
    else:
        main()
