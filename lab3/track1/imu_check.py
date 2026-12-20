"""Read the active Car C gyro settings and screen the stationary ZED streams."""
import argparse
import math
from pathlib import Path
import time

import yaml

from map_dir import map_directory
from field_config import DEFAULT_CONFIG, load_config, select_serial
from ndt_entry import pose_xy_yaw, wrap
from imu_profile import car_c_parameters

RAW = '/sensing/camera/zedxm/imu/data'
OUTPUT = '/sensing/imu/imu_data'
ACTUATOR = '/autosdv/actuator_node'


def full_name(namespace, name):
    return namespace.rstrip('/') + '/' + name


def unique_node(node, name):
    names = [full_name(ns, n) for n, ns in node.get_node_names_and_namespaces()]
    if not name.startswith('/') or names.count(name) != 1:
        raise ValueError(f'Expected one fully discovered node named {name}')


def corrector(node):
    publishers = node.get_publishers_info_by_topic(OUTPUT)
    if len(publishers) != 1 or node.count_publishers(RAW) != 1:
        raise ValueError('Expected exactly one ZED IMU publisher and one corrected IMU publisher')
    info = publishers[0]
    name = full_name(info.node_namespace, info.node_name)
    unique_node(node, name)
    if not any(full_name(s.node_namespace, s.node_name) == name
               for s in node.get_subscriptions_info_by_topic(RAW)):
        raise ValueError(f'{name} is not connected to {RAW}')
    return name, tuple(info.endpoint_gid)


def compare(expected, actual):
    for key, value in expected.items():
        if type(actual.get(key)) is not type(value) or actual[key] != value:
            raise ValueError(f'{key} is {actual.get(key)!r}, expected {value!r}')


def check_steering(car, ratio):
    # The pinned B and C chassis profiles have opposite servo directions.
    if car == 'car_c' and (not isinstance(ratio, float) or not math.isfinite(ratio) or ratio <= 0):
        raise ValueError('Car C requires a positive tire_angle_to_steer_ratio')


class ParameterTimeout(RuntimeError):
    """The live parameter service was unreachable or did not reply in time."""


def check_parameters(node, name, expected, extra=(), *, startup_deadline=None):
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python

    def budget(seconds):
        if startup_deadline is None:
            return seconds
        remaining = startup_deadline - time.monotonic()
        if remaining <= 0:
            raise ParameterTimeout(f'{name} parameter read deadline expired')
        return min(seconds, remaining)

    client = node.create_client(GetParameters, name + '/get_parameters')
    try:
        if not client.wait_for_service(timeout_sec=budget(5.)):
            raise ParameterTimeout(f'{name} parameter service unavailable')
        unique_node(node, name)
        names = [*expected, *extra]
        future = client.call_async(GetParameters.Request(names=names))
        timeout = budget(10. if startup_deadline is not None else 3.)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise ParameterTimeout(f'No parameter response from {name} within {timeout:g} s')
        if future.result() is None:
            raise RuntimeError(f'Empty parameter response from {name}')
        values = list(map(parameter_value_to_python, future.result().values))
        actual = dict(zip(names, values, strict=True))
        print(name, actual, flush=True)
        compare(expected, actual)
        return actual
    finally:
        node.destroy_client(client)


def verify(node, car='car_c', drive=False, serial=None, start_map=None):
    """Read-only. Run before creating the stage request publisher."""
    import rclpy

    # DDS can discover a publisher and its service before it knows the node name.
    deadline = time.monotonic() + 6.
    while True:
        rclpy.spin_once(node, timeout_sec=.1)
        try:
            if drive:
                unique_node(node, ACTUATOR)
            source = corrector(node) if car == 'car_c' else None
            break
        except ValueError:
            if time.monotonic() >= deadline:
                raise
    if drive:
        expected = dict(vehicle_id=car, use_sim_time=False, dry_run=False, hardware='real')
        actuator = check_parameters(node, ACTUATOR, expected, ('init_steer', 'tire_angle_to_steer_ratio'))
        check_steering(car, actuator['tire_angle_to_steer_ratio'])
    if source is None:
        return
    check_parameters(node, source[0], dict(use_sim_time=False, **car_c_parameters()))
    print('Verified live Car C gyro offsets 0/0/0 rad/s and stddev 0.00339.', flush=True)
    sample_stationary(node, serial, start_map)
    if source != corrector(node):
        raise RuntimeError('The IMU publisher changed during verification')
    print('PASS for sampled signals. Check actual pose and turn direction under manual control.', flush=True)


def check_sample(row):
    if row['zed_expected'] and row['zed_match'] is not True:
        raise ValueError(f"Expected ZED {row['zed_expected']}, observed {row['zed_serial']}")
    if row['wheel_mps'] is None or not abs(row['wheel_mps']) < .03:
        raise ValueError('Missing wheel data or vehicle moving')
    for key, frame in [('zed_imu', 'zedxm_imu_link'), ('corrected_imu', 'base_link')]:
        rate = row[key+'_mean_z_dps']
        if row[key+'_frame'] != frame or rate is None or row[key+'_samples_3s'] < 100:
            raise ValueError(f'Check frame and fresh samples for {key}')
        if not abs(rate) <= math.degrees(.005):
            raise ValueError(f'{key} stationary Z rate {rate:+.3f} deg/s. Restart the stack while stationary.')


def check_start(samples, expected, now):
    """Use only at the physically marked start, with the rear axle on the mark."""
    for name in ('odom', 'ndt'):
        rows = [(t, p) for t, p in samples[name] if now-t <= 3.]
        if (len(rows) < 15 or now-rows[0][0] < 2.5 or not -.05 <= now-rows[-1][0] <= .4
                or any(not 0 < b[0]-a[0] <= .35 for a, b in zip(rows, rows[1:]))):
            raise ValueError(f'{name} needs 3 s of continuous recent poses')
        if any(p is None for _, p in rows):
            raise ValueError(f'{name} invalid pose or frame')
        anchor = rows[0][1]
        xy = (expected['x'], expected['y'])
        for _, point in rows:
            distance = math.dist(point[:2], xy)
            yaw = math.degrees(wrap(point[2]-expected['yaw']))
            if distance > .15 or abs(yaw) > 5.:
                raise ValueError(f'{name} start error {distance:.3f} m, {yaw:+.2f} deg. Check map and RViz seed')
            if math.dist(point[:2], anchor[:2]) > .08 or abs(wrap(point[2]-anchor[2])) > math.radians(3):
                raise ValueError(f'{name} position or yaw drifting at rest')


def sample_stationary(node, serial, start_map):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from live_log import Monitor, TOPICS

    monitor = Monitor(lambda event: None, serial)
    subscriptions = []
    samples = {'odom': [], 'ndt': []}
    sources = {'zed_imu', 'corrected_imu', 'wheel', 'diagnostics'}
    if start_map:
        sources.update(('init', 'odom', 'ndt'))

    def receive(key, msg):
        if key in samples:
            stamp = msg.header.stamp
            samples[key].append((stamp.sec + 1e-9*stamp.nanosec, pose_xy_yaw(msg)))
        else:
            monitor.receive(key, msg, now())


    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    try:
        for key, topic, typ in TOPICS:
            if key in sources:
                qos = qos_profile_sensor_data
                if key == 'init':
                    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                subscriptions.append(node.create_subscription(
                    get_message(typ.replace('/', '/msg/')), topic,
                    lambda msg, k=key: receive(k, msg), qos))
        print('Keep the vehicle stationary with Auto off for 5 seconds.', flush=True)
        end = time.monotonic() + 5.
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
    row = monitor.sample(now())
    print(f"ZED {row['zed_serial']} | 3 s mean gyro Z (deg/s) | camera {row['zed_imu_mean_z_dps']} "
          f"| corrected {row['corrected_imu_mean_z_dps']} | wheel {row['wheel_mps']} m/s")
    check_sample(row)
    if any(not abs(v) < .03 for t, v in monitor.loc.speed if row['time_s']-t <= 3.):
        raise ValueError('Wheel motion during the stationary check')
    if start_map:
        if row['init'] != 'INITIALIZED':
            raise ValueError('Localization not initialized')
        expected = yaml.safe_load((start_map/'track.yaml').read_text())['start_pose']
        check_start(samples, expected, row['time_s'])
        print(f'{start_map.name} | NDT and EKF stable at the marked start')


def main():
    import rclpy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--zed-serial', metavar='SN', help='override expected Car C serial for diagnostics')
    parser.add_argument('--start-map', type=map_directory, help='also check localization at the Stage 1 mark')
    parser.add_argument('--drive', action='store_true', help='also require the live Car C actuator')
    args = parser.parse_args()
    try:
        serial = select_serial(load_config(args.config), args.zed_serial, 'car_c')
    except ValueError as exc:
        parser.error(str(exc))
    rclpy.init(args=[])
    node = rclpy.create_node('track1_imu_check')
    try:
        verify(node, drive=args.drive, serial=serial, start_map=args.start_map)
    except (ValueError, RuntimeError, LookupError) as exc:
        raise SystemExit(f'Stationary check failed. {exc}') from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
