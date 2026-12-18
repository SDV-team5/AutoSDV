"""Read the active Car C gyro settings and screen the stationary ZED streams."""
import argparse
import math
from pathlib import Path
import time

from field_config import DEFAULT_CONFIG, load_config, select_serial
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


def check_parameters(node, name, expected, extra=()):
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python

    client = node.create_client(GetParameters, name + '/get_parameters')
    try:
        if not client.wait_for_service(timeout_sec=5.):
            raise RuntimeError(f'{name} parameter service unavailable')
        unique_node(node, name)
        names = [*expected, *extra]
        future = client.call_async(GetParameters.Request(names=names))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'No parameter response from {name}')
        values = list(map(parameter_value_to_python, future.result().values))
        actual = dict(zip(names, values, strict=True))
        print(name, actual, flush=True)
        compare(expected, actual)
        return actual
    finally:
        node.destroy_client(client)


def verify(node, car='car_c', drive=False, serial=None):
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
    sample_stationary(node, serial)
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


def sample_stationary(node, serial):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from live_log import Monitor, TOPICS

    monitor = Monitor(lambda event: None, serial)
    subscriptions = []

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    try:
        for key, topic, typ in TOPICS:
            if key in ('zed_imu', 'corrected_imu', 'wheel', 'diagnostics'):
                subscriptions.append(node.create_subscription(
                    get_message(typ.replace('/', '/msg/')), topic,
                    lambda msg, k=key: monitor.receive(k, msg, now()), qos_profile_sensor_data))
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


def main():
    import rclpy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--zed-serial', metavar='SN', help='override expected Car C serial for diagnostics')
    parser.add_argument('--drive', action='store_true', help='also require the live Car C actuator')
    args = parser.parse_args()
    try:
        serial = select_serial(load_config(args.config), args.zed_serial, 'car_c')
    except ValueError as exc:
        parser.error(str(exc))
    rclpy.init(args=[])
    node = rclpy.create_node('track1_imu_check')
    try:
        verify(node, drive=args.drive, serial=serial)
    except (ValueError, RuntimeError, LookupError) as exc:
        raise SystemExit(f'IMU unverified. {exc}') from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
