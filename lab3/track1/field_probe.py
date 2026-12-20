"""Observe Jetson localization rates and power counters without publishing commands."""
import os
from pathlib import Path
import struct
import time


CHANNELS = {
    'raw': '/sensing/lidar/iv_points',
    'merged': '/sensing/lidar/concatenated/pointcloud',
    'filtered': '/localization/util/downsample/pointcloud',
    'ndt': '/localization/pose_estimator/pose_with_covariance',
    'ekf': '/localization/kinematic_state',
    'imu': '/sensing/imu/imu_data',
}


def udp_errors(path=Path('/proc/net/snmp')):
    rows = [line.split() for line in path.read_text().splitlines() if line.startswith('Udp:')]
    return int(dict(zip(*rows))['RcvbufErrors'])


def power_files(root=Path('/sys/class/hwmon')):
    events, rails = {}, {}
    for dev in root.glob('hwmon*'):
        for counter in dev.glob('oc*_event_cnt'):
            events[f'{dev.name}/{counter.name}'] = counter
        for label in dev.glob('in*_label'):
            try:
                name = label.read_text().strip()
            except OSError:
                continue
            if name.upper().startswith(('VIN', 'VDD_IN', 'VDD_SYS', 'SYS_VIN', 'POM_5V_IN')):
                path = label.with_name(label.name.replace('_label', '_input'))
                if path.is_file():
                    rails[f'{dev.name}/{name}'] = path
    return events, rails


def read_values(files):
    result = {}
    for key, path in files.items():
        try:
            result[key] = int(path.read_text().strip())
        except (OSError, ValueError):
            continue
    return result


def power_window(events, rails, first, history):
    last = read_values(events)
    delta = {key: last[key] - first[key] for key in first.keys() & last.keys()}
    print('Power event counter deltas', delta or 'unavailable')
    if not rails:
        print('Board rail voltage unavailable')
    for key in rails:
        samples = [(v[key], t) for t, v in history if key in v]
        if not samples:
            print(key, 'unavailable')
            continue
        low, offset = min(samples)
        print(key, f'board rail min {low} mV at +{offset:.2f}s, max {max(samples)[0]} mV, samples {len(samples)}')


def summarize(rows, start, end):
    stamps = [start] + [t for t, _ in rows] + [end]
    gap = max(b-a for a, b in zip(stamps, stamps[1:]))
    age = f'{max(age for _, age in rows):.3f}s' if rows else 'unavailable'
    return f'{len(rows)/(end-start):5.2f} Hz  max receive gap {gap:.3f}s  max stamp age {age}'


def map_summary(msg):
    points = msg.width * msg.height
    if not points or not msg.data or msg.header.frame_id != 'map':
        return f'Check map data or frame: {points} points, frame={msg.header.frame_id!r}'
    return f'{points} points in map frame'


def main():
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from autoware_adapi_v1_msgs.msg import LocalizationInitializationState as Init
    from sensor_msgs.msg import PointCloud2, Imu
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseWithCovarianceStamped

    rclpy.init(args=[])
    node = rclpy.create_node('track1_observe_' + str(os.getpid()), enable_rosout=False)
    rows = {key: [] for key in CHANNELS}

    def callback(key):
        def receive(buf):
            # All selected messages begin with Header. Skip the CDR encapsulation
            # and avoid deserializing multi-megabyte point arrays on the Jetson.
            sec, ns = struct.unpack_from('<iI' if buf[1] & 1 else '>iI', buf, 4)
            rows[key].append((time.monotonic(), (time.time_ns()-sec*10**9-ns)*1e-9))
        return receive

    def spin(duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)

    try:
        # These are latched snapshots. A static map need not arrive at LiDAR rate.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        state = {'map': 'no map received', 'init': 'no initialization state received'}
        def update_init(msg):
            state['init'] = 'INITIALIZED' if msg.state == Init.INITIALIZED else f'not initialized ({msg.state})'

        def update_map(msg):
            state['map'] = map_summary(msg)

        node.create_subscription(PointCloud2, '/map/pointcloud_map', update_map, latched)
        node.create_subscription(Init, '/api/localization/initialization_state', update_init, latched)
        types = {'ndt': PoseWithCovarianceStamped, 'ekf': Odometry, 'imu': Imu}
        for key, topic in CHANNELS.items():
            node.create_subscription(types.get(key, PointCloud2), topic, callback(key),
                                     qos_profile_sensor_data, raw=True)
        print('Discovery 4 s. Keep STOP.')
        spin(4)
        for key, topic in CHANNELS.items():
            print(key, [(p.node_namespace, p.node_name) for p in node.get_publishers_info_by_topic(topic)])
        events, rails = power_files()
        print('Initial power counters', read_values(events) or 'unavailable')
        print('Board rails only. Battery voltage and short transients may not be visible.')
        for i in range(2):
            for seq in rows.values():
                seq.clear()
            before = udp_errors()
            start = time.monotonic()
            first = read_values(events)
            history = []
            while time.monotonic() - start < 10:
                history.append((time.monotonic()-start, read_values(rails)))
                spin(.2)
            end = time.monotonic()
            print('Window', i+1, 'system UDP RcvbufErrors delta', udp_errors()-before)
            print('Static map |', state['map'], '| Localization |', state['init'])
            power_window(events, rails, first, history)
            for key, seq in rows.items():
                print(f'{key:10s}', summarize(seq, start, end))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
