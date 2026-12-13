"""Read-only Track 1 localization diagnostics. Requires no route or autonomous mode."""
import argparse
from collections import deque
import math


class Watch:
    """Compare source stamps. These screening thresholds do not control the vehicle."""

    def __init__(self):
        self.ekf = deque(maxlen=200)  # (stamp, x, y)
        self.ndt = deque(maxlen=30)   # (stamp, x, y, yaw)
        self.speed = deque(maxlen=100)
        self.cloud = None
        self.iterations = None

    def gap(self):
        """Compare the NDT measurement to the interpolated EKF at scan time."""
        if not self.ndt:
            return None
        stamp, x, y, _ = self.ndt[-1]
        for a, b in zip(self.ekf, list(self.ekf)[1:]):
            if a[0] <= stamp <= b[0] and 0 < b[0]-a[0] <= .1:
                f = (stamp-a[0]) / (b[0]-a[0])
                return math.hypot(x-a[1]-f*(b[1]-a[1]), y-a[2]-f*(b[2]-a[2]))
        return None

    def direction_conflict(self):
        """Flag contrary motion, including a bad match or handling. Never infer gear."""
        if not self.ndt:
            return False
        t, x, y, yaw = self.ndt[-1]
        poses = [p for p in self.ndt if t-.85 <= p[0] <= t]
        start, px, py, heading = poses[0]
        wheel = [(s, v) for s, v in self.speed if start <= s <= t]
        if t-start < .6 or not wheel or wheel[0][0]-start > .12 or t-wheel[-1][0] > .12:
            return False
        for seq in (poses, wheel):
            if any(not 0 < b[0]-a[0] <= .2 for a, b in zip(seq, seq[1:])):
                return False
        along = (x-px)*math.cos(heading) + (y-py)*math.sin(heading)
        return (math.cos(yaw-heading) > .9 and along < -.12
                and min(v for _, v in wheel) > .06)

    def status(self, now):
        def fresh(row):
            return row is not None and 0 <= now-row[0] <= .5

        flags = []
        for name, rows in [('EKF', self.ekf), ('NDT', self.ndt), ('wheel', self.speed)]:
            if not rows or not fresh(rows[-1]):
                flags.append(f'{name} missing or stale')
        points = self.cloud[1] if fresh(self.cloud) else None
        iterations = self.iterations[1] if fresh(self.iterations) else None
        if points is None:
            flags.append('scan missing or stale')
        elif points < 500:
            flags.append('sparse input')
        if iterations is not None and iterations >= 30:
            flags.append('iteration limit')
        gap = self.gap() if self.ndt and fresh(self.ndt[-1]) else None
        if gap is None:
            flags.append('no time match')
        elif gap > .20:
            flags.append('large XY correction')
        if self.ndt and fresh(self.ndt[-1]) and self.direction_conflict():
            flags.append('backward NDT motion with positive wheel speed')
        fmt = '-' if gap is None else f'{gap:.3f}m'
        label = ', '.join(flags) if flags else 'no flag'
        return f'points={points} iterations={iterations} NDT/EKF={fmt}  {label}'


def main():
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from autoware_internal_debug_msgs.msg import Int32Stamped
    from autoware_vehicle_msgs.msg import VelocityReport
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay', action='store_true', help='compare header stamps against /clock')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('track1_localization_watch',
                             parameter_overrides=[Parameter('use_sim_time', value=args.replay)])
    watch = Watch()

    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def ndt(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        watch.ndt.append((seconds(msg.header.stamp), p.x, p.y, heading))

    def ekf(msg):
        p = msg.pose.pose.position
        watch.ekf.append((seconds(msg.header.stamp), p.x, p.y))

    def velocity(msg):
        watch.speed.append((seconds(msg.header.stamp), msg.longitudinal_velocity))

    def cloud(msg):
        watch.cloud = seconds(msg.header.stamp), msg.height*msg.width

    def iterations(msg):
        watch.iterations = seconds(msg.stamp), msg.data

    for typ, topic, callback in [
            (Odometry, '/localization/kinematic_state', ekf),
            (PoseWithCovarianceStamped, '/localization/pose_estimator/pose_with_covariance', ndt),
            (VelocityReport, '/vehicle/status/velocity_status', velocity),
            (PointCloud2, '/localization/util/downsample/pointcloud', cloud),
            (Int32Stamped, '/localization/pose_estimator/iteration_num', iterations)]:
        node.create_subscription(typ, topic, callback, qos_profile_sensor_data)

    def report():
        node.get_logger().info(watch.status(node.get_clock().now().nanoseconds * 1e-9))

    node.create_timer(.25, report)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
