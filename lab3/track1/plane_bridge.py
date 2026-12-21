"""Isolate EKF corrections for the opt-in v4.6 trial. Keep the stock IMU path."""
from collections import deque
import math

from field_localization import Selector, attitude
from localization_bridge import STATUS
from localization_profile import POSE, RAW, SENSOR
from plane_guard import LowSpeed, PlaneGuard
from stages import timestamp

WHEEL = '/vehicle/status/velocity_status'


def wired(node, manual):
    def subscribers(topic, namespace, name):
        return sum(e.node_namespace == namespace and name in e.node_name
                   for e in node.get_subscriptions_info_by_topic(topic))

    required = [RAW, POSE, SENSOR, WHEEL, '/localization/kinematic_state',
                '/api/localization/initialization_state']
    if not manual:
        required.append('/api/operation_mode/state')
    ekf = '/localization/pose_twist_fusion_filter'
    return (all(node.count_publishers(k) == 1 for k in required)
            and subscribers(POSE, ekf, 'ekf') == 1 and not subscribers(RAW, ekf, 'ekf')
            and subscribers(SENSOR, '/localization/twist_estimator', 'gyro') == 1)


class PlaneBridge:
    def __init__(self, node, course, *, manual=False):
        from autoware_adapi_v1_msgs.msg import LocalizationInitializationState as Init
        from geometry_msgs.msg import PoseWithCovarianceStamped as Pose
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String

        self.node, self.course, self.manual = node, course, manual
        self.stopped, self.graph, self.ready = manual, False, None
        self.reset(False)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pose_out = node.create_publisher(Pose, POSE, 10)
        self.status = node.create_publisher(String, STATUS, latched)
        self.text = String
        node.create_subscription(Init, '/api/localization/initialization_state',
                                 lambda m: self.reset(m.state == Init.INITIALIZED), latched)
        node.create_subscription(Imu, SENSOR, lambda m: self.observe('imu', m), qos_profile_sensor_data)
        node.create_subscription(Pose, RAW, self.ndt, qos_profile_sensor_data)
        node.create_timer(.5, self.check_graph)
        node.create_timer(.02, self.flush)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def reset(self, ready):
        if self.ready == ready:
            return
        self.ready, self.epoch = ready, self.now()
        self.gate, self.speed = PlaneGuard(self.course), LowSpeed()
        # Only use the scan-time EKF interpolation. No wall substitute or turn hold.
        self.ekf = Selector(self.course, 'adaptive')
        self.pending = deque()
        self.moved = False
        self.last_msg = self.last_status = None
        self.last_report = -math.inf

    def set_stop(self, stopped):
        self.stopped = stopped
        if not stopped and self.ready and not self.gate.accepted:
            self.gate.stop('select STOP and reinitialize before motion')

    def check_graph(self):
        self.graph = wired(self.node, self.manual)
        if not self.graph and self.gate.accepted:
            self.gate.stop('localization wiring changed')

    def observe(self, key, msg):
        t = timestamp(msg.header.stamp)
        if not self.ready or t < self.epoch or not -.05 <= self.now()-t <= .30:
            return
        frame = msg.header.frame_id
        if key == 'odom':
            if frame != 'map':
                self.gate.stop('invalid EKF frame')
                return
            try:
                self.ekf.add(t, attitude(msg.pose.pose))
            except ValueError as exc:
                self.gate.stop(str(exc))
            if self.ekf.fault:
                self.gate.stop(self.ekf.fault)
        elif frame != 'base_link':
            self.gate.stop('invalid '+key+' frame')
        else:
            value = msg.angular_velocity.z if key == 'imu' else msg.longitudinal_velocity
            self.gate.sensor(key, t, value)
            if key == 'wheel' and abs(value) >= .03:
                self.moved = True
                if not self.gate.accepted:
                    self.gate.stop('motion before plane calibration')

    def ndt(self, msg):
        t = timestamp(msg.header.stamp)
        if not self.ready or not self.graph or t < self.epoch or self.gate.fault:
            return
        if t <= self.gate.last_seen or (self.pending and t <= self.pending[-1][0]):
            return
        if len(self.pending) >= 5:
            self.gate.stop('NDT queue overflow')
            return
        self.pending.append((t, msg))
        self.flush()

    def retry_at_rest(self, now):
        w = self.gate.wheel
        return (self.stopped and not self.moved and not self.gate.fault
                and len(w) >= 6 and -.05 <= now-w[-1][0] <= .25
                and w[-1][0]-w[0][0] >= .3 and all(abs(v) < .03 for _, v in w))

    def restart_calibration(self, now, reason):
        self.epoch = now
        self.pending.clear()
        self.last_msg = None
        self.gate = PlaneGuard(self.course)
        self.gate.wait = reason + ' / recalibrate in STOP'
        self.speed = LowSpeed()

    def flush(self):
        now, g = self.now(), self.gate
        while self.pending and self.graph and not g.fault:
            t, msg = self.pending[0]
            prediction = self.ekf.prediction(t)
            covered = all(h and h[-1][0] >= t for h in (g.imu, g.wheel))
            if 0 <= now-t < .35 and (prediction is None or not covered):
                return
            self.pending.popleft()
            if not 0 <= now-t <= .35 or not covered:
                if g.accepted and self.retry_at_rest(now):
                    self.restart_calibration(now, 'stale NDT or missing motion data')
                    return
                self.reject_scan('stale NDT or missing motion data')
                continue
            cov = msg.pose.covariance
            if (msg.header.frame_id != 'map' or not all(map(math.isfinite, cov))
                    or any(cov[i] <= 0 for i in (0, 7, 35))):
                g.stop('invalid NDT frame or covariance')
                return
            try:
                pose = attitude(msg.pose.pose)
            except ValueError as exc:
                g.stop(str(exc))
                return
            if g.accepted and t-g.accepted[-1][0] > .5 and self.retry_at_rest(now):
                self.restart_calibration(now, 'verified observation gap')
                return
            if g.evaluate(t, pose, prediction, self.stopped):
                self.pose_out.publish(msg)
                self.last_msg = msg
            elif g.accepted:
                self.block(g.fault or g.wait)

    def reject_scan(self, reason):
        self.gate.reject(reason)
        self.block(reason)

    def block(self, reason):
        # A later callback in this same timer period must not hide a bad fix.
        if self.gate.accepted and (not self.stopped or self.moved):
            self.gate.stop(reason)
        self.speed = LowSpeed()

    def limit(self, now, speed, requested):
        try:
            return self.speed.step(now, speed, requested)
        except ValueError as exc:
            self.block(str(exc))
            raise

    def checked_pose(self, now):
        g = self.gate
        if now < self.epoch:
            g.stop('clock regression')
        if g.accepted:
            for name, stamp, timeout in [('wheel', g.wheel[-1][0], .25), ('imu', g.imu[-1][0], .30),
                                         ('EKF', self.ekf.history[-1][0], .25),
                                         ('verified NDT', g.accepted[-1][0], .50)]:
                if not -.05 <= now-stamp <= timeout:
                    if name != 'wheel' and self.retry_at_rest(now):
                        self.restart_calibration(now, 'stale '+name)
                        g = self.gate
                    else:
                        g.stop('stale '+name)
                    break
        reason = g.fault or ('waiting for initialization and wiring'
                             if not self.ready or not self.graph else g.wait)
        state = 'FAULT' if g.fault else 'WAIT' if reason else 'FUSED'
        summary = f'plane | {state} | {reason or "verified"}'
        if summary != self.last_status or now-self.last_report >= .5:
            metrics = ' '.join(f'{k}={v:.3f}' for k, v in g.metrics.items())
            offset = 'n/a' if g.offset is None else f'{g.offset:.3f}'
            text = f'{summary} | offset={offset} {metrics}'
            self.status.publish(self.text(data=text))
            if summary != self.last_status:
                self.node.get_logger().info(text)
            self.last_status, self.last_report = summary, now
        if reason or self.last_msg is None:
            raise ValueError(reason or 'missing verified pose')
        return self.last_msg
