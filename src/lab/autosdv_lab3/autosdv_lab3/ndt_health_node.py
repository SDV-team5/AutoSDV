"""Online NDT monitor for the indoor Lab 3 and MTK field runs."""
import math
import time
from dataclasses import asdict

import rclpy
from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
from autoware_internal_debug_msgs.msg import Float32Stamped, Int32Stamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from autosdv_lab3.ndt_health import Health, Limits


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class NdtChecker(Node):
    def __init__(self):
        super().__init__('lab3_ndt_checker')
        limits = {name: self.declare_parameter(name, value).value for name, value in asdict(Limits()).items()}
        self.health = Health(Limits(**limits))
        self.last_level = None
        self.last_log = 0.
        self.levels = (DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR, DiagnosticStatus.STALE)
        self.report = self.create_publisher(DiagnosticArray, '/lab3/ndt_health', 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        base = '/localization/pose_estimator/'
        self.create_subscription(PoseWithCovarianceStamped, base + 'pose_with_covariance', self.pose, qos_profile_sensor_data)
        self.create_subscription(Float32Stamped, base + 'nearest_voxel_transformation_likelihood',
                                 self.score, qos_profile_sensor_data)
        self.create_subscription(Int32Stamped, base + 'iteration_num', self.iteration, qos_profile_sensor_data)
        self.create_subscription(TwistWithCovarianceStamped, '/localization/twist_estimator/twist_with_covariance',
                                 self.twist, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.matcher,
                                 QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(LocalizationInitializationState, '/api/localization/initialization_state',
                                 self.initialization, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.2, self.publish_status)

    def now(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.health.at(now)
        return now

    def initialization(self, msg):
        self.now()
        self.health.initialization(msg.state == msg.INITIALIZED)

    def score(self, msg):
        self.now()
        self.health.quality(seconds(msg.stamp), msg.data)

    def iteration(self, msg):
        self.now()
        if self.health.accept('iterations', seconds(msg.stamp), msg.data >= 0):
            self.health.iterations = msg.data

    def twist(self, msg):
        self.now()
        t = msg.twist.twist
        self.health.twist(seconds(msg.header.stamp), t.linear.x, t.angular.z,
                          msg.header.frame_id.lstrip('/') == 'base_link')

    def pose(self, msg):
        self.now()
        p = msg.pose.pose
        q = p.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        valid = (msg.header.frame_id.lstrip('/') == 'map' and math.isfinite(p.position.z)
                 and abs(norm - 1.) < .01)
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self.health.pose(seconds(msg.header.stamp), p.position.x, p.position.y, yaw, valid)

    def matcher(self, msg):
        for status in msg.status:
            if status.name.split(':')[-1].strip() != 'scan_matching_status':
                continue
            if 'ndt_scan_matcher' not in (status.name + ' ' + status.hardware_id):
                continue
            self.now()
            if self.health.accept('matcher', seconds(msg.header.stamp)):
                values = {kv.key: kv.value.lower() for kv in status.values}
                if values.get('is_activated') in ('false', '0'):
                    self.health.matcher = (2, 'deactivated')
                else:
                    self.health.matcher = (self.levels.index(status.level), status.message)

    def publish_status(self):
        now = self.now()
        level, reason = self.health.status(now)
        metrics = {'nvtl': self.health.score, 'iterations': self.health.iterations}
        for key, stamp in self.health.stamps.items():
            metrics[key + '_age_s'] = round(now - stamp, 3)
        if self.health.motion_error is not None:
            dist, angle = self.health.motion_error
            metrics.update(position_error_m=round(dist, 3), yaw_error_deg=round(angle, 2))
        status = DiagnosticStatus(name='lab3_ndt_checker: localization', hardware_id='lab3',
                                  level=self.levels[level], message=reason,
                                  values=[KeyValue(key=k, value=str(v)) for k, v in metrics.items() if v is not None])
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.report.publish(msg)
        self.diagnostics.publish(msg)
        wall = time.monotonic()
        if self.last_level != level or (level and wall - self.last_log >= 5.):
            log = self.get_logger()
            label = ('OK', 'WARN', 'ERROR', 'STALE')[level]
            (log.info, log.warning, log.error, log.warning)[level](f'{label}: {reason}')
            self.last_level, self.last_log = level, wall


def main(args=None):
    rclpy.init(args=args)
    node = NdtChecker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
