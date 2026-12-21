"""ROS adapter owned by the RViz speed process. A lost heartbeat requests zero."""
from collections import deque
import math

from field_localization import Bias, Selector, attitude, DEG
from gyro_calibration import IMU_TIMEOUT, WHEEL_TIMEOUT, INPUT_TIMEOUTS
from localization_profile import RAW, SENSOR, POSE, IMU
from stages import timestamp
from turn_scan import points, Walls

CLOUD = '/localization/util/downsample/pointcloud'
STATUS = '/track1/localization/status'


def wired(node, *, manual=False):
    def subscribers(topic, namespace, name):
        return sum(e.node_namespace == namespace and name in e.node_name
                   for e in node.get_subscriptions_info_by_topic(topic))

    ekf = '/localization/pose_twist_fusion_filter'
    gyro = '/localization/twist_estimator'
    required = (RAW, SENSOR, POSE, IMU, CLOUD)
    if not manual:
        required += ('/api/operation_mode/state',)
    return (all(node.count_publishers(t) == 1 for t in required)
            and subscribers(POSE, ekf, 'ekf') == 1 and not subscribers(RAW, ekf, 'ekf')
            and subscribers(IMU, gyro, 'gyro') == 1 and not subscribers(SENSOR, gyro, 'gyro'))


def planar_pose(cls, header, measurement, z):
    msg = cls()
    msg.header.stamp = header.stamp
    msg.header.frame_id = 'map'
    p = msg.pose.pose
    p.position.x, p.position.y, yaw = measurement
    p.position.z = float(z)
    p.orientation.z, p.orientation.w = math.sin(.5*yaw), math.cos(.5*yaw)
    # x, y and yaw are observed. Height is the road prior, tilt is unobserved.
    for i, std in enumerate((.10, .10, .50, .35, .35, 4*DEG)):
        msg.pose.covariance[7*i] = std*std
    return msg


class Bridge:
    def __init__(self, node, course, folder, mode, *, manual=False):
        from autoware_adapi_v1_msgs.msg import LocalizationInitializationState as Init
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from sensor_msgs.msg import Imu, PointCloud2
        from std_msgs.msg import String
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

        self.node, self.course, self.mode = node, course, mode
        self.manual = manual
        self.walls = Walls.load(folder, course)
        self.graph = False
        self.stopped = False
        self.ready = None
        self.reset(False)
        self.pose_type = PoseWithCovarianceStamped
        self.pose_out = node.create_publisher(self.pose_type, POSE, 10)
        self.imu_out = node.create_publisher(Imu, IMU, 20)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = node.create_publisher(String, STATUS, latched)
        self.text = String
        self.last_status = None
        node.create_subscription(Init, '/api/localization/initialization_state',
                                 lambda msg: self.reset(msg.state == Init.INITIALIZED), latched)
        for cls, topic, fn in [(Imu, SENSOR, self.imu), (PointCloud2, CLOUD, self.scan),
                               (self.pose_type, RAW, self.ndt)]:
            node.create_subscription(cls, topic, fn, qos_profile_sensor_data)
        node.create_timer(.5, self.check_graph)
        node.create_timer(.02, self.flush)

    def now(self):
        return self.node.get_clock().now().nanoseconds*1.e-9

    def reset(self, ready):
        if self.ready == ready:
            return
        self.ready = ready
        self.epoch = self.now()
        self.selector = Selector(self.course, self.mode)
        self.bias = Bias()
        self.moved = False
        self.early_request = False
        self.bias.set_stop(self.stopped)
        self.last_report = -math.inf
        self.scans = deque(maxlen=8)
        self.fixes = {}
        self.last_msg = None
        self.last_published = -math.inf

    def set_stop(self, stopped):
        # The operation mode is latched and may arrive before initialization.
        b, s = self.bias, self.selector
        if self.stopped and not stopped:
            # A fault already present at rest must never become permission to
            # drive. Allow another *stationary* calibration after explicit STOP.
            self.early_request = bool(
                b.fault in INPUT_TIMEOUTS and not self.manual and not self.moved
                and not s.fault and s.start is None and s.progress is not None
                and s.progress < s.entry and self.stationary_feedback(self.now()))
            if b.fault and not self.early_request:
                s.fault = s.fault or b.fault
        elif stopped and self.early_request:
            if not self.stationary_feedback(self.now()):
                s.fault = s.fault or 'stationary feedback lost during blocked start'
            self.early_request = False
        self.stopped = stopped
        b.set_stop(stopped)

    def stationary_feedback(self, now):
        b = self.bias
        return (bool(b.speeds) and -.05 <= now-b.last_wheel <= WHEEL_TIMEOUT
                and b.last_wheel-b.still >= .3 and abs(b.speeds[-1][1]) < .03)

    def check_graph(self):
        previous = self.graph
        self.graph = wired(self.node, manual=self.manual)
        if previous and self.ready and self.last_msg and not self.graph:
            self.selector.fault = 'localization wiring changed'

    def imu(self, msg):
        t = timestamp(msg.header.stamp)
        if msg.header.frame_id != 'base_link' or not -.05 <= self.now()-t <= IMU_TIMEOUT:
            return
        rate = self.bias.correct(t, msg.angular_velocity.z)
        if rate is not None:
            msg.angular_velocity.z = rate
            self.imu_out.publish(msg)

    def observe(self, key, msg):
        if not self.ready:
            return
        t = timestamp(msg.header.stamp)
        if t < self.epoch or not -.05 <= self.now()-t <= .30:
            return
        if key == 'wheel':
            if self.early_request and (not math.isfinite(msg.longitudinal_velocity)
                                       or abs(msg.longitudinal_velocity) >= .03
                                       or t-self.bias.last_wheel > WHEEL_TIMEOUT):
                self.selector.fault = self.selector.fault or 'motion or wheel gap during blocked start'
            self.bias.wheel(t, msg.longitudinal_velocity)
            if abs(msg.longitudinal_velocity) >= .03:
                self.moved = True
                if self.manual:
                    if not self.bias.calibrated:
                        self.selector.fault = 'motion before stationary calibration'
                    self.set_stop(False)
        elif key == 'odom' and msg.header.frame_id == 'map':
            try:
                self.selector.add(t, attitude(msg.pose.pose))
            except ValueError as exc:
                self.selector.fault = str(exc)

    def scan(self, msg):
        t = timestamp(msg.header.stamp)
        if not self.ready or t < self.epoch or not -.05 <= self.now()-t <= .35:
            return
        cloud = points(msg)
        if cloud is not None and t > self.bias.last_scan:
            self.bias.scan(t, cloud)
            self.scans.append((t, msg.header, cloud))
            self.flush()

    def ndt(self, msg):
        t = timestamp(msg.header.stamp)
        if (self.ready and t >= self.epoch and msg.header.frame_id == 'map'
                and -.05 <= self.now()-t <= .35 and t > self.selector.processed):
            self.fixes[t] = msg
            self.flush()

    def flush(self):
        now = self.now()
        if now < self.epoch:
            self.selector.fault = 'clock regression'
        self.fixes = {k: v for k, v in self.fixes.items() if now-k <= .35}
        while self.scans:
            t, header, cloud = self.scans[0]
            if now-t > .4:
                self.scans.popleft()
                continue
            # During intentional hold, process the scan without waiting for
            # NDT. Begin waiting again before we can reach the exit in one step.
            s = self.selector
            hold = s.phase == 'TURN_DR' and s.progress < s.exit-.5
            if now-t < .31 and ((not hold and t not in self.fixes) or s.prediction(t) is None):
                break
            self.scans.popleft()
            msg = self.fixes.pop(t, None)
            fix = None
            if (msg is not None and all(map(math.isfinite, msg.pose.covariance))
                    and all(msg.pose.covariance[i] > 0. for i in (0, 7, 35))):
                try:
                    fix = attitude(msg.pose.pose)
                except ValueError:
                    pass
            result = self.selector.choose(t, fix, lambda seed: self.walls.match(cloud, seed))
            if result:
                source, data = result
                self.bias.observation(t, source, data)
                if self.bias.fault and not self.stopped:
                    if not self.early_request or s.start is not None:
                        s.fault = s.fault or self.bias.fault
                    # No correction or speed permission while blocked. In STOP
                    # the selector must still be able to collect real NDT fixes.
                    return
                if source == 'wall':
                    z = self.course.pose(self.selector.progress)[2]
                    msg = planar_pose(self.pose_type, header, data, z)
                self.pose_out.publish(msg)
                self.last_msg = msg
                self.last_published = t

    def checked_pose(self, now):
        s, b = self.selector, self.bias
        if self.early_request and not self.stationary_feedback(now):
            s.fault = s.fault or 'stationary feedback lost during blocked start'
        stale = b.stale_input(now)
        reason = s.fault or b.fault
        if not reason:
            if not self.ready or not self.graph:
                reason = 'waiting for initialization and unique sensor/estimator wiring'
            elif not b.calibrated:
                reason = b.wait if b.stopped else 'select STOP before gyro calibration'
            elif stale:
                reason = stale
            elif self.last_msg is None or not -.05 <= now-s.last <= .5:
                reason = 'waiting for verified observation'
            elif self.mode == 'turn_dr' and s.phase == 'CHECK':
                reason = 'waiting for consistent NDT observations'
            if reason and b.calibrated:
                if s.start is not None:
                    s.fault = reason
                elif not b.stopped or not self.graph or stale:
                    b.fail(reason)
        state = ('FAULT' if s.fault or b.fault else 'WAIT') if reason else s.phase
        message = reason or 'verified'
        if s.fault:
            message += ' / keep STOP and reinitialize after diagnosis'
        elif b.fault:
            message += ' / ' + (b.wait if b.stopped else 'select STOP to recheck')
        summary = f'{self.mode} | {state} | {message}'
        if summary != self.last_status or now-self.last_report >= .5:
            def dps(value):
                return 'n/a' if value is None else f'{value/DEG:+.3f}'

            def age(stamp):
                return f'{(now-stamp)*1000:.0f}' if math.isfinite(stamp) else 'n/a'

            residual = None if b.estimate is None else b.estimate-b.value
            progress = 'n/a' if s.progress is None else f'{s.progress:.2f}'
            text = (f'{summary} | s={progress} entry={s.entry:.2f} exit={s.exit:.2f} '
                    f'rejoin={min(s.good, 4) if s.recovery is not None else 0}/4 | '
                    f'age_ms imu={age(b.last_imu)} wheel={age(b.last_wheel)} '
                    f'scan={age(b.last_scan)} verified_pose={age(self.last_published)} | '
                    f'input={dps(b.raw)} estimate={dps(b.estimate)} '
                    f'bias={dps(b.value)} residual={dps(residual)} output={dps(b.output)} deg/s')
            self.status.publish(self.text(data=text))
            if summary != self.last_status:
                self.node.get_logger().info(text)
            self.last_status, self.last_report = summary, now
        if reason:
            raise ValueError(reason)
        return self.last_msg
