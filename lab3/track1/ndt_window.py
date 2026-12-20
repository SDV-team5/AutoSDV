"""Gate only the test EKF's NDT input. The original NDT topic stays observable."""
import math
import sys

RAW = '/localization/pose_estimator/pose_with_covariance'
TWIST = '/localization/twist_estimator/twist_with_covariance'
ODOM = '/localization/kinematic_state'
CORRECTION = '/track1/ndt_test/correction'
TRIGGER = '/track1/ndt_test/trigger_node'
STATUS = '/track1/ndt_test/status'


class Window:
    """Count continuous ROS time with fresh measurements after successful initialization."""

    def __init__(self, mode, after):
        self.mode, self.after = mode, after
        self.initialized = False
        self.start = self.cut = self.now = None
        self.stamps = {}

    def reset(self, initialized):
        self.initialized = initialized
        self.start = self.cut = None
        self.stamps.clear()

    def missing(self, now):
        return [key for key in ('ndt', 'ekf', 'twist') if not -.1 <= now-self.stamps.get(key, -math.inf) <= 1.]

    def advance(self, now, key=None, stamp=None):
        if self.now is not None and now < self.now-.01:
            self.reset(False)
        self.now = now
        if not self.initialized:
            return
        if self.cut is None and self.missing(now):
            self.start = None
        if key:
            self.stamps[key] = stamp
        if self.cut is None and not self.missing(now):
            if self.start is None:
                self.start = now
            if now-self.start >= self.after:
                self.cut = now

    @property
    def forward(self):
        return self.initialized and (self.cut is None or self.mode == 'baseline')


def run(node, mode, after, folder=None):
    import rclpy
    from autoware_adapi_v1_msgs.msg import LocalizationInitializationState as Init
    from geometry_msgs.msg import PoseWithCovarianceStamped as Pose, TwistWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    checked = mode in ('entry', 'guarded')
    if checked:
        from ndt_entry import EntryGate, GuardedGate
        from pathlib import Path
        window = EntryGate(Path(folder)) if mode == 'entry' else GuardedGate()
    else:
        window = Window(mode, after)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status = node.create_publisher(String, STATUS, latched)
    out = node.create_publisher(Pose, CORRECTION, 10)
    trigger = node.create_client(SetBool, TRIGGER) if mode == 'off' else None
    previous = pending = None
    confirmed = False

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def announce(text):
        nonlocal previous
        if previous != text:
            previous = text
            status.publish(String(data=text))
            node.get_logger().info(f'{mode} | {text}')

    def initialize(msg):
        ready = msg.state == Init.INITIALIZED
        if window.initialized != ready:
            window.reset(ready)

    def sample(key, msg):
        t = now()
        stamp = msg.header.stamp
        seconds = stamp.sec+stamp.nanosec*1e-9
        if checked:
            fix = window.sample(key, t, seconds, msg)
            if fix is not None:
                out.publish(fix)
            return
        window.advance(t, key, seconds)
        if key == 'ndt':
            if window.forward:
                out.publish(msg)
            elif confirmed and window.cut is not None and t-window.cut > 1.:
                raise RuntimeError('NDT output resumed after disable. Stop and reinitialize.')

    node.create_subscription(Init, '/api/localization/initialization_state', initialize, latched)
    for key, topic, cls in [('ekf', ODOM, Odometry), ('twist', TWIST, TwistWithCovarianceStamped),
                            ('ndt', RAW, Pose)]:
        node.create_subscription(cls, topic, lambda msg, k=key: sample(k, msg),
                                 10 if key == 'ndt' else qos_profile_sensor_data)

    def report():
        nonlocal pending, confirmed
        t = now()
        if checked:
            window.tick(t)
            return announce(window.status())
        window.advance(t)
        if window.cut is None:
            if pending and not pending.done():
                raise RuntimeError('Initialization during pending disable. Restart this test.')
            pending = None
            confirmed = False
            if not window.initialized:
                return announce('Waiting for RViz 2D Pose Estimate and successful initialization')
            if window.start is None:
                return announce('Waiting for fresh ' + ', '.join(window.missing(t)))
            return announce(f'NDT fused | {math.ceil(after-(t-window.start))} s remaining')
        missing = [k for k in window.missing(t) if mode != 'off' or k != 'ndt']
        warning = ' | missing or stale ' + ', '.join(missing) if missing else ''
        if mode == 'baseline':
            return announce('BASELINE | NDT fusion enabled' + warning)
        if mode == 'shadow':
            return announce('SHADOW | NDT corrections blocked | matcher running' + warning)
        if pending is None:
            if not trigger.service_is_ready():
                raise RuntimeError('Test NDT trigger unavailable. Cannot verify cutoff.')
            pending = trigger.call_async(SetBool.Request(data=False))
            return announce('EKF corrections closed | requesting matcher shutdown')
        if not pending.done():
            if t-window.cut > 3.:
                raise RuntimeError('NDT disable timed out. Cannot verify cutoff.')
            return
        if not pending.result().success:
            raise RuntimeError(f'NDT disable rejected: {pending.result().message}')
        confirmed = True
        announce('OFF | NDT disabled | EKF wheel/gyro only' + warning)

    def check_graph():
        if node.count_publishers('/control/command/control_cmd') or node.count_publishers(CORRECTION) > 1:
            raise RuntimeError('Another stack detected. Run this test alone in its ROS domain.')
        if window.initialized:
            def has_ekf(topic):
                return any(e.node_namespace == '/localization/pose_twist_fusion_filter'
                           and 'ekf' in e.node_name for e in node.get_subscriptions_info_by_topic(topic))
            if not has_ekf(CORRECTION) or has_ekf(RAW) or node.count_publishers(RAW) != 1:
                raise RuntimeError('Unexpected EKF/NDT wiring. Cannot isolate the test.')

    node.create_timer(.05, report)
    node.create_timer(.5, check_graph)
    rclpy.spin(node)


if __name__ == '__main__':
    import rclpy
    from rclpy.parameter import Parameter

    mode, after, sim, *folder = sys.argv[1:]
    rclpy.init(args=[])
    node = rclpy.create_node('track1_ndt_test', parameter_overrides=[Parameter('use_sim_time', value=sim == 'true')])
    try:
        run(node, mode, float(after), *folder)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
