"""Limit a regular RViz route without setting a goal or engaging Auto."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys

import yaml

from autosdv_speed_limit.speed_limit import STAGE_REQUEST
from path_clear import subscribe
from stage_course import Course, Governor, STATUS_TOPIC
from stages import healthy
from steering_trial import UTURN_CAP


class FieldLimits:
    """Only allow a faster run after observing a continuous approach on the active route."""

    def __init__(self, course, config):
        self.course = course
        self.config = config
        self.slow = config['course_speed_mps']
        self.reset()

    def reset(self):
        self.pace = None
        self.previous = None
        self.phase = 'course'

    def step(self, now, s, speed, authorized):
        c = self.course
        if not authorized or not c.gates[4]-1.5 <= s <= c.finish:
            self.reset()
            if self.config.get('slow_uturn') and c.gates[2] <= s < c.gates[3]:
                self.phase = 'slow U-turn'
                return min(self.slow, c.limit(s), UTURN_CAP)
            return min(self.slow, c.limit(s))
        if self.previous is not None:
            t, last = self.previous
            if not 0 < now-t <= .25 or not -.12 <= s-last <= .18+(now-t)*(abs(speed)+.3):
                self.reset()
                return 0.
        self.previous = now, s
        if self.pace is None:
            if s >= c.bump-.5:
                self.phase = 'no approach'
                return min(self.slow, c.limit(s))
            self.pace = Governor(c, 4, 4, self.config['max_speed_mps'], self.slow,
                                 self.config['target_average_mps'])
            self.pace.waiting = None  # authorization comes from the RViz route and operation mode
        limit = self.pace.step(now, s, speed)
        self.phase = self.pace.phase
        return limit


def full_straight(route):
    if route is None:
        return False
    ids = [int(segment.preferred_primitive.id) for segment in route.segments]
    return ids[-3:] == [2385, 2410, 2417]


def run(node, course, settings, stack):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
    from autoware_internal_planning_msgs.msg import VelocityLimit
    from autoware_planning_msgs.msg import LaneletRoute
    from autoware_vehicle_msgs.msg import VelocityReport
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latest = {}
    bridge = None
    plane = settings.get('localization_mode') == 'plane'
    if plane:
        from plane_bridge import PlaneBridge
        bridge = PlaneBridge(node, course)
    elif 'localization_mode' in settings:
        from localization_bridge import Bridge
        bridge = Bridge(node, course, Path(settings['source_map']), settings['localization_mode'])

    def receive(key, msg):
        latest[key] = msg
        if bridge is not None and key == 'mode':
            bridge.set_stop(msg.mode == OperationModeState.STOP and not msg.is_in_transition)
        if bridge is not None and key in ('odom', 'wheel'):
            bridge.observe(key, msg)

    limits = FieldLimits(course, settings)
    guard = subscribe(node, settings['obstacle_stop_margin_m'])
    for key, typ, topic, qos in [
            ('mode', OperationModeState, '/api/operation_mode/state', latched),
            ('state', RouteState, '/api/routing/state', latched),
            ('route', LaneletRoute, '/planning/mission_planning/route', latched),
            ('wheel', VelocityReport, '/vehicle/status/velocity_status', qos_profile_sensor_data),
            ('odom', Odometry, '/localization/kinematic_state', qos_profile_sensor_data),
            ('ndt', PoseWithCovarianceStamped, '/localization/pose_estimator/pose_with_covariance',
             qos_profile_sensor_data)]:
        if key != 'ndt' or bridge is None:
            node.create_subscription(typ, topic, lambda m, k=key: receive(k, m), qos)
    request = node.create_publisher(VelocityLimit, STAGE_REQUEST, 1)
    status = node.create_publisher(String, STATUS_TOPIC, 10)
    last = None

    def tick():
        nonlocal last
        stamp = node.get_clock().now()
        t = stamp.nanoseconds*1e-9
        mode, state = latest.get('mode'), latest.get('state')
        auto = (mode is not None and mode.mode == OperationModeState.AUTONOMOUS
                and mode.is_autoware_control_enabled and not mode.is_in_transition)
        route_ok = state is not None and state.state == RouteState.SET and full_straight(latest.get('route'))
        s = None
        try:
            fix = latest.get('ndt') if bridge is None else bridge.checked_pose(t)
            x, y, yaw, v = healthy(t, latest.get('odom'), latest.get('wheel'), fix)
            s, distance = course.project(x, y, yaw)
            if distance > .32 or not math.isfinite(distance):
                raise ValueError('off mapped course')
            limit = limits.step(t, s, v, auto and route_ok)
            phase = limits.phase
            limit = guard.limit(t, course.obstacle_zone(s), v, limit, course.rc_avoidance)
            if guard.held:
                phase = 'obstacle hold'
            elif guard.restart is not None and limit > 0.:
                phase = 'obstacle restart'
            elif s >= course.gates[4] and not (auto and route_ok):
                phase = 'need Auto and route through 2417'
            if plane:
                limit = bridge.limit(t, v, limit)
        except ValueError as exc:
            if plane:
                bridge.block(str(exc))
            limits.reset()
            phase, limit = str(exc), 0.
        request.publish(VelocityLimit(stamp=stamp.to_msg(), sender=settings['track1_stage_key'],
                                      max_velocity=float(limit)))
        stage = next((i for i in (4, 3, 2, 1) if s is not None and s >= course.gates[i]), 0)
        status.publish(String(data=json.dumps(dict(stamp=t, key=course.key, event='sample', mode='rviz',
            stage=stage, phase=phase, s=s, limit_mps=limit, scan=guard.state,
            max_speed_mps=settings['max_speed_mps'], target_average_mps=settings['target_average_mps']))))
        route_set = state is not None and state.state == RouteState.SET
        notice = ('BLOCKED, keep STOP' if limit <= 0 else
                  'route set' if route_set else 'waiting for route')
        if (phase, notice) != last:
            print(f'RViz speed | {phase} | request {limit:.2f} m/s | {notice}', flush=True)
            last = phase, notice

    node.create_timer(.05, tick)
    # Keep subscriptions registered across callbacks. Repeatedly adding
    # and removing the node from the global executor adds work per IMU sample.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and stack.poll() is None:
            executor.spin_once(timeout_sec=.1)
    finally:
        executor.shutdown()


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException

    settings = yaml.safe_load(Path(os.environ['FIELD_SPEED_CONFIG']).read_text())
    course = Course(Path(settings['source_map']))
    if not settings['track1_stage_key'].startswith(course.key+'/'):
        raise SystemExit('Map changed after preparing speed settings. Restart the launcher.')
    # The existing speed node requires a matching heartbeat. Losing this
    # process or the sensor inputs leaves a zero request.
    stack = subprocess.Popen(sys.argv[1:])
    try:
        try:
            return stack.wait(timeout=.5)
        except subprocess.TimeoutExpired:
            pass
        rclpy.init(args=[])
        node = rclpy.create_node('track1_rviz_speed')
        try:
            if 'steering_trial_ratio' in settings:
                from steering_trial import verify
                verify(node, stack, settings['steering_trial_ratio'])
            run(node, course, settings, stack)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if stack.poll() is None:
            stack.send_signal(signal.SIGINT)
            stack.wait()
    return stack.returncode


if __name__ == '__main__':
    sys.exit(main())
