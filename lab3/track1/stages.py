"""Grant one stage at a time on one Autoware route. No engagement or actuator commands."""
import argparse
import json
import math
from pathlib import Path
import select
import sys
import termios

import yaml

from autosdv_speed_limit.speed_limit import STAGE_REQUEST, TOPIC, SELECTED_TOPIC
from map_dir import map_directory
from stage_course import Course, Governor, STATUS_TOPIC, STOPPED
from field_config import CARS, DEFAULT_CONFIG, configured_map, load_config, select_car, select_serial
from imu_check import verify
from path_clear import subscribe


def timestamp(stamp):
    return stamp.sec + stamp.nanosec*1e-9


def pose_xy_yaw(pose):
    q = pose.orientation
    return (pose.position.x, pose.position.y,
            math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))


def healthy(now, odom, wheel, ndt):
    for name, msg, limit in [('odometry', odom, .25), ('wheel speed', wheel, .30), ('NDT', ndt, .50)]:
        if msg is None or not -.05 <= now-timestamp(msg.header.stamp) <= limit:
            raise ValueError(f'{name} missing or stale')
    x, y, yaw = pose_xy_yaw(odom.pose.pose)
    nx, ny, nyaw = pose_xy_yaw(ndt.pose.pose)
    speed = wheel.longitudinal_velocity
    if odom.header.frame_id != 'map' or ndt.header.frame_id != 'map':
        raise ValueError('expected map-frame localization')
    if not all(math.isfinite(v) for v in (x, y, yaw, nx, ny, nyaw, speed, odom.twist.twist.angular.z)):
        raise ValueError('invalid localization or wheel report')
    delay = abs(timestamp(odom.header.stamp)-timestamp(ndt.header.stamp))
    if math.dist((x, y), (nx, ny)) > .35+abs(speed)*delay or math.cos(yaw-nyaw) < math.cos(.45):
        raise ValueError('NDT and odometry disagree')
    if abs(speed) < STOPPED and abs(odom.twist.twist.angular.z) > .12:
        raise ValueError('stationary heading rotating')
    return x, y, yaw, speed


def run(node, course, governor, margin):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from autoware_adapi_v1_msgs.msg import MrmState
    from autoware_internal_planning_msgs.msg import VelocityLimit
    from autoware_planning_msgs.msg import LaneletRoute
    from autoware_vehicle_msgs.msg import VelocityReport
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import String
    from autosdv_lab3.route import AdApi

    api = AdApi(node)
    guard = subscribe(node, margin)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latest = {}
    for key, typ, name, qos in [
            ('wheel', VelocityReport, '/vehicle/status/velocity_status', qos_profile_sensor_data),
            ('ndt', PoseWithCovarianceStamped, '/localization/pose_estimator/pose_with_covariance',
             qos_profile_sensor_data),
            ('mrm', MrmState, '/api/fail_safe/mrm_state', latched),
            ('route', LaneletRoute, '/planning/mission_planning/route', latched),
            ('default', VelocityLimit, TOPIC, latched),
            ('selected', VelocityLimit, SELECTED_TOPIC, qos_profile_sensor_data)]:
        node.create_subscription(typ, name, lambda m, k=key: latest.update({k: m}), qos)
    request = node.create_publisher(VelocityLimit, STAGE_REQUEST, 1)
    status = node.create_publisher(String, STATUS_TOPIC, 10)
    goal = course.goal[governor.through]
    gx, gy, gz, gyaw = course.pose(goal)
    print(f'Target stage {governor.through} at ({gx:.3f}, {gy:.3f}), yaw {gyaw:.3f} rad')
    print('Initialize in RViz with the car stationary. Clear any old route. Leave Auto off.')
    previous = None
    started = engaged = prompted = False
    last_print = next_tick = 0.
    expected = None
    anchor = over_limit = None

    def send(value, event='sample'):
        msg = VelocityLimit()
        msg.stamp = node.get_clock().now().to_msg()
        msg.sender, msg.max_velocity = governor.key, float(value)
        request.publish(msg)
        status.publish(String(data=json.dumps(dict(stamp=timestamp(msg.stamp), key=course.key,
            mode='staged', scan=guard.state, stage=governor.stage, through=governor.through, waiting=governor.waiting,
            phase=governor.phase, event=event, s=previous, limit_mps=value,
            max_speed_mps=governor.max_speed, peak_mps=governor.peak,
            target_average_mps=governor.target_average, average_mps=governor.average))))

    def set_route(s):
        nonlocal expected
        req = api._types['set'].Request()
        req.header.frame_id = 'map'
        req.header.stamp = node.get_clock().now().to_msg()
        req.goal.position.x, req.goal.position.y, req.goal.position.z = gx, gy, gz
        req.goal.orientation.z, req.goal.orientation.w = math.sin(gyaw/2), math.cos(gyaw/2)
        latest.pop('route', None)
        ok, reason = api.call('set', req)
        if not ok or not api.wait_for(lambda: api.route_state == api.RouteState.SET and 'route' in latest, 5.):
            raise RuntimeError(f'route unavailable ({reason})')
        expected = [k for i, k in enumerate(course.ids) if course.starts[i] <= goal and
                    (i+1 == len(course.ids) or course.starts[i+1] > s)]

    def check(t):
        if api.loc_state != api.LocState.INITIALIZED:
            raise ValueError('waiting for localization')
        if 'mrm' not in latest or latest['mrm'].state != MrmState.NORMAL:
            raise ValueError('MRM state missing or abnormal')
        if api.op is None:
            raise ValueError('waiting for operation mode')
        if not started and (api.route_state != api.RouteState.UNSET or api.autonomous()):
            raise ValueError('clear route and leave Auto off before the first permission')
        default = latest.get('default')
        if (default is None or default.sender != governor.key or not -.05 <= t-timestamp(default.stamp) < .30
                or node.count_publishers(TOPIC) != 1 or node.count_publishers(STAGE_REQUEST) != 1):
            raise ValueError('need one matching --staged launch and one stages terminal')
        selected = latest.get('selected')
        if selected is None or not math.isfinite(selected.max_velocity):
            raise ValueError('waiting for Autoware velocity selector')
        if started:
            route = latest['route']
            ids = [int(seg.preferred_primitive.id) for seg in route.segments]
            if (api.route_state != api.RouteState.SET or ids != expected or
                    math.hypot(route.goal_pose.position.x-gx, route.goal_pose.position.y-gy) > .20):
                raise ValueError('active route or goal differs from request')
        return healthy(t, api.odom, latest.get('wheel'), latest.get('ndt'))

    try:
        while rclpy.ok():
            api.spin(.01)
            t = node.get_clock().now().nanoseconds*1e-9
            if t < next_tick:
                continue
            if started and t-next_tick > .25:
                raise RuntimeError('stage loop stalled')
            next_tick = t+.045
            if started and api.route_state == api.RouteState.ARRIVED:
                print('Autoware reports arrival. Holding zero.')
                send(0., 'arrived')
                return
            try:
                x, y, yaw, v = check(t)
                s, dist = course.project(x, y, yaw, previous, .55)
                if dist > .32 or (previous is not None and s < previous-.12):
                    raise ValueError('off route or moving backwards')
                if not started:
                    offset = s-course.gates[governor.stage]
                    if not (-1.2 <= offset <= 1.2 if governor.stage == 1 else -2.4 <= offset <= -.40):
                        raise ValueError(f'wrong start, {offset:+.2f} m from stage {governor.stage} entry')
                if abs(v) < STOPPED:
                    if anchor is None:
                        anchor = x, y, yaw
                    if math.dist(anchor[:2], (x, y)) > .12 or math.cos(yaw-anchor[2]) < math.cos(.12):
                        raise ValueError('localization drifting at standstill')
                else:
                    anchor = None
                if previous is not None and abs(s-previous) > .18+abs(v)*.16:
                    raise ValueError('pose jumped')
                previous = s
            except ValueError as exc:
                if started:
                    raise
                previous = anchor = governor.rest = None
                prompted = False
                if t-last_print > 2.:
                    print(exc, flush=True)
                    last_print = t
                continue
            auto = api.autonomous() and api.op.is_autoware_control_enabled and not api.op.is_in_transition
            if engaged and not auto:
                raise RuntimeError('Auto control lost')
            engaged |= started and auto
            if engaged and abs(v) > min(governor.max_speed, 1. if s < course.gates[4] else 3.)+1e-5:
                raise RuntimeError('measured speed above the configured run or segment ceiling')
            if engaged and abs(v) > course.limit(s)+.10:
                if over_limit is None:
                    over_limit = t
                elif t-over_limit >= .25:
                    raise RuntimeError('sustained overspeed for current lane')
            else:
                over_limit = None
            limit = governor.step(t, s, v)
            limit = guard.limit(t, course.obstacle_zone(s), v, limit, course.rc_avoidance)
            if guard.held:
                governor.phase = 'obstacle hold'
            elif guard.restart is not None and limit > 0.:
                governor.phase = 'obstacle restart'
            if not engaged and started and abs(v) >= STOPPED:
                raise RuntimeError('unexpected motion before engagement')
            event = 'sample'
            if governor.ready(t) and latest['selected'].max_velocity <= .001:
                if not prompted:
                    termios.tcflush(sys.stdin, termios.TCIFLUSH)
                    print(f'Stopped. Enter to permit stage {governor.waiting}, q to finish.', flush=True)
                    prompted = True
                if select.select([sys.stdin], [], [], 0)[0]:
                    line = sys.stdin.readline()
                    if not line or line.strip() == 'q':
                        return
                    if line == '\n':
                        if not started:
                            set_route(s)
                            started = True
                            next_tick = node.get_clock().now().nanoseconds*1e-9
                            print('Route set. Review it and engage Auto in RViz when ready.', flush=True)
                        governor.grant(t)
                        prompted = False
                        event = 'permission'
            else:
                prompted = False
            if t-last_print > .75 and not prompted:
                print(f'Stage {governor.stage} {governor.phase}  s={s:.2f}  wheel={v:.2f}  '
                      f'cap={limit:.3f}  selected={latest["selected"].max_velocity:.3f} m/s  '
                      f'Stage 4 peak={governor.peak:.3f} avg={governor.average:.3f} '
                      f'target={governor.target_average:.2f} m/s', flush=True)
                last_print = t
            send(limit, event)
    finally:
        if rclpy.ok():
            send(0., 'closed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--car', choices=CARS)
    parser.add_argument('--zed-serial', metavar='SN', help='expected Car C ZED serial at startup')
    parser.add_argument('--map', type=map_directory)
    parser.add_argument('--from-stage', type=int, choices=range(1, 5))
    parser.add_argument('--through', type=int, choices=range(1, 5))
    parser.add_argument('--write-config', type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        cfg = load_config(args.config)
        car = select_car(cfg, args.car)
        serial = select_serial(cfg, args.zed_serial, car)
        course = Course(args.map or configured_map(cfg))
        governor = Governor(course, args.from_stage or cfg.from_stage, args.through or cfg.through,
                            cfg.max_speed_mps, cfg.course_speed_mps, cfg.target_average_mps)
    except (ValueError, argparse.ArgumentTypeError) as exc:
        parser.error(str(exc))
    if args.write_config:
        with args.write_config.open('x') as f:
            yaml.safe_dump(dict(max_speed_kmh=governor.slow*3.6, track1_stage_key=governor.key,
                                max_speed_mps=governor.max_speed), f)
        return
    print(f'Stages {governor.stage} to {governor.through} | {governor.key} | ceiling {governor.max_speed:g} m/s')
    if not sys.stdin.isatty():
        parser.error('use an interactive terminal for permission')
    import rclpy
    rclpy.init()
    node = rclpy.create_node('track1_stages')
    try:
        verify(node, car=car, drive=True, serial=serial)
        run(node, course, governor, cfg.obstacle_stop_margin_m)
    except (ValueError, RuntimeError, KeyboardInterrupt) as exc:
        raise SystemExit(f'Staged run interrupted ({exc}). Check standstill and take manual control.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
