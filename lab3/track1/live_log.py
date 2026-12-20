"""Read-only Track 1 console, CSV samples and timestamped safety events."""
import argparse
from collections import deque
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import re
import tempfile

from watch_localization import Watch
from ndt_window import STATUS, TWIST
from field_config import CARS, DEFAULT_CONFIG, load_config, select_serial, serial_number

ESTIMATOR = '/localization/pose_estimator/'
FOLLOWER = '/control/trajectory_follower/'
FACTORS = '/planning/planning_factors/'
ADAPI = 'autoware_adapi_v1_msgs/'
DEBUG = 'autoware_internal_debug_msgs/'
# Key, topic, interface. Nothing here publishes commands or calls vehicle services.
TOPICS = [
    ('ndt_test', STATUS, 'std_msgs/String'),
    ('turn_status', '/track1/localization/status', 'std_msgs/String'),
    ('gyro_odom', TWIST, 'geometry_msgs/TwistWithCovarianceStamped'),
    ('zed_imu', '/sensing/camera/zedxm/imu/data', 'sensor_msgs/Imu'),
    ('corrected_imu', '/sensing/imu/imu_data', 'sensor_msgs/Imu'),
    ('mode', '/api/operation_mode/state', ADAPI+'OperationModeState'),
    ('route', '/api/routing/state', ADAPI+'RouteState'),
    ('init', '/api/localization/initialization_state', ADAPI+'LocalizationInitializationState'),
    ('mrm', '/api/fail_safe/mrm_state', ADAPI+'MrmState'),
    ('system_mrm', '/system/fail_safe/mrm_state', ADAPI+'MrmState'),
    ('request', '/api/fail_safe/mrm_request/list', ADAPI+'MrmRequestList'),
    ('hazard', '/system/emergency/hazard_status', 'autoware_system_msgs/HazardStatusStamped'),
    ('diagnostics', '/diagnostics', 'diagnostic_msgs/DiagnosticArray'),
    ('odom', '/localization/kinematic_state', 'nav_msgs/Odometry'),
    ('wheel', '/vehicle/status/velocity_status', 'autoware_vehicle_msgs/VelocityReport'),
    ('steer', '/vehicle/status/steering_status', 'autoware_vehicle_msgs/SteeringReport'),
    ('gear', '/vehicle/status/gear_status', 'autoware_vehicle_msgs/GearReport'),
    ('ndt', ESTIMATOR+'pose_with_covariance', 'geometry_msgs/PoseWithCovarianceStamped'),
    ('cloud', '/localization/util/downsample/pointcloud', 'sensor_msgs/PointCloud2'),
    ('iterations', ESTIMATOR+'iteration_num', DEBUG+'Int32Stamped'),
    ('score', ESTIMATOR+'nearest_voxel_transformation_likelihood', DEBUG+'Float32Stamped'),
    ('request_limit', '/track1/stages/limit', 'autoware_internal_planning_msgs/VelocityLimit'),
    ('default_limit', '/planning/scenario_planning/max_velocity_default', 'autoware_internal_planning_msgs/VelocityLimit'),
    ('selected_limit', '/planning/scenario_planning/max_velocity', 'autoware_internal_planning_msgs/VelocityLimit'),
    ('current_limit', '/planning/scenario_planning/current_max_velocity', 'autoware_internal_planning_msgs/VelocityLimit'),
    ('track1', '/track1/stages/status', 'std_msgs/String'),
    ('gate', '/control/command/control_cmd', 'autoware_control_msgs/Control'),
    ('follower', FOLLOWER+'control_cmd', 'autoware_control_msgs/Control'),
    ('prediction', FOLLOWER+'lateral/predicted_trajectory', 'autoware_planning_msgs/Trajectory'),
    ('plan', '/planning/trajectory', 'autoware_planning_msgs/Trajectory'),
    ('scenario', '/planning/scenario_planning/trajectory', 'autoware_planning_msgs/Trajectory'),
    ('factors', '/api/planning/velocity_factors', ADAPI+'VelocityFactorArray'),
    ('objects', '/perception/object_recognition/objects', 'autoware_perception_msgs/PredictedObjects'),
    ('rss', '/control/autonomous_emergency_braking/debug/rss_distance', 'tier4_debug_msgs/Float32Stamped'),
    ('planner', '/planning/planning_validator/validation_status', 'autoware_planning_validator/PlanningValidatorStatus'),
    ('controller', '/control/control_validator/validation_status', 'autoware_control_validator/ControlValidatorStatus'),
]
MODULES = ('stop_line', 'obstacle_stop', 'obstacle_slow_down', 'obstacle_cruise', 'goal_planner')
TOPICS += [(key, FACTORS+key, 'autoware_internal_planning_msgs/PlanningFactorArray') for key in MODULES]
LATCHED = {'mode', 'route', 'init', 'mrm', 'request', 'ndt_test'}


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw(pose):
    q = pose.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def yaw_gap(ndt, headings):
    """Signed NDT minus EKF yaw in degrees, at the scan stamp, across +/- pi."""
    def wrap(value):
        return math.atan2(math.sin(value), math.cos(value))

    t, _, _, angle = ndt
    for (a, p), (b, q) in zip(headings, list(headings)[1:]):
        if a <= t <= b and 0 < b-a <= .1:
            return math.degrees(wrap(angle-p-wrap(q-p)*(t-a)/(b-a)))
    return None


def label(msg, field, names):
    value = getattr(msg, field)
    return next((n for n in names.split() if getattr(msg, n, None) == value), str(value))


def path_stats(msg, pose):
    """Arc length, current target, signed lateral offset and first planned zero ahead."""
    points = msg.points
    xy = [(p.pose.position.x, p.pose.position.y) for p in points]
    length, best = 0., None
    arc = [0.]
    for i, (a, b) in enumerate(zip(xy, xy[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        ds = math.hypot(dx, dy)
        if pose and ds > 1e-6:
            x, y, heading = pose
            # The two elevator lanes nearly coincide, with opposing headings.
            if dx*math.cos(heading) + dy*math.sin(heading) > 0:
                px, py = x-a[0], y-a[1]
                f = min(1., max(0., (px*dx + py*dy)/(ds*ds)))
                dist = math.hypot(px-f*dx, py-f*dy)
                if best is None or dist < best[0]:
                    v = ((1-f)*points[i].longitudinal_velocity_mps
                         + f*points[i+1].longitudinal_velocity_mps)
                    best = dist, length+f*ds, v, (dx*py-dy*px)/ds
        length += ds
        arc.append(length)
    result = dict(points=len(points), length_m=length, target_mps=None, cross_track_m=None, stop_ahead_m=None)
    if best and best[0] < 1.:
        _, s, speed, error = best
        stop = next((max(0., u-s) for p, u in zip(points, arc)
                     if u >= s-.001 and abs(p.longitudinal_velocity_mps) < .001), None)
        result.update(target_mps=speed, cross_track_m=error, stop_ahead_m=stop)
    return result


def level(value):
    return int.from_bytes(value, 'little') if isinstance(value, bytes) else int(value)


def diagnostic(d):
    return ' '.join(f'{d.name} {d.message}'.split())


def specific_faults(diags):
    """Drop empty aggregate paths if the hazard report also names their children."""
    paths = {d.name for d in diags}
    return [diagnostic(d) for d in diags if d.message or not any(
        path.startswith(d.name+'/') for path in paths)]


def factors(msg):
    details = []
    for factor in msg.factors:
        if hasattr(factor, 'control_points'):
            how = label(factor, 'behavior', 'STOP SLOW_DOWN NONE SHIFT_LEFT SHIFT_RIGHT TURN_LEFT TURN_RIGHT')
            distances = [p.distance for p in factor.control_points]
            name = f'{factor.module} {how}'
        else:
            name = factor.behavior + ' ' + label(factor, 'status', 'APPROACHING STOPPED UNKNOWN')
            distances = [factor.distance]
        distances = [f'{d:.2f}m' for d in distances if math.isfinite(d) and abs(d) < 1e4]
        details.append(' '.join(' '.join([name, *distances, factor.detail]).split()))
    return ' | '.join(details) or 'none'


def validator(msg):
    fields = [key[9:] for key in msg.get_fields_and_field_types()
              if key.startswith('is_valid_') and not getattr(msg, key)]
    fields.extend(k for k in ('is_over_velocity', 'is_rolling_back', 'has_overrun_stop_point',
                              'will_overrun_stop_point') if getattr(msg, k, False))
    return ','.join(fields) or 'no flag'


class Monitor:
    def __init__(self, event, expected_zed=None):
        self.event = event
        self.expected_zed = expected_zed
        self.imu = {key: deque(maxlen=2048) for key in ('zed_imu', 'corrected_imu')}
        self.loc = Watch()
        self.headings = deque(maxlen=200)
        self.last = {}
        self.errors = {}
        self.previous = {}
        self.recent = {key: deque(maxlen=256) for key in ('ndt', 'plan', 'scenario', 'prediction')}
        self.now = None

    def advance(self, now):
        if self.now is not None and now < self.now-.01:
            self.__init__(self.event, self.expected_zed)
            self.event(dict(time_s=now, event='clock_reset'))
        self.now = now

    def get(self, key, ttl=1.):
        if key not in self.last:
            return None
        stamp, msg = self.last[key]
        return msg if key in LATCHED or -.1 <= self.now-stamp <= ttl else None

    def age(self, key):
        return self.now-self.last[key][0] if key in self.last else None

    def rate(self, key):
        times = self.recent[key]
        while times and times[0] < self.now-1.:
            times.popleft()
        return len(times) if key in self.last else None

    def change(self, key, state):
        if self.previous.get(key) != state:
            self.previous[key] = state
            self.event(dict(time_s=self.now, event=key, **state))

    def safety(self):
        source = 'system_mrm' if self.get('system_mrm') else 'mrm'
        mrm = self.get(source)
        hazard = self.get('hazard')
        req = self.get('request')
        status = hazard.status if hazard else None
        faults = specific_faults(status.diag_single_point_fault) if status else []
        latent = [diagnostic(f) for f in status.diag_latent_fault] if status else []
        errors = sorted(name for name, t in self.errors.values() if self.now-t <= 2.)
        senders = [f'{r.sender} (strategy {r.strategy})' for r in req.requests] if req else []
        state = label(mrm, 'state', 'NORMAL MRM_OPERATING MRM_SUCCEEDED MRM_FAILED UNKNOWN') if mrm else None
        evidence = None
        if state in ('MRM_OPERATING', 'MRM_SUCCEEDED', 'MRM_FAILED'):
            evidence = ' | '.join(senders + faults) or 'unknown'
        return dict(mrm_state=state, mrm_evidence=evidence,
                    mrm_behavior=label(mrm, 'behavior', 'NONE EMERGENCY_STOP COMFORTABLE_STOP PULL_OVER UNKNOWN') if mrm else None,
                    emergency=status.emergency if status else None,
                    single_point_faults=' | '.join(faults) if status else None,
                    latent_faults=' | '.join(latent) if status else None,
                    mrm_requests=' | '.join(senders) if req else None,
                    diagnostic_errors=' | '.join(errors) if self.get('diagnostics', 2.) else None)

    def receive(self, key, msg, now):
        self.advance(now)
        header = getattr(msg, 'header', msg)
        stamp = seconds(header.stamp) if hasattr(header, 'stamp') else now
        if key.endswith('_limit') and not stamp:
            stamp = now
        if key in self.recent:
            self.recent[key].append(now)
        if key == 'diagnostics':
            for item in msg.status:
                # The wrapper sets hardware_id from getCameraInformation() after open.
                # The configured parameter alone only tells us what was requested.
                match = re.search(r"^Stereolabs .*'zedxm' - S/N: ([1-9][0-9]*)$", getattr(item, 'hardware_id', ''))
                if match:
                    serial = int(match[1])
                    if 'zed_serial' in self.last and self.last['zed_serial'][1] != serial:
                        for stream, samples in self.imu.items():
                            samples.clear()
                            self.last.pop(stream, None)
                    self.last['zed_serial'] = stamp, serial
                    self.change('zed_camera', dict(serial=serial, expected=self.expected_zed))
                if level(item.level) >= 2:
                    self.errors[item.name] = diagnostic(item), stamp
                else:
                    self.errors.pop(item.name, None)
        elif key in self.imu:
            if key in self.last and self.last[key][1].header.frame_id != header.frame_id:
                self.imu[key].clear()
            if msg.angular_velocity_covariance[0] != -1 and math.isfinite(msg.angular_velocity.z):
                self.imu[key].append((stamp, math.degrees(msg.angular_velocity.z)))
            else:
                self.imu[key].clear()
        elif key in ('odom', 'ndt'):
            p = msg.pose.pose
            row = stamp, p.position.x, p.position.y
            if key == 'odom':
                self.loc.ekf.append(row)
                self.headings.append((stamp, yaw(p)))
            else:
                self.loc.ndt.append((*row, yaw(p)))
        elif key == 'wheel':
            self.loc.speed.append((stamp, msg.longitudinal_velocity))
        elif key == 'cloud':
            msg = msg.height * msg.width
            self.loc.cloud = stamp, msg
        elif key == 'iterations':
            self.loc.iterations = stamp, msg.data
        elif key == 'objects':
            msg = len(msg.objects)
        self.last[key] = stamp, msg
        if key == 'ndt_test':
            self.change('ndt_test', dict(status=msg.data))
        elif key in ('mrm', 'system_mrm', 'hazard', 'request', 'diagnostics'):
            self.change('safety', self.safety())
        elif key in (*MODULES, 'factors'):
            # Keep brief stop/avoidance changes even between regular CSV samples.
            state = [(f.module, f.behavior, f.detail) if hasattr(f, 'module')
                     else (f.behavior, f.status, f.detail) for f in msg.factors]
            self.change(key, dict(factors=state))

    def sample(self, now):
        self.advance(now)
        row = dict(time_s=now)
        for key in ('odom', 'ndt', 'wheel', 'plan', 'scenario', 'gate', 'prediction', 'hazard'):
            row[key+'_age_s'] = self.age(key)
        row['mrm_age_s'] = self.age('system_mrm' if self.get('system_mrm') else 'mrm')
        for key, field, names in [('mode', 'mode', 'AUTONOMOUS STOP LOCAL REMOTE UNKNOWN'),
                                  ('route', 'state', 'SET UNSET ARRIVED CHANGING UNKNOWN'),
                                  ('init', 'state', 'INITIALIZED INITIALIZING UNINITIALIZED UNKNOWN'),
                                  ('gear', 'report', 'DRIVE REVERSE PARK NEUTRAL NONE')]:
            msg = self.get(key)
            row[key] = label(msg, field, names) if msg else None
        mode = self.get('mode')
        row['auto_available'] = mode.is_autonomous_mode_available if mode else None
        row['control_enabled'] = mode.is_autoware_control_enabled if mode else None
        wheel, steer = self.get('wheel', .5), self.get('steer', .5)
        row['wheel_mps'] = wheel.longitudinal_velocity if wheel else None
        row['reported_steer_deg'] = math.degrees(steer.steering_tire_angle) if steer else None
        odom, ndt = self.get('odom', .5), self.get('ndt', .5)
        for prefix, msg in [('ekf', odom), ('ndt', ndt)]:
            pose = msg.pose.pose if msg else None
            for dim in 'xyz':
                row[f'{prefix}_{dim}_m'] = getattr(pose.position, dim) if pose else None
            row[prefix+'_yaw_deg'] = math.degrees(yaw(pose)) if pose else None
        row['yaw_rate_dps'] = math.degrees(odom.twist.twist.angular.z) if odom else None
        serial = self.get('zed_serial', 3.)
        row['zed_serial'] = serial
        row['zed_expected'] = self.expected_zed
        row['zed_match'] = (serial == self.expected_zed if serial and self.expected_zed else None)
        for key, readings in self.imu.items():
            imu = self.get(key, .5)
            values = [z for t, z in readings if -.1 <= now-t <= 3.] if imu else []
            row[key+'_frame'] = imu.header.frame_id if imu else None
            row[key+'_age_s'] = self.age(key)
            row[key+'_samples_3s'] = len(values)
            row[key+'_mean_z_dps'] = sum(values)/len(values) if values else None
            row[key+'_z_dps'] = values[-1] if values else None
        corrected = self.get('corrected_imu', .5)
        accel = (corrected.linear_acceleration
                 if corrected and corrected.linear_acceleration_covariance[0] != -1 else None)
        for axis in 'xyz':
            row['corrected_accel_'+axis+'_mps2'] = getattr(accel, axis) if accel else None
        row['ndt_ekf_m'] = self.loc.gap() if odom and ndt else None
        row['ndt_minus_ekf_deg'] = yaw_gap(self.loc.ndt[-1], self.headings) if odom and ndt else None
        twist = self.get('gyro_odom', .5)
        row['gyro_odom_dps'] = math.degrees(twist.twist.twist.angular.z) if twist else None
        test = self.get('ndt_test')
        row['ndt_test'] = test.data if test else None
        turn = self.get('turn_status', 1.2)
        row['turn_status'] = turn.data if turn else (
            'STALE localization status' if 'turn_status' in self.last else None)
        row['scan_points'] = self.get('cloud', .5)
        row['localization'] = self.loc.status(now)
        for name, key in [('ndt_iterations', 'iterations'), ('nvtl', 'score'), ('rss_m', 'rss')]:
            msg = self.get(key, .5)
            row[name] = msg.data if msg else None
        for key in ('request_limit', 'default_limit', 'selected_limit', 'current_limit'):
            msg = self.get(key, .5)
            row[key+'_mps'] = msg.max_velocity if msg else None
            row[key+'_sender'] = msg.sender if msg else None
        state = self.get('track1', .5)
        try:
            profile = json.loads(state.data) if state else {}
        except (TypeError, ValueError):
            profile = {}
        row['speed_phase'] = profile.get('phase')
        row['forward_scan'] = profile.get('scan')
        for key in ('gate', 'follower'):
            msg = self.get(key, .5)
            row[key+'_mps'] = msg.longitudinal.velocity if msg else None
            row[key+'_steer_deg'] = math.degrees(msg.lateral.steering_tire_angle) if msg else None
            row[key+'_accel_mps2'] = msg.longitudinal.acceleration if msg else None
        source = 'plan' if 'plan' in self.last else 'scenario'
        plan = self.get(source)
        ego = (row['ekf_x_m'], row['ekf_y_m'], yaw(odom.pose.pose)) if odom else None
        row['plan_source'] = ('validated' if source == 'plan' else 'scenario') if plan else None
        row['plan_hz'] = self.rate(source)
        row['ndt_hz'] = self.rate('ndt')
        row['mpc_hz'] = self.rate('prediction')
        stats = path_stats(plan, ego) if plan else {}
        for name in ('points', 'length_m', 'target_mps', 'cross_track_m', 'stop_ahead_m'):
            row['plan_'+name] = stats.get(name)
        pred = self.get('prediction', .5)
        row['mpc_points'] = len(pred.points) if pred else None
        row['mpc_arc_m'] = path_stats(pred, None)['length_m'] if pred and len(pred.points) >= 2 else None
        row['mpc_span_s'] = None
        if pred and len(pred.points) >= 2:
            duration = seconds(pred.points[-1].time_from_start) - seconds(pred.points[0].time_from_start)
            if duration > 0:
                row['mpc_span_s'] = duration
        row['tracked_objects'] = self.get('objects')
        for key in ('factors', *MODULES):
            msg = self.get(key)
            row[key] = factors(msg) if msg else None
        for key in ('planner', 'controller'):
            msg = self.get(key)
            row[key+'_flags'] = validator(msg) if msg else None
        row.update(self.safety())
        return row


def display(row):
    def field(name, digits=2):
        value = row.get(name)
        if value is None or value == '':
            return '-'
        return f'{value:.{digits}f}' if isinstance(value, float) else str(value)

    def line(names):
        return ' | '.join(f'{key} {field(key)}' for key in names
                          if row.get(key) not in (None, '', 'none', 'no flag')) or '-'

    def pose(key):
        return ' '.join(field(key+'_'+suffix) for suffix in ['x_m', 'y_m', 'yaw_deg'])

    evidence = row.get('mrm_evidence') or line(('mrm_requests', 'single_point_faults'))
    other = line(('latent_faults', 'diagnostic_errors'))
    identity = field('zed_serial')
    if row.get('zed_expected'):
        verdict = {True: 'match', False: 'MISMATCH', None: 'unverified'}[row['zed_match']]
        identity += f" expected={field('zed_expected')} {verdict}"
    gravity = ' '.join(field('corrected_accel_'+axis+'_mps2') for axis in 'xyz')
    return '\n'.join([
        f"[{row['time_s']:.2f}] {field('mode')} auto available={field('auto_available')} "
        f"route={field('route')} gear={field('gear')} wheel={field('wheel_mps')} m/s "
        f"steer report={field('reported_steer_deg', 1)} deg",
        f"  Pose x y yaw(deg)  EKF {pose('ekf')}  NDT {pose('ndt')}  init={field('init')}",
        f"  ZED S/N={identity}  gyro Z deg/s (3s mean)  camera={field('zed_imu_mean_z_dps', 3)} "
        f"corrected={field('corrected_imu_mean_z_dps', 3)}  corrected accel xyz={gravity} m/s²",
        f"  Gyro odom={field('gyro_odom_dps')} deg/s  NDT minus EKF={field('ndt_minus_ekf_deg', 1)} deg  "
        f"{row.get('turn_status') or row.get('ndt_test') or ''}",
        f"  NDT {field('ndt_hz')} Hz age={field('ndt_age_s')}s NVTL={field('nvtl')}  {field('localization')}",
        f"  Speed {field('speed_phase')} | request {field('request_limit_mps')} default {field('default_limit_mps')} "
        f"selected {field('selected_limit_mps')} smoother {field('current_limit_mps')} m/s "
        f"| forward scan {field('forward_scan')}",
        f"  Plan {field('plan_source')} {field('plan_hz')} Hz target={field('plan_target_mps')} m/s "
        f"lateral={field('plan_cross_track_m')}m zero ahead={field('plan_stop_ahead_m')}m",
        f"  MPC {field('mpc_hz')} Hz {field('mpc_points')} pts {field('mpc_arc_m')}m {field('mpc_span_s')}s  "
        f"follower -> gate (m/s, deg)  {field('follower_mps')} {field('follower_steer_deg', 1)}"
        f" -> {field('gate_mps')} {field('gate_steer_deg', 1)}",
        f"  Objects={field('tracked_objects')} AEB RSS={field('rss_m')}m  "
        + line(('factors', *MODULES, 'planner_flags', 'controller_flags'))[:350],
        f"  MRM {field('mrm_state')} {field('mrm_behavior')} emergency={field('emergency')} "
        f"evidence  {evidence[:360]}",
        f"  Other diagnostics  {other[:320]}",
    ])


def run(node, folder, hz, quiet, expected_zed=None):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    with (folder/'events.jsonl').open('x', buffering=1) as events, \
            (folder/'samples.csv').open('x', newline='', buffering=1) as samples:
        def event(data):
            events.write(json.dumps(data, ensure_ascii=False)+'\n')

        monitor = Monitor(event, expected_zed)
        writer = csv.DictWriter(samples, fieldnames=list(monitor.sample(now())))
        writer.writeheader()

        def report():
            row = monitor.sample(now())
            writer.writerow(row)
            if not quiet:
                print(display(row), flush=True)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, topic, typ in TOPICS:
            try:
                cls = get_message(typ.replace('/', '/msg/'))
            except (ImportError, AttributeError, ValueError) as exc:
                node.get_logger().warning(f'Cannot monitor {topic} ({exc})')
                event(dict(time_s=now(), event='missing_interface', topic=topic, error=str(exc)))
                continue
            qos = latched if key in LATCHED else qos_profile_sensor_data
            node.create_subscription(cls, topic, lambda msg, k=key: monitor.receive(k, msg, now()), qos)
        node.create_timer(1/hz, report)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, help='new log directory (default under lab3/bags)')
    parser.add_argument('--replay', action='store_true', help='use /clock for ROS simulation or replay')
    parser.add_argument('--hz', type=float, default=2., help='sample rate in Hz, 0.2 to 10, default 2')
    parser.add_argument('--quiet', action='store_true', help='write the files without printing each sample')
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--car', choices=CARS, help='select the expected live camera for this chassis')
    parser.add_argument('--zed-serial', type=serial_number, metavar='SN',
                        help='compare the opened ZED in /diagnostics with this serial (read-only)')
    args = parser.parse_args()
    if not args.replay:
        try:
            args.zed_serial = select_serial(load_config(args.config), args.zed_serial, args.car)
        except ValueError as exc:
            parser.error(str(exc))
    if not .2 <= args.hz <= 10:
        parser.error('--hz must be between 0.2 and 10')
    import rclpy
    from rclpy.parameter import Parameter

    if args.out:
        folder = args.out.resolve()
        try:
            folder.mkdir(parents=True)
        except OSError as exc:
            parser.error(str(exc))
    else:
        root = Path(__file__).resolve().parents[1]/'bags'
        root.mkdir(parents=True, exist_ok=True)
        folder = Path(tempfile.mkdtemp(prefix=datetime.now().strftime('live_%Y%m%d_%H%M%S_'), dir=root))
    print(f'Logging to {folder} (Ctrl+C to finish)', flush=True)
    rclpy.init()
    node = rclpy.create_node('track1_live_log', parameter_overrides=[Parameter('use_sim_time', value=args.replay)])
    try:
        run(node, folder, args.hz, args.quiet, args.zed_serial)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
