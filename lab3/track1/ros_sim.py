"""Autoware corridor rehearsal in an isolated localhost ROS domain."""
import argparse
import csv
from functools import partial
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import yaml

from bench import DWELL, STOPPED, assess, clearance, footprint, save_results
from course import BOX_SIZE, BOX_X, BOX_Y, END, PARK_BOX, PARK_GOAL, write_map
from marked_bench import assess_marked
from map_dir import map_directory
from autosdv_lab3.route import AdApi, Leg
from planning_params import (
    write_behavior_params, write_cornering_params, write_map_loader_params, write_optimizer_params,
    write_smoother_params,
)

ROOT = Path(__file__).resolve().parents[2]
OBJECTS = '/track1/sim/objects'
FOLLOWER = '/control/trajectory_follower/control_cmd'
GATE = '/control/command/control_cmd'
TRAJECTORY = '/planning/trajectory'


def parameter_call(node, remote, service, method, request):
    import rclpy
    client = node.create_client(service, remote + '/' + method)
    try:
        if client.wait_for_service(timeout_sec=10.):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.)
            if future.done() and future.result() is not None:
                return future.result()
        raise RuntimeError(f'{remote}/{method} did not respond')
    finally:
        node.destroy_client(client)


def use_simulator_clock(node, remote):
    """Some desktop launches load components with different clocks than their container."""
    from rcl_interfaces.srv import GetParameters, SetParameters
    from rclpy.parameter import Parameter

    call = partial(parameter_call, node, remote)
    get = GetParameters.Request(names=['use_sim_time'])
    if call(GetParameters, 'get_parameters', get).values[0].bool_value:
        print(f'{remote}: use_sim_time=true', flush=True)
        return
    param = Parameter('use_sim_time', value=True).to_parameter_msg()
    result = call(SetParameters, 'set_parameters', SetParameters.Request(parameters=[param])).results[0]
    if not result.successful or not call(GetParameters, 'get_parameters', get).values[0].bool_value:
        raise RuntimeError(f'{remote} could not enable use_sim_time: {result.reason}')
    print(f'{remote}: use_sim_time changed from false to true', flush=True)


def verify_goal_planner(node, centerline_goals, forward_length, planning_hz=None):
    from rcl_interfaces.srv import GetParameters
    remote = '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner'
    names = ['launch_modules']
    if forward_length is not None:
        names.append('forward_path_length')
    if planning_hz is not None:
        names.append('planning_hz')
    response = parameter_call(node, remote, GetParameters, 'get_parameters', GetParameters.Request(names=names))
    modules = response.values[0].string_array_value
    enabled = 'autoware::behavior_path_planner::GoalPlannerModuleManager' in modules
    if not any(modules) or enabled == centerline_goals:
        raise RuntimeError(f'unexpected behavior planner launch_modules: {modules}')
    confirmation = f"Confirmed MTK GoalPlannerModuleManager {'enabled' if enabled else 'disabled'}"
    if forward_length is not None:
        actual = response.values[1].double_value
        if actual != forward_length:
            raise RuntimeError(f'expected forward_path_length={forward_length} m, got {actual} m')
        confirmation += f', forward_path_length={actual:g} m'
    if planning_hz is not None:
        actual = response.values[-1].double_value
        if actual != planning_hz:
            raise RuntimeError(f'expected planning_hz={planning_hz}, got {actual}')
        confirmation += f', planning_hz={actual:g}'
    print(confirmation, flush=True)


def settled_at_start(rows, start):
    """Require half a second of consecutive, stationary map poses after initialization."""
    if not rows:
        return False
    latest = previous = rows[-1][0]
    for t, x, y, yaw, speed, _ in reversed(rows):
        if (previous - t > .25 or speed >= STOPPED or math.hypot(x-start[0], y-start[1]) >= .2
                or math.cos(yaw-start[2]) < math.cos(math.radians(5))):
            return False
        if latest - t >= .5:
            return True
        previous = t
    return False


def stalled_outside_bay(rows, departed_at, bay, bay_yaw=0.):
    """Distinguish a stranded parking approach from a valid dwell or slow creep."""
    if not rows:
        return False
    end, x, y, yaw, speed, _ = rows[-1]
    if end - departed_at < 10. or speed >= STOPPED or clearance(footprint(x, y, yaw), bay, bay_yaw) >= 0.:
        return False
    previous = end
    for t, px, py, _, v, _ in reversed(rows):
        if t < departed_at or previous - t > .25 or v >= STOPPED or math.hypot(px-x, py-y) > .03:
            return False
        if end - t >= 10.:
            return True
        previous = t
    return False


def planner_crash(log_path):
    # play_launch can outlive either a single component or its entire ROS container.
    try:
        with log_path.open(errors='replace') as log:
            for line in log:
                if 'crashed for node' in line and "/behavior_path_planner'" in line:
                    return line.partition('crashed for node ')[2].strip()
                if line.startswith('*** SIGSEGV '):
                    return 'behavior_planning_container: SIGSEGV (see container stderr for the stack)'
    except FileNotFoundError:
        pass
    return None


def planner_stack(log_path):
    """Read the fatal thread's glog frames, excluding any subsequent shutdown trace."""
    frames = []
    pc = None
    try:
        with log_path.open(errors='replace') as log:
            for line in log:
                line = line.strip()
                if frames:
                    if line.startswith('@'):
                        frames.append(line)
                    else:
                        break
                elif line.startswith('PC:'):
                    pc = line
                elif line.startswith('*** SIGSEGV '):
                    frames = [pc, line] if pc else [line]
                else:
                    pc = None
    except FileNotFoundError:
        pass
    return frames


def drive(node, stack, rows, command_trace, planner_log, marked=None, plan_trace=None, field=False,
          emergency_events=None, planning_hz=None):
    from autoware_adapi_v1_msgs.msg import MrmState
    from autoware_control_msgs.msg import Control
    from autoware_vehicle_msgs.msg import VelocityReport
    from std_msgs.msg import Int32MultiArray
    from autoware_planning_msgs.msg import Trajectory
    from autoware_perception_msgs.msg import (
        ObjectClassification, PredictedObject, PredictedObjects, PredictedPath, Shape)
    from builtin_interfaces.msg import Duration
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from autoware_internal_planning_msgs.msg import VelocityLimit
    from autosdv_speed_limit.speed_limit import TOPIC, velocity_limit
    def as_pose(p):
        return p['x'], p['y'], p['yaw']

    bay_yaw = (marked or {}).get('course_yaw_rad', 0.)
    if marked:
        start = as_pose(marked['start_pose'])
        bays = [(as_pose(p), box) for p, box in zip(marked['parking_poses'],
                marked['parking_boxes_xmin_xmax_ymin_ymax'], strict=True)]
        if field:
            bays = []
        finish = as_pose(marked['goal_pose'])
        ox, oy = marked['temporary_obstacle_xy']
    else:
        start, bays, finish = (0., 0., 0.), [(PARK_GOAL, PARK_BOX)], END
        ox, oy = BOX_X, BOX_Y
    api = AdApi(node)
    latest = {}
    motor_pwm = feedback = None

    def record_pwm(msg):
        nonlocal motor_pwm
        if len(msg.data) == 2 and msg.data[0] == 0:
            motor_pwm = msg.data[1]

    def record_feedback(msg):
        nonlocal feedback
        feedback = msg.longitudinal_velocity

    telemetry_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Int32MultiArray, '/rc_sim/pwm', record_pwm, telemetry_qos)
    node.create_subscription(VelocityReport, '/vehicle/status/velocity_status', record_feedback, telemetry_qos)

    def record_command(topic, msg):
        stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        now = node.get_clock().now().nanoseconds * 1e-9
        latest[topic] = (stamp, msg.longitudinal.velocity)
        command_trace.writerow((now, topic, stamp, now - stamp, msg.longitudinal.velocity,
                                msg.longitudinal.acceleration, msg.lateral.steering_tire_angle,
                                motor_pwm, feedback))

    for topic in (FOLLOWER, GATE):
        node.create_subscription(Control, topic, partial(record_command, topic), 10)
    last_trajectory = None
    last_snapshot = None

    def trajectory_received(msg):
        nonlocal last_trajectory, last_snapshot
        if msg.points:
            last_trajectory = node.get_clock().now().nanoseconds * 1e-9
            if plan_trace is not None and (last_snapshot is None or last_trajectory - last_snapshot >= .5):
                last_snapshot = last_trajectory
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                plan_trace.writerows((last_snapshot, stamp, i, p.pose.position.x, p.pose.position.y,
                                      p.longitudinal_velocity_mps) for i, p in enumerate(msg.points))

    node.create_subscription(Trajectory, TRAJECTORY, trajectory_received,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    emergency_since = last_mrm = None

    def mrm_received(msg):
        nonlocal emergency_since, last_mrm
        now = node.get_clock().now().nanoseconds * 1e-9
        if msg.behavior == MrmState.EMERGENCY_STOP and msg.state in (
                MrmState.MRM_OPERATING, MrmState.MRM_SUCCEEDED, MrmState.MRM_FAILED):
            if emergency_since is None or last_mrm is None or now - last_mrm > 1.:
                emergency_since = now
                if emergency_events is not None:
                    emergency_events.append(now)
        else:
            emergency_since = None
        last_mrm = now

    node.create_subscription(MrmState, '/system/fail_safe/mrm_state', mrm_received, 10)
    objects = node.create_publisher(PredictedObjects, OBJECTS, 1)
    cap = node.create_publisher(VelocityLimit, TOPIC, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    box = PredictedObject()
    box.object_id.uuid = list(range(16))
    box.existence_probability = 1.
    box.classification = [ObjectClassification(label=ObjectClassification.UNKNOWN, probability=1.)]
    box.shape.type = Shape.BOUNDING_BOX
    box.shape.dimensions.x = box.shape.dimensions.y = box.shape.dimensions.z = BOX_SIZE
    pose = box.kinematics.initial_pose_with_covariance.pose
    pose.position.x, pose.position.y = ox, oy
    pose.position.z = (marked or {}).get('temporary_obstacle_ground_z', 0.) + BOX_SIZE/2
    pose.orientation.w = 1.
    box.kinematics.predicted_paths = [
        PredictedPath(path=[pose] * 6, time_step=Duration(sec=1), confidence=1.)]
    present = True
    stopped_since = None

    def tick():
        nonlocal present, stopped_since
        # Record each odometry stamp once.
        ego = api.pose()
        if ego is not None:
            stamp = api.odom.header.stamp
            t = stamp.sec + stamp.nanosec * 1e-9
            if not rows or t > rows[-1][0]:
                twist = api.odom.twist.twist.linear
                v = math.hypot(twist.x, twist.y)
                rows.append((t, *ego, v, present))
                if present:
                    body = footprint(*ego)
                    if marked:  # The marked corridor goes toward increasing map y.
                        gap = oy - BOX_SIZE/2 - max(py for _, py in body)
                    else:
                        gap = min(py for _, py in body) - (oy + BOX_SIZE/2)
                    waiting = abs(ego[0]-ox) < .6 and 0 < gap < (2.5 if field else 6.5) and v < STOPPED
                    stopped_since = (t if stopped_since is None else stopped_since) if waiting else None
                    if stopped_since is not None and t - stopped_since >= 2.0:
                        present = False
        msg = PredictedObjects()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.objects = [box] if present else []
        objects.publish(msg)
        # This publisher lives only on the isolated RC simulator's domain.
        cap.publish(velocity_limit(1.8 if field else 3.0 * 3.6))

    node.create_timer(.05, tick)

    next_log_check = 0.

    def wait(condition, timeout, what):
        def abort():
            nonlocal next_log_check
            now = time.monotonic()
            if now >= next_log_check:
                next_log_check = now + 1.
                crash = planner_crash(planner_log)
                if crash:
                    raise RuntimeError(f'{what}: {crash}, last map pose={api.pose()}')
            return stack.poll() is not None

        if not api.wait_for(condition, timeout, abort):
            status = stack.poll()
            reason = f'simulator exited with status {status}' if status is not None else f'timed out after {timeout:g} s'
            raise RuntimeError(f'{what}: {reason}, last map pose={api.pose()}')

    wait(lambda: api.loc_state == api.LocState.INITIALIZED and api.pose() is not None,
         300., 'initial localization')
    # Configure the actual nodes on this isolated simulation domain. The plant owns /clock.
    for remote in ('/control/trajectory_follower/controller_node_exe', '/control/vehicle_cmd_gate',
                   '/autosdv/actuator_node'):
        use_simulator_clock(node, remote)
    if marked and marked.get('dense_velocity_smoother_preview'):
        from rcl_interfaces.srv import GetParameters
        remote = '/planning/scenario_planning/velocity_smoother'
        names = ['sparse_min_interval_distance', 'sparse_resample_dt',
                 'post_sparse_min_interval_distance', 'post_sparse_resample_dt']
        dense_names = [name.replace('sparse_', 'dense_') for name in names]
        request = GetParameters.Request(names=names + dense_names)
        result = parameter_call(node, remote, GetParameters, 'get_parameters', request)
        values = [v.double_value for v in result.values]
        actual = values[:len(names)]
        if len(values) != 2 * len(names) or actual != values[len(names):] or not all(v > 0 for v in actual):
            raise RuntimeError(f'{remote}: unexpected preview sampling {dict(zip(names, actual))}')
        print(f'Confirmed MTK smoother preview sampling: optimization {actual[0]:g} m / {actual[1]:g} s, '
              f'output {actual[2]:g} m / {actual[3]:g} s', flush=True)
    if marked and 'sim_ki_speed' in marked:
        from rcl_interfaces.srv import GetParameters
        result = parameter_call(node, '/autosdv/actuator_node', GetParameters, 'get_parameters',
                                GetParameters.Request(names=['ki_speed']))
        actual = result.values[0].double_value
        if actual != marked['sim_ki_speed']:
            raise RuntimeError(f"expected sim actuator ki_speed={marked['sim_ki_speed']}, got {actual}")
        print(f'Confirmed MTK sim actuator ki_speed={actual:g}', flush=True)
    if marked and (marked.get('centerline_goals') is True or 'forward_path_length_m' in marked):
        verify_goal_planner(node, field or marked.get('centerline_goals') is True,
                            marked.get('forward_path_length_m'), planning_hz)
    if field:
        from rcl_interfaces.srv import GetParameters
        remote = '/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner'
        names = ['behavior_output_path_interval', 'stop_line.stop_duration_sec']
        result = parameter_call(node, remote, GetParameters, 'get_parameters', GetParameters.Request(names=names))
        spacing, duration = [val.double_value for val in result.values]
        if not 0 < spacing <= .10 or not duration >= marked['parking_dwell_s']:
            raise RuntimeError(f'Unexpected behavior velocity settings: spacing={spacing}, dwell={duration}')
    if marked and 'center_line_resolution_m' in marked:
        from rcl_interfaces.srv import GetParameters
        result = parameter_call(node, '/map/lanelet2_map_loader', GetParameters, 'get_parameters',
                                GetParameters.Request(names=['center_line_resolution']))
        actual = result.values[0].double_value
        if actual != marked['center_line_resolution_m']:
            raise RuntimeError(f"map center_line_resolution: expected {marked['center_line_resolution_m']} m, got {actual} m")
        print(f'Confirmed map center_line_resolution={actual:g} m', flush=True)
    if marked and 'optimizer_point_interval_m' in marked:
        from rcl_interfaces.srv import GetParameters
        remote = '/planning/scenario_planning/lane_driving/motion_planning/path_optimizer'
        names = ['mpt.common.delta_arc_length', 'common.output_delta_arc_length']
        result = parameter_call(node, remote, GetParameters, 'get_parameters', GetParameters.Request(names=names))
        spacing = marked['optimizer_point_interval_m']
        if [v.double_value for v in result.values] != [spacing, spacing]:
            raise RuntimeError(f'{remote}: expected optimizer and output spacing {spacing:g} m')
        print(f'Confirmed path optimizer point spacing={spacing:g} m', flush=True)
    rows.clear()
    wait(lambda: settled_at_start(rows, start), 30., f'stable position and heading at start {start}')
    print(f'Confirmed start from odometry: {api.pose()}', flush=True)
    for i, (goal, bay) in enumerate(bays + [(finish, None)]):
        name = f'parking {i+1}' if bay is not None else 'finish'
        print(f'Requesting {name}: {goal}', flush=True)
        ok, reason = api.set_route(Leg(goal, [], 0., []))
        if not ok:
            raise RuntimeError(f'{name} route refused: {reason}')
        ok, reason = api.engage_when_available(60.)
        if not ok:
            raise RuntimeError(f'{name} engage refused: {reason}')
        leg_start = api.pose()[:2]
        engaged_at = node.get_clock().now().nanoseconds * 1e-9
        departed_at = None
        fresh_gate = False

        def arrived():
            nonlocal departed_at, fresh_gate
            if api.arrived():
                return True
            now = node.get_clock().now().nanoseconds * 1e-9
            if not fresh_gate and GATE in latest:
                stamp, _ = latest[GATE]
                age = now - stamp
                if stamp >= engaged_at and abs(age) <= .5:
                    print(f'{name}: gate command stamp age={age:.3f} s', flush=True)
                    fresh_gate = True
                elif now - engaged_at >= 5. and abs(age) > 10.:
                    raise RuntimeError(f'{name}: command clock mismatch: sim={now:.3f} s, '
                                       f'gate stamp={stamp:.3f} s (see control.csv)')
            if departed_at is None and math.dist(api.pose()[:2], leg_start) > .1:
                print(f'{name}: odometry confirms departure', flush=True)
                departed_at = now
            if departed_at is not None:
                if (emergency_since is not None and now - max(emergency_since, departed_at) >= 10.
                        and now - last_mrm <= 1. and rows and rows[-1][4] < STOPPED):
                    raise RuntimeError(f'{name}: sustained Autoware emergency stop, last map pose={api.pose()}; '
                                       'see planning_validator_container/err and logging_diag_graph/err')
                last_update = max(departed_at, last_trajectory) if last_trajectory is not None else departed_at
                if now - last_update >= 5.:
                    raise RuntimeError(f'{name}: no fresh nonempty {TRAJECTORY} for {now-last_update:.1f} '
                                       f'simulated seconds, last map pose={api.pose()}')
                if bay is not None and stalled_outside_bay(rows, departed_at, bay, bay_yaw):
                    distance = math.dist(api.pose()[:2], goal[:2])
                    raise RuntimeError(f'{name}: stopped outside bay for 10 simulated seconds, '
                                       f'{distance:.2f} m from goal, last map pose={api.pose()}')
            elif now - engaged_at >= 15.:
                detail = []
                for topic in (FOLLOWER, GATE):
                    if topic in latest:
                        stamp, v = latest[topic]
                        detail.append(f'{topic}: stamp age={now-stamp:.3f} s, target={v:.3f} m/s')
                    else:
                        detail.append(f'{topic}: no message')
                raise RuntimeError(f'{name}: no departure in 15 simulated seconds; ' + ', '.join(detail))
            return False

        wait(arrived, 440. if field else 240., name)
        if bay is not None:
            # Dwell from fresh odometry, inside the marked bay for the whole interval.
            def dwelled():
                if not rows or rows[-1][0] - rows[0][0] < DWELL:
                    return False
                end = rows[-1][0]
                for t, x, y, yaw, speed, _ in reversed(rows):
                    if speed >= STOPPED or clearance(footprint(x, y, yaw), bay, bay_yaw) < 0:
                        return False
                    if end - t >= DWELL:
                        return True
                return False
            wait(dwelled, 30., 'stationary inside parking box')
        else:
            wait(lambda: rows and rows[-1][4] < STOPPED, 15., 'final standstill')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True, help='parent directory for a new run')
    ap.add_argument('--map', type=map_directory, help='draft, v2.1, v2.1-trial, v2.2, v3.0, v3.1, v3.2, v3.3, v3.4, v4.1, v4.2, v4.3 or an MTK map directory')
    ap.add_argument('--field', action='store_true', help='one through route, mapped stops and 0.50 m/s cap (requires --map)')
    ap.add_argument('--follow-line', action='store_true', help='check the authored line and slow tight bends (requires --field)')
    ap.add_argument('--planning-hz', type=int, choices=(10, 15), help='behavior path planner rate for a marked map')
    ap.add_argument('--rviz', action='store_true', help='show the route and simulated vehicle in RViz')
    ap.add_argument('--web-addr', default='127.0.0.1:8095', help='play_launch web listener inside this container')
    ap.add_argument('--domain', type=int, default=68, choices=range(1, 102), metavar='1..101')
    args = ap.parse_args()
    if args.field and not args.map:
        ap.error('--field requires --map')
    if args.follow_line and not args.field:
        ap.error('--follow-line requires --field and --map')
    if not shutil.which('play_launch'):
        ap.exit(2, 'play_launch is unavailable; source the built AutoSDV ROS environment.\n')
    import rclpy
    from autosdv_lab3.sim_lap import stop_group
    from rclpy.parameter import Parameter
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1')
    args.out.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='ros-', dir=args.out)).resolve()
    print(f'ROS run: {out}', flush=True)
    marked = None
    if args.map:
        track = args.map.resolve()
        if args.follow_line:
            from follow_line import prepare_map
            try:
                track = prepare_map(track, out / 'map')
            except ValueError as error:
                ap.error(str(error))
        marked = yaml.safe_load((track / 'track.yaml').read_text())
    else:
        track = out / 'map'
        write_map(track)
    defaults = ROOT / 'src/launcher/autosdv_launch/config/planning_rc/velocity_smoother.param.yaml'
    smoother = write_smoother_params(defaults, out, marked and marked.get('dense_velocity_smoother_preview'))
    launch_args = []
    if args.planning_hz and not (marked and 'forward_path_length_m' in marked):
        ap.error('--planning-hz requires --map with a behavior planning profile')
    if marked and 'sim_ki_speed' in marked:
        gain = marked['sim_ki_speed']
        if not math.isfinite(gain) or gain <= 0:
            ap.error('sim_ki_speed must be finite and positive')
        defaults = ROOT / 'src/sim/autosdv_rc_sim/config/actuator_rc_sim.param.yaml'
        actuator_params = yaml.safe_load(defaults.read_text())
        actuator_params['/**']['ros__parameters']['ki_speed'] = float(gain)
        actuator_file = out / defaults.name
        actuator_file.write_text(yaml.safe_dump(actuator_params))
        launch_args.append(f'rc_actuator_param_path:={actuator_file}')
    if marked and 'optimizer_point_interval_m' in marked:
        defaults = ROOT / 'src/launcher/autosdv_launch/config/planning_rc/path_optimizer.param.yaml'
        optimizer_file = write_optimizer_params(defaults, out, marked['optimizer_point_interval_m'])
        launch_args.append(f'rc_path_optimizer_param_path:={optimizer_file}')
    if marked and 'center_line_resolution_m' in marked:
        from ament_index_python.packages import get_package_share_directory
        defaults = Path(get_package_share_directory('autoware_launch')) / 'config/map/lanelet2_map_loader.param.yaml'
        loader_file = write_map_loader_params(defaults, out, marked['center_line_resolution_m'])
        launch_args.append(f'rc_lanelet2_loader_param_path:={loader_file}')
    if marked and 'forward_path_length_m' in marked:
        defaults = ROOT / 'src/launcher/autosdv_launch/config/planning_rc/behavior_path_planner.param.yaml'
        try:
            planner_file = write_behavior_params(defaults, out, float(marked['forward_path_length_m']),
                                                 args.planning_hz)
        except ValueError as error:
            ap.error(str(error))
        launch_args.append(f'rc_behavior_path_param_path:={planner_file}')
    if marked and marked.get('track1_cornering'):
        write_cornering_params(ROOT / 'src/launcher/autosdv_launch/config', out, follow_line=args.follow_line,
                               rc_avoidance=marked.get('rc_avoidance', False))
        launch_args.append(f'rc_corner_config_dir:={out}')
    if args.field:
        launch_args.extend(['real_time_factor:=0.65', 'lockstep_timeout:=8.0'])
    # No other simulation or car may receive this run's route, limit or object messages.
    rclpy.init()
    node = rclpy.create_node('track1_corridor_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
    rows = []
    emergency_events = []
    stack = None
    container_args = ['--container-mode', 'stock'] if args.map else []
    centerline_goals = args.field or bool(marked and marked.get('centerline_goals') is True)
    planner_log = out / 'play_log/latest/node/behavior_planning_container/err'
    try:
        time.sleep(2.)
        existing = {service for service, _ in node.get_service_names_and_types()}
        if '/api/routing/set_route_points' in existing or 'rc_sim_plant' in node.get_node_names():
            raise RuntimeError(f'ROS domain {args.domain} is in use; select a free domain')
        if args.map:
            print('Running the MTK map with stock ROS containers (planner and glog share a process)', flush=True)
        with (out / 'stack.log').open('w') as log:
            stack = subprocess.Popen([
                'play_launch', 'launch', *container_args, '--web-addr', args.web_addr, '--log-dir', str(out/'play_log'),
                'autosdv_rc_sim', 'rc_sim.launch.xml', f'rviz:={str(args.rviz).lower()}', 'planning_profile:=rc',
                f'track_dir:={track}', f'planning_input_objects_topic_name:={OBJECTS}',
                f'centerline_goals:={str(centerline_goals).lower()}',
                f'rc_velocity_smoother_param_path:={smoother}', *launch_args],
                cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            with (out / 'control.csv').open('w', newline='') as control_log, (out / 'trajectory.csv').open('w', newline='') as path_log:
                commands = csv.writer(control_log)
                commands.writerow(('sim_s', 'topic', 'command_stamp_s', 'stamp_age_s',
                                   'target_speed_mps', 'target_accel_mps2', 'steer_rad',
                                   'latest_motor_pwm', 'latest_feedback_mps'))
                plans = csv.writer(path_log)
                plans.writerow(('sim_s', 'trajectory_stamp_s', 'point', 'x', 'y', 'target_speed_mps'))
                drive(node, stack, rows, commands, planner_log, marked, plans, field=args.field,
                      emergency_events=emergency_events, planning_hz=args.planning_hz)
        if marked:
            report = assess_marked(rows, marked, track, field=args.field)
        else:
            report = assess(rows)
        report['passed'] = all(report['checks'].values())
    except (RuntimeError, OSError, ValueError, KeyboardInterrupt) as e:
        report = {'passed': False, 'error': str(e) or 'interrupted'}
        if args.field and len(rows) > 1 and isinstance(e, (RuntimeError, KeyboardInterrupt)):
            report.update(assess_marked(rows, marked, track, field=True))
        if planner_crash(planner_log):
            report['behavior_planning_stderr'] = str(planner_log.relative_to(out))
        if rows:
            t, x, y, yaw, speed, _ = rows[-1]
            report['last_odometry'] = dict(sim_s=t, x=x, y=y, yaw=yaw, speed_mps=speed)
    finally:
        if stack is not None:
            stop_group(stack)
        node.destroy_node()
        rclpy.try_shutdown()
    if args.map:
        report['container_mode'] = 'stock'
        report['field_through_route'] = args.field
        report['follow_line'] = args.follow_line
        report['emergency_stop_events_s'] = emergency_events
        if args.follow_line and 'checks' in report:
            report['checks']['no_emergency_stops'] = not emergency_events
            report['passed'] = report['passed'] and not emergency_events
        report['centerline_goals_requested'] = centerline_goals
    if 'behavior_planning_stderr' in report:
        frames = planner_stack(planner_log)
        if frames:
            report['planner_stack'] = frames
    report['model'] = 'Autoware RC planning simulator'
    save_results(out, rows, report)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
