"""Regression checks for the official mission's pass criteria and synthetic ROS map."""
import math
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from autosdv_lab3.route import nearest_on_polyline, point_in_polygon, read_lanelets
from autosdv_waypoint_lab.kinematic_bench import run
from autosdv_waypoint_lab.tracker_api import VehicleGeometry
from bench import MissionTracker, assess, clearance, footprint
from course import END, PARK_BOX, TURN_BOX, bench_path, write_map
from marked_bench import reference_centerline, sampled_centerline
import ros_sim
from ros_sim import planner_crash, planner_stack, settled_at_start


def test_live_launcher_uses_marked_geometry_and_lab3_car_settings(tmp_path):
    # Capture the real entry points' arguments without starting hardware.
    launcher = tmp_path / 'play_launch'
    launcher.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
    launcher.chmod(0o755)
    env = dict(os.environ, PATH=f'{tmp_path}:{os.environ["PATH"]}', TMPDIR=str(tmp_path), DISPLAY='')
    env.pop('FIELD_CAR', None)

    def arguments(script):
        text = subprocess.check_output([ros_sim.ROOT / script], cwd=tmp_path, env=env, text=True)
        lines = text.splitlines()
        index = lines.index('launch')
        assert lines[index + 1:index + 3] == ['autosdv_launch', 'autosdv.launch.yaml']
        return dict(arg.split(':=', 1) for arg in lines[index + 3:])

    baseline = arguments('lab3/run.sh')
    live = arguments('lab3/track1/run.sh')
    field = arguments('launch.sh')
    course = ros_sim.ROOT / 'lab3/maps/track1-marked-draft'
    assert Path(baseline.pop('map_path')) == ros_sim.ROOT / 'lab3/map'
    assert Path(live.pop('map_path')) == course
    loader = Path(live.pop('lanelet2_map_loader_param_path'))
    geometry = Path(live.pop('rc_path_config_dir'))
    assert Path(live.pop('rc_corner_config_dir')) == geometry
    assert live.pop('vehicle_id') == 'car_b' and baseline.pop('vehicle_id') == 'car_c'
    assert live == baseline and live['pose_source'] == 'cuda_ndt'
    assert live['use_speed_limit'] == 'true'
    field_params = Path(field['rc_corner_config_dir'])
    assert field['vehicle_id'] == 'car_c' and field['pose_source'] == 'cuda_ndt'
    assert Path(field['map_path']) == course and field['planning_profile'] == 'rc'
    assert field['use_sim_time'] == 'false' and field['use_speed_limit'] == 'true'
    assert yaml.safe_load(Path(field['speed_limit_config']).read_text())['max_speed_kmh'] == 1.8
    assert Path(field['lanelet2_map_loader_param_path']) == field_params / loader.name
    assert Path(field['rc_path_config_dir']) == field_params

    def params(path):
        return yaml.safe_load(path.read_text())['/**']['ros__parameters']

    track = yaml.safe_load((course / 'track.yaml').read_text())
    for path in geometry.glob('*.param.yaml'):
        assert params(field_params / path.name) == params(path)
    assert params(loader)['center_line_resolution'] == track['center_line_resolution_m']
    assert params(loader)['use_waypoints'] is False
    behavior = params(geometry / 'behavior_path_planner.param.yaml')
    assert behavior['forward_path_length'] == track['forward_path_length_m']
    optimizer = params(geometry / 'path_optimizer.param.yaml')
    assert optimizer['mpt']['common']['delta_arc_length'] == track['optimizer_point_interval_m']
    assert optimizer['mpt']['clearance']['soft_clearance_from_road'] == .03
    assert optimizer['mpt']['collision_free_constraints']['option']['hard_constraint']
    assert optimizer['mpt']['option']['steer_limit_constraint']
    assert optimizer['option']['enable_outside_drivable_area_stop']
    assert params(geometry / 'drivable_area_expansion.param.yaml')['dynamic_expansion']['enabled'] is False
    assert params(geometry / 'mpc.param.yaml')['steer_rate_lim_dps_list_by_curvature'][-1] == 68.
    assert params(geometry / 'vehicle_cmd_gate.param.yaml')['nominal']['steer_rate_lim_for_steer_cmd'][0] == 1.2
    smoother = params(geometry / 'velocity_smoother.param.yaml')
    assert smoother['sparse_min_interval_distance'] == smoother['dense_min_interval_distance']


@pytest.mark.parametrize('dense_preview', [True, False])
def test_velocity_smoother_preview_for_meter_radius_turn(tmp_path, dense_preview):
    defaults = ros_sim.ROOT / 'src/launcher/autosdv_launch/config/planning_rc/velocity_smoother.param.yaml'
    path = ros_sim.write_smoother_params(defaults, tmp_path, dense_preview)
    params = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    # At the recorded approach speed, Autoware takes the larger of the
    # distance floor and speed times the sampling period at each stage.
    intervals = [max(params[f'{prefix}sparse_min_interval_distance'],
                     .53 * params[f'{prefix}sparse_resample_dt']) for prefix in ('', 'post_')]
    assert intervals == pytest.approx([.106, .10] if dense_preview else [.5, 1.])


def test_optimizer_override_keeps_constraints_and_covers_mtk_horizon(tmp_path):
    defaults = ros_sim.ROOT / 'src/launcher/autosdv_launch/config/planning_rc/path_optimizer.param.yaml'
    original = yaml.safe_load(defaults.read_text())
    settings = original['/**']['ros__parameters']
    result = ros_sim.write_optimizer_params(defaults, tmp_path, .25)
    settings['mpt']['common']['delta_arc_length'] = .25
    settings['common']['output_delta_arc_length'] = .25
    assert yaml.safe_load(result.read_text()) == original
    span = (settings['mpt']['common']['num_points'] - 1) * .25
    assert span >= 16. + settings['common']['output_backward_traj_length']


def test_map_sampling_override_preserves_other_loader_parameters(tmp_path):
    defaults = tmp_path / 'stock.yaml'
    original = {'/**': {'ros__parameters': {'center_line_resolution': 5., 'use_waypoints': True,
                                           'lanelet2_map_path': '$(var lanelet2_map_path)'}}}
    defaults.write_text(yaml.safe_dump(original))
    override = ros_sim.write_map_loader_params(defaults, tmp_path, .1)
    assert yaml.safe_load(defaults.read_text()) == original
    original['/**']['ros__parameters']['center_line_resolution'] = .1
    assert yaml.safe_load(override.read_text()) == original


def test_meter_radius_turn_retains_apex_at_rc_sampling_interval():
    angles = np.linspace(0., math.pi, 34)
    unit = np.column_stack([np.cos(angles), np.sin(angles)])
    outer, inner = 1.28 * unit, .64 * unit
    coarse = sampled_centerline(outer, inner, 5.)
    fine = sampled_centerline(outer, inner, .1)
    assert len(coarse) == 2
    assert max(fine[:, 1]) == pytest.approx(.96, abs=.003)


@pytest.mark.parametrize('centerline,requested,enabled,actual,accepted', [
    (False, 16., True, 16., True), (False, 16., True, 300., False),
    (False, 16., False, 16., False), (True, None, False, None, True),
    (True, None, True, None, False)])
def test_goal_planner_and_horizon_readback(monkeypatch, centerline, requested, enabled, actual, accepted):
    srv = SimpleNamespace(GetParameters=SimpleNamespace(Request=SimpleNamespace))
    monkeypatch.setitem(sys.modules, 'rcl_interfaces.srv', srv)
    def get_modules(node, remote, service, method, request):
        assert remote.endswith('/behavior_planning/behavior_path_planner')
        assert method == 'get_parameters'
        assert request.names == (['launch_modules', 'forward_path_length'] if requested else ['launch_modules'])
        modules = ['autoware::behavior_path_planner::StaticObstacleAvoidanceModuleManager']
        if enabled:
            modules.append('autoware::behavior_path_planner::GoalPlannerModuleManager')
        return SimpleNamespace(values=[SimpleNamespace(string_array_value=modules), SimpleNamespace(double_value=actual)])
    monkeypatch.setattr(ros_sim, 'parameter_call', get_modules)
    if accepted:
        ros_sim.verify_goal_planner(None, centerline, requested)
    else:
        with pytest.raises(RuntimeError):
            ros_sim.verify_goal_planner(None, centerline, requested)


@pytest.fixture
def marked_track():
    return yaml.safe_load((ros_sim.ROOT / 'lab3/maps/track1-marked-draft/track.yaml').read_text())


def test_marked_parking_targets_fit_assigned_lanelets(marked_track):
    lanes = read_lanelets(ros_sim.ROOT / 'lab3/maps/track1-marked-draft/lanelet2_map.osm')
    bays = marked_track['parking_boxes_xmin_xmax_ymin_ymax']
    for lane_id, pose, bay in zip((2113, 2157), marked_track['parking_poses'], bays, strict=True):
        lane = lanes[lane_id]
        xmin, xmax, ymin, ymax = bay
        assert all(point_in_polygon(x, y, lane.polygon) for x in (xmin, xmax) for y in (ymin, ymax))
        body = footprint(**pose)
        assert clearance(body, bay) > 0
        center = reference_centerline(lane, marked_track['center_line_resolution_m'])
        goal = np.array([[pose['x'], pose['y']]])
        assert np.linalg.norm(nearest_on_polyline(goal, center) - goal) < .01
        i = np.linalg.norm(center - goal, axis=1).argmin()
        direction = center[i+1] - center[i-1]
        heading = [math.cos(pose['yaw']), math.sin(pose['yaw'])]
        assert np.dot(heading, direction) / np.linalg.norm(direction) > .99


def test_marked_reference_fits_lanelets_and_field_steering_limits():
    # Use the published centerline ways and the car's body dimensions. A direct
    # chord across successive bays or the elevator entrance must fail this check.
    lanes = read_lanelets(ros_sim.ROOT / 'lab3/maps/track1-marked-draft/lanelet2_map.osm')
    order = (2106, 2113, 2150, 2136, 2157, 2177, 2170, 2222, 2215, 2248, 2331,
             2345, 2338, 2306, 2255, 2355, 2352, 2368, 2365, 2371, 2087, 2090, 2093)
    chain = [lanes[k] for k in order]
    # The final straight uses the ordinary boundary-derived centerline.
    curves = [lane.mapped_centerline[:, :2] if lane.mapped_centerline is not None
              else reference_centerline(lane, .10) for lane in chain]
    for i, (prev, cur) in enumerate(zip(chain, chain[1:])):
        assert cur.follows(prev)
        np.testing.assert_allclose(curves[i][-1], curves[i+1][0], atol=.0001)
    points = np.vstack([curve[:-1] for curve in curves] + [curves[-1][-1:]])
    steps = np.diff(points, axis=0)
    ds = np.linalg.norm(steps, axis=1)
    curvature = 2 * np.cross(steps[:-1], steps[1:]) / (
        ds[:-1] * ds[1:] * np.linalg.norm(points[2:] - points[:-2], axis=1))
    vehicle = VehicleGeometry()
    steer = np.arctan(vehicle.wheel_base * curvature)
    assert np.abs(steer).max() <= vehicle.max_steer_angle
    rate_at_field_speed = np.rad2deg(abs(np.diff(steer))) * .5 / ds[1:-1]
    assert rate_at_field_speed.max() < 30.

    # Test complete body edges against contiguous lanelets at every sampled pose.
    centers = [reference_centerline(lane, .05)[:-1] for lane in chain]
    reference = np.vstack(centers)
    dx, dy = np.gradient(reference, axis=0).T
    yaw = np.arctan2(dy, dx)
    owner = np.repeat(np.arange(len(chain)), [len(c) for c in centers])
    for i in range(len(chain)):
        use = (owner == i)
        use[:10] = use[-10:] = False   # open ends of this portion of the route
        rect = np.array([footprint(x, y, a) for (x, y), a in zip(reference[use], yaw[use])])
        rect = rect[:, [0, 1, 3, 2, 0]]
        edges = rect[:, :-1, None] + np.diff(rect, axis=1)[:, :, None] * np.linspace(0, 1, 9)[None, None, :, None]
        polygons = [lane.polygon for lane in chain[max(0, i-2):i+3]]
        assert all(any(point_in_polygon(x, y, poly) for poly in polygons)
                   for x, y in edges.reshape(-1, 2)), f'footprint crosses the road edge near {order[i]}'


def test_parking_stall_requires_continuous_stationary_odometry_outside_bay(marked_track):
    bay = marked_track['parking_boxes_xmin_xmax_ymin_ymax'][1]
    pose = marked_track['parking_poses'][1]
    rows = [(i/10, -14.79, 1.36, 2.72, 0., True) for i in range(101)]
    assert ros_sim.stalled_outside_bay(rows, 0., bay)
    assert not ros_sim.stalled_outside_bay(rows, 1., bay)
    assert not ros_sim.stalled_outside_bay(rows[:20] + rows[30:], 0., bay)
    assert not ros_sim.stalled_outside_bay([(t, pose['x'], pose['y'], pose['yaw'], v, present)
                                           for t, _, _, _, v, present in rows], 0., bay)


def test_isolated_planner_crash_with_launcher_still_running(tmp_path):
    log = tmp_path / 'err'
    name = '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner'
    failure = f"'{name}': killed by signal 11 (Segmentation fault)"
    assert planner_crash(log) is None
    log.write_text(f"[INFO] Spawned isolated child PID 16506 for node '{name}' (id 2)\n"
                   "[ERROR] Child PID 16526 crashed for node '/other': killed by signal 11\n")
    assert planner_crash(log) is None
    with log.open('a') as stream:
        stream.write(f'[ERROR] Child PID 16506 crashed for node {failure}\n')
    assert planner_crash(log) == failure


def test_stock_container_records_faulting_thread_only(tmp_path):
    log = tmp_path / 'err'
    term = '*** SIGTERM (@0x12) received by PID 123; stack trace: ***\n    @ 0x20 shutdown'
    log.write_text(term)
    assert planner_crash(log) is None
    assert planner_stack(log) == []
    fault = '*** SIGSEGV (@0x0) received by PID 123; stack trace: ***'
    log.write_text(f'PC: @ 0x10\n{fault}\n    @ 0x10 planner_frame\n{term}\n')
    assert 'SIGSEGV' in planner_crash(log)
    assert planner_stack(log) == ['PC: @ 0x10', fault, '@ 0x10 planner_frame']


def test_route_waits_for_fresh_stationary_odometry_at_the_track_heading():
    start = (2.5, .32, math.pi)
    def sample(t, pose=start):
        return (t, *pose, 0., True)

    # The reported run spawned at the correct pose, then reset to the origin.
    rows = [sample(1.38), sample(1.44, (0., 0., 0.))]
    assert not settled_at_start(rows[:1], start)
    assert not settled_at_start(rows, start)
    wrong_heading = [sample(i / 10, (2.5, .32, 0.)) for i in range(7)]
    assert not settled_at_start(wrong_heading, start)
    assert not settled_at_start([sample(2.), sample(3.)], start)
    rows.extend(sample(2. + i / 10, (2.5, .32, -math.pi)) for i in range(7))
    assert settled_at_start(rows, start)


@pytest.fixture(scope='module')
def trace():
    vehicle = VehicleGeometry()
    tracker = MissionTracker(vehicle, keep_obstacle=False)
    result = run(tracker, bench_path(), (0., 0., 0.), vehicle)
    assert result.finished and not result.faults
    return np.array(list(zip(result.t, result.x, result.y, result.yaw,
                             result.speed, tracker.presence, strict=True)))


def test_single_round(trace):
    assert all(assess(trace)['checks'].values())


def test_speed_peak_alone_is_insufficient(trace):
    rows = trace.copy()
    peaks = np.flatnonzero(rows[:, 4] > 2.9)
    rows[peaks[1:], 4] = 2.8
    assert not assess(rows)['checks']['bump_and_speed_hold']


def test_uturn_body_leaves_box(trace):
    rows = trace.copy()
    apex = rows[:, 2].argmax()
    rows[apex, 2] = TURN_BOX[3] + .05
    assert not assess(rows)['checks']['uturn_in_box']


def test_parked_axle_but_body_outside(trace):
    rows = trace.copy()
    parked = (rows[:, 1] > 8) & (rows[:, 1] < 12) & (rows[:, 4] < .04)
    rows[parked, 2] = PARK_BOX[3] - .01
    assert not assess(rows)['checks']['park_wait_and_depart']


def test_trace_ends_before_obstacle_pass(trace):
    rows = trace[trace[:, 5] != 0]
    checks = assess(rows)['checks']
    assert not checks['stop_wait_and_continue']
    assert not checks['finish_stopped']


def test_gap_cannot_count_as_hold(trace):
    rows = trace[~((trace[:, 4] > 2.95) & (trace[:, 1] > 8) & (trace[:, 1] < 10))]
    assert not assess(rows)['checks']['continuous_odometry']


def test_exported_ros_route(tmp_path):
    write_map(tmp_path)
    lanes = list(read_lanelets(str(tmp_path/'lanelet2_map.osm')).values())
    for before, after in zip(lanes, lanes[1:]):
        assert after.follows(before)
    assert [float(l.tags['speed_limit']) for l in lanes] == [3.6]*(len(lanes)-1) + [10.8]
    assert math.dist(lanes[-1].centre[-1, :2], END[:2]) == pytest.approx(1.)


def test_export_preserves_an_existing_survey_map(tmp_path):
    source = tmp_path / 'pointcloud_map.pcd'
    source.write_bytes(b'survey')
    with pytest.raises(ValueError, match='fresh'):
        write_map(tmp_path)
    assert source.read_bytes() == b'survey'
