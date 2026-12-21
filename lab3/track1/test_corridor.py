"""Regression checks for the official mission's pass criteria and synthetic ROS map."""
import math
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from autosdv_lab3.route import nearest_on_polyline, point_in_polygon, read_lanelets
from autosdv_waypoint_lab.kinematic_bench import run
from autosdv_waypoint_lab.tracker_api import VehicleGeometry
from bench import MissionTracker, assess, clearance, footprint
from course import END, PARK_BOX, TURN_BOX, bench_path, write_map
from follow_line import checked_curvatures, prepare_map
from marked_bench import outside_road, reference_centerline, road_chain, sampled_centerline, turn_offsets
from watch_localization import Watch
import ros_sim
from ros_sim import planner_crash, planner_stack, settled_at_start


def test_live_launcher_uses_marked_geometry_and_lab3_car_settings(tmp_path):
    # Capture the real entry points' arguments without starting hardware.
    launcher = tmp_path / 'play_launch'
    launcher.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
    launcher.chmod(0o755)
    env = dict(os.environ, PATH=f'{tmp_path}:{os.environ["PATH"]}', TMPDIR=str(tmp_path), DISPLAY='')
    env.pop('FIELD_CAR', None)
    env.pop('FIELD_SPEED_CONFIG', None)

    def arguments(script, *args):
        text = subprocess.check_output([ros_sim.ROOT / script, *args], cwd=tmp_path, env=env, text=True)
        lines = text.splitlines()
        index = lines.index('launch')
        assert lines[index + 1:index + 3] == ['autosdv_launch', 'autosdv.launch.yaml']
        return dict(arg.split(':=', 1) for arg in lines[index + 3:])

    baseline = arguments('lab3/run.sh')
    live = arguments('lab3/track1/run.sh', '--map', 'draft')
    field = arguments('launch.sh', '--map', 'draft')
    course = ros_sim.ROOT / 'lab3/maps/track1-marked-draft'
    assert Path(baseline.pop('map_path')) == ros_sim.ROOT / 'lab3/map'
    assert Path(live.pop('map_path')) == course
    loader = Path(live.pop('lanelet2_map_loader_param_path'))
    geometry = Path(live.pop('rc_path_config_dir'))
    assert Path(live.pop('rc_corner_config_dir')) == geometry
    assert live.pop('vehicle_id') == baseline.pop('vehicle_id') == 'car_c'
    assert live.pop('centerline_goals') == 'true' and live.pop('use_sim_time') == 'false'
    assert yaml.safe_load(Path(live.pop('speed_limit_config')).read_text())['max_speed_kmh'] == 1.8
    baseline.pop('speed_limit_config')
    assert live == baseline and live['pose_source'] == 'cuda_ndt'
    assert live['use_speed_limit'] == 'true'
    field_params = Path(field['rc_corner_config_dir'])
    assert field['vehicle_id'] == 'car_c' and field['pose_source'] == 'cuda_ndt'
    assert field['centerline_goals'] == 'true'
    assert Path(field['map_path']) == course and field['planning_profile'] == 'rc'
    assert field['use_sim_time'] == 'false' and field['use_speed_limit'] == 'true'
    assert yaml.safe_load(Path(field['speed_limit_config']).read_text())['max_speed_kmh'] == 1.8
    assert Path(field['lanelet2_map_loader_param_path']) == field_params / loader.name
    assert Path(field['rc_path_config_dir']) == field_params
    alternate = tmp_path / 'alternate'
    alternate.mkdir()
    with pytest.raises(subprocess.CalledProcessError):
        arguments('launch.sh', '--map', 'alternate')
    for name in ('lanelet2_map.osm', 'pointcloud_map.pcd', 'map_projector_info.yaml', 'track.yaml'):
        (alternate / name).symlink_to(course / name)
    assert arguments('launch.sh', '--map', 'alternate')['map_path'] == str(alternate)
    for version in ('v2.1', 'v2.1-trial', 'v2.2', 'v3.0', 'v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'):
        selected = arguments('launch.sh', '--map', version, '--no-follow-line')
        assert Path(selected['map_path']) == course.parent / ('track1-' + version)
        assert selected['vehicle_id'] == 'car_c'
    with pytest.raises(subprocess.CalledProcessError):
        arguments('launch.sh', '--map', 'unknown')
    staged = arguments('launch.sh', '--map', 'v3.2', '--staged', '--follow-line')
    cfg = Path(staged['speed_limit_config'])
    assert cfg.name == 'track1_stages.yaml'
    from stage_course import Course, Governor
    settings = yaml.safe_load(cfg.read_text())
    assert settings['track1_stage_key'] == Governor(Course(ros_sim.map_directory('v3.2')), 1, 4).key
    assert settings['max_speed_mps'] == 2.5
    with pytest.raises(subprocess.CalledProcessError):
        arguments('launch.sh', '--staged', '--map', 'v3.0')
    env['FIELD_CAR'] = 'car_b'
    with pytest.raises(subprocess.CalledProcessError):
        arguments('lab3/track1/run.sh', '--map', 'draft')

    def params(path):
        return yaml.safe_load(path.read_text())['/**']['ros__parameters']

    track = yaml.safe_load((course / 'track.yaml').read_text())
    for path in geometry.glob('*.param.yaml'):
        assert params(field_params / path.name) == params(path)
    assert params(loader)['center_line_resolution'] == track['center_line_resolution_m']
    stop = params(geometry / 'obstacle_stop.param.yaml')['obstacle_stop']['stop_planning']
    assert stop['stop_margin'] == stop['terminal_stop_margin'] == stop['min_behavior_stop_margin'] == .65
    assert params(loader)['use_waypoints'] is False
    behavior = params(geometry / 'behavior_path_planner.param.yaml')
    assert behavior['forward_path_length'] == track['forward_path_length_m']
    velocity = params(geometry / 'behavior_velocity_planner.param.yaml')
    assert velocity['behavior_output_path_interval'] == behavior['output_path_interval']
    stop = params(geometry / 'stop_line.param.yaml')['stop_line']
    assert stop['stop_duration_sec'] >= track['parking_dwell_s']
    assert .41 < stop['hold_stop_margin_distance'] <= .5
    optimizer = params(geometry / 'path_optimizer.param.yaml')
    assert optimizer['mpt']['common']['delta_arc_length'] == track['optimizer_point_interval_m']
    assert optimizer['mpt']['clearance']['soft_clearance_from_road'] == .03
    bounds = optimizer['mpt']['collision_free_constraints']['option']
    assert bounds['soft_constraint'] and not bounds['hard_constraint']
    assert optimizer['mpt']['weight']['soft_collision_free_weight'] == 100.
    assert optimizer['option']['use_footprint_polygon_for_outside_drivable_area_check']
    assert optimizer['mpt']['option']['steer_limit_constraint']
    assert optimizer['option']['enable_outside_drivable_area_stop']
    assert params(geometry / 'drivable_area_expansion.param.yaml')['dynamic_expansion']['enabled'] is False
    assert params(geometry / 'mpc.param.yaml')['steer_rate_lim_dps_list_by_curvature'][-1] == 68.
    assert params(geometry / 'vehicle_cmd_gate.param.yaml')['nominal']['steer_rate_lim_for_steer_cmd'][0] == 1.2
    smoother = params(geometry / 'velocity_smoother.param.yaml')
    assert smoother['sparse_min_interval_distance'] == smoother['dense_min_interval_distance']

    env.pop('FIELD_CAR')
    follow = arguments('launch.sh', '--follow-line', '--map', 'v2.1')
    prepared = Path(follow['rc_corner_config_dir'])
    assert Path(follow['map_path']) == prepared / 'map'
    assert follow['centerline_goals'] == 'true' and follow['vehicle_id'] == 'car_c'
    assert params(prepared / 'mpc.param.yaml')['mpc_weight_lat_error'] == 8.
    planned = params(prepared / 'path_optimizer.param.yaml')
    assert planned['mpt']['weight']['lat_error_weight'] == 12.
    assert planned['option'] == optimizer['option']
    assert planned['mpt']['option'] == optimizer['mpt']['option']
    for name in ('stop_line', 'vehicle_cmd_gate', 'behavior_velocity_planner'):
        assert params(prepared / f'{name}.param.yaml') == params(geometry / f'{name}.param.yaml')
    with pytest.raises(subprocess.CalledProcessError):
        arguments('launch.sh', '--map', 'draft', '--follow-line')


@pytest.mark.parametrize('version', ['v2.1', 'v2.1-trial', 'v2.2', 'v3.0', 'v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'])
def test_follow_line_changes_only_tight_lane_speed_limits(version, tmp_path):
    source = ros_sim.map_directory(version)
    original = (source / 'lanelet2_map.osm').read_bytes()
    out = prepare_map(source, tmp_path / 'rehearsal')
    expected = ET.fromstring(original)
    bends = {2489, 2498, 2462, 2476, 2469, 2521}
    if version == 'v2.2':
        bends |= {2543, 2435}
    if version == 'v3.1':
        bends = {2435, 2489, 2498, 2476, 2521, 2512}
    if version == 'v3.2':
        bends = {2435, 2521, 2476, 2498, 2489}
    if version in ('v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'):
        bends = set()  # 1.26 km/h is already in the map
    for key in bends:
        expected.find(f"relation[@id='{key}']/tag[@k='speed_limit']").set('v', '1.26')
    assert ET.tostring(ET.parse(out / 'lanelet2_map.osm').getroot()) == ET.tostring(expected)
    assert (source / 'lanelet2_map.osm').read_bytes() == original
    for name in ('pointcloud_map.pcd', 'map_projector_info.yaml', 'track.yaml'):
        assert (out / name).read_bytes() == (source / name).read_bytes()
    with pytest.raises(FileExistsError):
        prepare_map(source, out)


def test_follow_line_preserves_stricter_limits_and_rejects_bad_geometry(tmp_path):
    source = prepare_map(ros_sim.map_directory('v2.1'), tmp_path / 'source')
    osm = source / 'lanelet2_map.osm'
    tree = ET.parse(osm)
    tree.find("relation[@id='2498']/tag[@k='speed_limit']").set('v', '1')
    tree.write(osm)
    dest = prepare_map(source, tmp_path / 'second')
    assert read_lanelets(dest / osm.name)[2498].tags['speed_limit'] == '1'
    lanes = road_chain(source)
    lanes[1].mapped_centerline[0, 0] += .1
    with pytest.raises(ValueError, match='disconnected'):
        checked_curvatures(lanes)
    lanes = road_chain(source)
    lanes[0].mapped_centerline[2] = lanes[0].mapped_centerline[1]
    with pytest.raises(ValueError, match='duplicate'):
        checked_curvatures(lanes)
    with pytest.raises(ValueError, match='authored'):
        prepare_map(ros_sim.map_directory('draft'), tmp_path / 'unsupported')


def test_watch_uses_scan_time_and_recognizes_missing_measurements():
    watch = Watch()
    watch.ekf.extend([(1., 4., 0.), (1.04, 4.04, 0.), (1.24, 4.24, 0.)])
    watch.ndt.append((1.02, 4.02, 0., 0.))
    watch.speed.append((1.21, 1.))
    watch.cloud = (1.1, 1500)
    watch.iterations = (1.1, 4)
    assert watch.gap() == pytest.approx(0.)
    assert 'no flag' in watch.status(1.24)
    watch.ndt.append((1.2, 4.2, 0., 0.))
    assert watch.gap() is None  # do not interpolate through a missing EKF stream
    watch.cloud = (2., 128)
    watch.iterations = (2., 30)
    msg = watch.status(2.1)
    assert 'NDT missing' in msg and 'sparse input' in msg and 'iteration limit' in msg


def test_watch_distinguishes_backward_motion_from_unsigned_speed():
    watch = Watch()
    for i in range(9):
        watch.speed.append((i/10, .4))
        watch.ndt.append((i/10, -.04*i, 0., 0.))
    assert watch.direction_conflict()
    watch.speed.clear()
    assert not watch.direction_conflict()
    for i in range(9):
        watch.speed.append((i/10, -.4))
    assert not watch.direction_conflict()


@pytest.mark.parametrize('version', ['v2.1-trial', 'v3.0', 'v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'])
def test_compare_elevator_respects_prepared_bend_speeds(tmp_path, version):
    from compare_turns import section
    source = ros_sim.map_directory(version)
    track = prepare_map(source, tmp_path / 'map')
    pts, limits, start = section(track, True)
    info = yaml.safe_load((track / 'track.yaml').read_text())
    _, along = turn_offsets(info, *pts.T)
    if version in ('v3.4', 'v4.3'):
        # Both compact arcs bottom out about 0.9 m beyond the lobby centre.
        assert -.92 < along.min() < -.88
    elif version == 'v4.4':
        assert -.98 < along.min() < -.95
    else:
        assert along.min() < -1.
    assert along[-1] > 6. and start[2] < -1.
    assert 6.18 < along[0] < 6.3
    assert min(limits) == pytest.approx(.35)
    if version in ('v3.1', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'):
        # The continuous bend crosses both 2435 and 2512 on this approach.
        assert max(limits) == pytest.approx(.35)
    else:
        assert max(limits) > .35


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


def test_simulator_rejects_wrong_planning_rate(monkeypatch):
    srv = SimpleNamespace(GetParameters=SimpleNamespace(Request=SimpleNamespace))
    monkeypatch.setitem(sys.modules, 'rcl_interfaces.srv', srv)
    def get_rate(node, remote, service, method, request):
        assert request.names == ['launch_modules', 'forward_path_length', 'planning_hz']
        return SimpleNamespace(values=[SimpleNamespace(string_array_value=['static']),
                                       SimpleNamespace(double_value=7.), SimpleNamespace(double_value=10.)])
    monkeypatch.setattr(ros_sim, 'parameter_call', get_rate)
    ros_sim.verify_goal_planner(None, True, 7., 10)
    with pytest.raises(RuntimeError, match='planning_hz'):
        ros_sim.verify_goal_planner(None, True, 7., 15)


@pytest.fixture
def marked_track():
    return yaml.safe_load((ros_sim.ROOT / 'lab3/maps/track1-marked-draft/track.yaml').read_text())


@pytest.mark.parametrize('version', ['draft', 'v3.0', 'v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'])
def test_marked_parking_targets_fit_assigned_lanelets(version):
    folder = ros_sim.map_directory(version)
    lanes = read_lanelets(folder / 'lanelet2_map.osm')
    marked_track = yaml.safe_load((folder / 'track.yaml').read_text())
    angle = marked_track.get('course_yaw_rad', 0.)
    c, s = math.cos(angle), math.sin(angle)
    bays = marked_track['parking_boxes_xmin_xmax_ymin_ymax']
    for lane_id, pose, bay in zip((2113, 2157), marked_track['parking_poses'], bays, strict=True):
        lane = lanes[lane_id]
        xmin, xmax, ymin, ymax = bay
        centre = np.array([(xmin+xmax)/2, (ymin+ymax)/2])
        corners = np.array([[x, y] for x in (xmin, xmax) for y in (ymin, ymax)])
        corners = (corners - centre) @ [[c, s], [-s, c]] + centre
        assert all(point_in_polygon(x, y, lane.polygon) for x, y in corners)
        body = footprint(**pose)
        assert clearance(body, bay, angle) > 0
        center = reference_centerline(lane, marked_track['center_line_resolution_m'])
        goal = np.array([[pose['x'], pose['y']]])
        assert np.linalg.norm(nearest_on_polyline(goal, center) - goal) < .01
        i = np.linalg.norm(center - goal, axis=1).argmin()
        direction = center[i+1] - center[i-1]
        heading = [math.cos(pose['yaw']), math.sin(pose['yaw'])]
        assert np.dot(heading, direction) / np.linalg.norm(direction) > .99


def test_v3_preserves_trial_topology_and_follows_the_scan_floor():
    from scipy.spatial import cKDTree
    from autosdv_lab3.pointcloud_io import read_pcd

    def topology(folder):
        root = ET.parse(folder / 'lanelet2_map.osm').getroot()
        for node in root.findall('node'):
            for tag in node.findall('tag'):
                if tag.get('k') in ('local_x', 'local_y', 'ele'):
                    tag.set('v', '')
        return ET.tostring(root)

    folder = ros_sim.map_directory('v3.0')
    trial = ros_sim.map_directory('v2.1-trial')
    assert topology(folder) == topology(trial)
    for version in (trial, folder):
        info = yaml.safe_load((version / 'track.yaml').read_text())
        marks = info['segment4_marks_xy']
        legs = np.diff([marks[k] for k in ('start', 'bump_centre', 'end')], axis=0)
        np.testing.assert_allclose(np.linalg.norm(legs, axis=1), info['speed_subsegment_lengths_in_brief_m'])
        np.testing.assert_allclose(np.arctan2(legs[:, 1], legs[:, 0]), info.get('course_yaw_rad', 0.), atol=1e-7)
    cloud = read_pcd(str(folder / 'pointcloud_map.pcd')).points
    tree = cKDTree(cloud[:, :2])
    line = np.vstack([lane.mapped_centerline for lane in road_chain(folder)])
    # Ignore overhead returns and the lower floor visible at the last corner.
    for x, y, z in line[::5]:
        nearby = cloud[tree.query_ball_point([x, y], .25), 2]
        ground = nearby[np.abs(nearby - z) < .15]
        assert len(ground) >= 5 and abs(np.median(ground) - z) < .05


def test_field_check_distinguishes_a_bay_stop_from_cutting_the_corner(marked_track):
    folder = ros_sim.ROOT / 'lab3/maps/track1-marked-draft'
    inside = footprint(**marked_track['parking_poses'][1])
    missed_bay = footprint(-14.924, 1.623, math.pi)
    cut = footprint(-14.924, 1.49, math.pi)
    assert clearance(missed_bay, marked_track['parking_boxes_xmin_xmax_ymin_ymax'][1]) < 0
    assert outside_road([inside, missed_bay, cut], folder).tolist() == [False, False, True]


@pytest.mark.parametrize('version', ['draft', 'v2.1', 'v2.1-trial', 'v2.2', 'v3.0', 'v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'])
def test_parking_lanelets_have_native_stop_signs(version):
    root = ET.parse(ros_sim.map_directory(version) / 'lanelet2_map.osm')
    ids = [e.get('id') for e in root.getroot() if 'id' in e.attrib]
    assert len(set(ids)) == len(ids)
    assert {nd.attrib['ref'] for nd in root.findall('way/nd')} == {
        node.attrib['id'] for node in root.findall('node')}
    for member in root.findall('relation/member'):
        assert root.find(f"{member.attrib['type']}[@id='{member.attrib['ref']}']") is not None
    for lane_id in (2113, 2157):
        lane = root.find(f"relation[@id='{lane_id}']")
        sign_id = lane.find("member[@role='regulatory_element']").attrib['ref']
        sign = root.find(f"relation[@id='{sign_id}']")
        tags = {tag.attrib['k']: tag.attrib['v'] for tag in sign.findall('tag')}
        assert tags['type'] == 'regulatory_element' and tags['subtype'] == 'traffic_sign'
        assert tags['sign_type'] == 'stop_sign'
        for role, kind in [('ref_line', 'stop_line'), ('refers', 'traffic_sign')]:
            way_id = sign.find(f"member[@role='{role}']").attrib['ref']
            way = root.find(f"way[@id='{way_id}']")
            assert way.find("tag[@k='type']").attrib['v'] == kind
            assert len(way.findall('nd')) == 2
            for ref in way.findall('nd'):
                assert root.find(f"node[@id='{ref.attrib['ref']}']") is not None


def test_track_recorder_includes_lab_topics_and_planner_evidence(tmp_path):
    recorder = tmp_path / 'ros2'
    recorder.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
    recorder.chmod(0o755)
    env = dict(os.environ, PATH=f'{tmp_path}:{os.environ["PATH"]}')
    output = subprocess.check_output([ros_sim.ROOT / 'lab3/record_track1.sh', 'sample'],
                                     cwd=tmp_path, env=env, text=True).splitlines()
    args = output[output.index('record')+1:]
    topics = args[args.index('-o')+2:]
    baseline = ros_sim.ROOT / 'src/lab/autosdv_lab3/config/record/run_topics.txt'
    assert set(baseline.read_text().split()).issubset(topics)
    assert len(set(topics)) == len(topics)
    assert '/perception/object_recognition/detection/objects' in topics
    assert '/perception/object_recognition/tracking/objects' in topics
    assert '/perception/object_recognition/objects' in topics
    assert '/localization/pose_estimator/initial_to_result_relative_pose' in topics
    assert '/autosdv/actuator_node/debug/pwm_values' in topics
    qos = yaml.safe_load(Path(args[args.index('--qos-profile-overrides-path')+1]).read_text())
    assert set(qos).issubset(topics)
    assert qos['/map/vector_map']['durability'] == 'transient_local'


@pytest.mark.parametrize("candidate", [False, True])
def test_track_replay_is_isolated_and_keeps_ndt_gates(tmp_path, candidate):
    launcher = tmp_path / 'play_launch'
    launcher.write_text("""#!/bin/bash
set -eu
for arg in "$@"; do
    case "$arg" in
        ndt_param_file:=*|cuda_ndt_param_file:=*|ndt_voxel_grid_param_file:=*)
            cp "${arg#*:=}" "$TMPDIR/${arg%%:=*}.yaml" ;;
    esac
done
printf "%s\\n" "$@"
""")
    launcher.chmod(0o755)
    env = dict(os.environ, PATH=f'{tmp_path}:{os.environ["PATH"]}', TMPDIR=str(tmp_path))
    args = [ros_sim.ROOT / 'lab3/replay.sh', '--track1']
    if candidate:
        args += ['--map', 'v2.1', '--candidate', '--cuda']
    output = subprocess.check_output(args, env=env, cwd=tmp_path, text=True)
    values = dict(row.split(':=', 1) for row in output.splitlines() if ':=' in row)
    assert values['launch_vehicle_interface'] == values['launch_sensing_driver'] == 'false'
    assert values['use_sim_time'] == 'true'
    assert values['pose_source'] == ('cuda_ndt' if candidate else 'ndt')
    assert Path(values['map_path']) == ros_sim.map_directory('v2.1' if candidate else 'draft')
    cfg = ros_sim.ROOT / 'src/lab/autosdv_lab3/config'
    ndt = yaml.safe_load((cfg / 'ndt_indoor_builtin.param.yaml').read_text())
    grid = yaml.safe_load((cfg / 'localization/voxel_grid_robin_w.param.yaml').read_text())
    if candidate:
        ndt['/**']['ros__parameters']['ndt']['resolution'] = 1.45
        for axis in 'xyz':
            grid['/**']['ros__parameters']['voxel_size_' + axis] = .16
    for name in ['ndt_param_file', 'cuda_ndt_param_file']:
        assert yaml.safe_load((tmp_path / f'{name}.yaml').read_text()) == ndt
    assert yaml.safe_load((tmp_path / 'ndt_voxel_grid_param_file.yaml').read_text()) == grid


@pytest.mark.parametrize('version', ['draft', 'v2.1', 'v2.1-trial', 'v2.2', 'v3.0', 'v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'])
def test_marked_reference_fits_lanelets_and_field_steering_limits(version):
    # Use the published centerline ways and the car's body dimensions. A direct
    # chord across successive bays or the elevator entrance must fail this check.
    folder = ros_sim.map_directory(version)
    lanes = read_lanelets(folder / 'lanelet2_map.osm')
    order = (2106, 2113, 2150, 2136, 2157)
    if version == 'draft':
        order += (2177, 2170, 2222, 2215, 4025, 2248, 2331, 2345, 2338, 2306,
                  2255, 2355, 2352, 2368, 2365, 2371, 2087, 2090, 2093)
    else:
        order += (2427, 2424, 2438) if version != 'v2.2' else (2579, 2529, 2543)
        if version in ('v3.1', 'v4.2'):
            order += (2435, 2489, 2498, 2476, 2521, 2512)
        elif version in ('v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.3', 'v4.4', 'v4.5', 'v4.6'):
            order += (2435, 2521, 2476, 2498, 2489, 2512)
        else:
            order += (2435, 2489, 2498, 2462, 2476, 2469, 2521, 2512)
        order += (2255, 2355, 2352, 2368, 2365, 2396, 2385, 2410, 2417)
    assert set(order) == lanes.keys()
    track = yaml.safe_load((folder / 'track.yaml').read_text())
    for key, lane_id in [('start_pose', order[0]), ('goal_pose', order[-1])]:
        assert all(point_in_polygon(x, y, lanes[lane_id].polygon) for x, y in footprint(**track[key]))
    chain = [lanes[k] for k in order]
    # Only the draft's final straight uses a boundary-derived centerline.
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
    if version in ('v3.1', 'v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'):
        # The entry should unwind and turn left again without steering right.
        # Include both joins. steer[0] is centered on points[1].
        seams = np.cumsum([0] + [len(curve) - 1 for curve in curves])
        first = seams[order.index(2424)] - 1
        last = seams[order.index(2438) + 1] - 1
        entry = np.rad2deg(steer[first:last + 1])
        assert entry.min() >= -1e-4
        assert entry.max() < 9.
        assert rate_at_field_speed[first:last].max() < 2.5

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


def test_speed_peak_needs_no_hold(trace):
    rows = trace.copy()
    peaks = np.flatnonzero(rows[:, 4] > 2.9)
    rows[peaks[1:], 4] = 2.8
    result = assess(rows)
    assert result['checks']['bump_and_peak'] and result['peak_points_of_10'] > 9.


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


@pytest.mark.parametrize('version,sign', [('v3.3', -1), ('v3.4', -1), ('v4.1', -1), ('v4.2', 1), ('v4.3', -1), ('v4.4', -1), ('v4.5', -1), ('v4.6', -1)])
def test_main_arc_and_registered_floor(version, sign):
    from scipy.spatial import cKDTree
    from autosdv_lab3.pointcloud_io import read_pcd

    folder = ros_sim.map_directory(version)
    lanes = road_chain(folder)
    arc = np.vstack([lane.mapped_centerline[:-1, :2] for lane in lanes if lane.id in (2498, 2476, 2521)])
    steps = np.diff(arc, axis=0)
    ds = np.linalg.norm(steps, axis=1)
    k = 2*np.cross(steps[:-1], steps[1:]) / (ds[:-1]*ds[1:]*np.linalg.norm(arc[2:]-arc[:-2], axis=1))
    radius = {'v3.4': 1.02, 'v4.3': 1.02, 'v4.4': 1.09, 'v4.5': 1.15, 'v4.6': 1.23}.get(version, 1.375)
    np.testing.assert_allclose(k, sign/radius, atol=2e-6)
    if version == 'v3.4' or version.startswith('v4.'):
        source = 'v3.2' if version == 'v3.4' else 'v4.1'
        file = folder/'pointcloud_map.pcd'
        assert file.read_bytes() == (ros_sim.map_directory(source)/file.name).read_bytes()
        cloud = read_pcd(str(file)).points
        tree = cKDTree(cloud[:, :2])
        errors = []
        for x, y, z in np.vstack([lane.mapped_centerline for lane in lanes]):
            nearby = cloud[tree.query_ball_point([x, y], .25), 2]-z
            ground = nearby[np.abs(nearby) < .15]
            assert len(ground) >= 5
            errors.append(abs(np.median(ground)))
        assert np.percentile(errors, 95) < .025 and max(errors) < .065


@pytest.mark.parametrize('version', ['v3.2', 'v3.3', 'v3.4', 'v4.1', 'v4.2', 'v4.3', 'v4.4', 'v4.5', 'v4.6'])
def test_elevator_reference_body_clearance(version):
    """Include the pinch on both corridor legs as well as the main arc."""
    from compare_turns import section
    from marked_bench import turn_wall_margin

    folder = ros_sim.map_directory(version)
    points, _, _ = section(folder, elevator=True)
    dx, dy = np.gradient(points, axis=0).T
    poses = np.column_stack((points, np.arctan2(dy, dx)))
    # Regression floor for this map slice, independent of localization error.
    assert turn_wall_margin(folder, poses) >= {'v3.4': .36, 'v4.3': .55, 'v4.4': .55, 'v4.5': .50, 'v4.6': .47}.get(version, .32)


@pytest.mark.parametrize('version, approach_x', [('v3.4', 1.115), ('v4.3', 1.03), ('v4.4', .95), ('v4.5', 1.10)])
def test_compact_turn_entry(version, approach_x):
    folder = ros_sim.map_directory(version)
    track = yaml.safe_load((folder / 'track.yaml').read_text())
    lane = read_lanelets(folder / 'lanelet2_map.osm')[2435]
    x, y = turn_offsets(track, *lane.mapped_centerline[:, :2].T)
    # First departure from the straight approach inside the 4 m box.
    start = np.flatnonzero((y < 2.) & (np.abs(np.diff(x, append=x[-1])) > .0001))[0]
    depth = 1.44 if version == 'v4.5' else 4./3.
    assert 2. - y[start] == pytest.approx(depth, abs=.01)
    assert x[start] == pytest.approx(approach_x, abs=.01)
    assert x[start+1] < x[start]


def test_v34_straight_approach_and_exit():
    folder = ros_sim.map_directory('v3.4')
    lanes = read_lanelets(folder / 'lanelet2_map.osm')
    track = yaml.safe_load((folder / 'track.yaml').read_text())
    x, y = turn_offsets(track, *lanes[2435].mapped_centerline[:, :2].T)
    straight = (y >= .66) & (y <= 4.67)
    assert np.ptp(y[straight]) > 3.9
    assert np.ptp(x[straight]) < .001
    rx, ry = turn_offsets(track, *lanes[2512].mapped_centerline[:, :2].T)
    # Return directly to the corridor without a detour around the removed object.
    assert np.max(abs(rx[(ry > 2.8) & (ry < 6.4)] - 1.005)) < .001
    # The transition between opposite steering directions includes a straight tangent.
    tangent = lanes[2489].mapped_centerline[4:9, :2]
    delta = np.diff(tangent, axis=0)
    assert np.linalg.norm(tangent[-1]-tangent[0]) == pytest.approx(.65, abs=.001)
    assert np.ptp(np.arctan2(delta[:, 1], delta[:, 0])) < .001


@pytest.mark.parametrize('before,after,width', [('v4.3', 'v4.4', 1.04), ('v4.4', 'v4.5', 1.18),
                                                ('v4.5', 'v4.6', None)])
def test_route_edits_preserve_unrelated_geometry(before, after, width):
    old, new = [road_chain(ros_sim.map_directory(v)) for v in (before, after)]
    for prev, lane in zip(old, new, strict=True):
        assert lane.id == prev.id and lane.tags == prev.tags
        if lane.id not in (2435, 2521, 2476, 2498, 2489, 2512):
            for key in ('left', 'right', 'mapped_centerline'):
                if (after == 'v4.6' and key == 'mapped_centerline'
                        and lane.id in (2255, 2355, 2352, 2368, 2365)):
                    continue  # The straight obstacle section and its two transitions.
                np.testing.assert_array_equal(getattr(prev, key), getattr(lane, key))
        if lane.id in (2521, 2476, 2498, 2489):
            widths = np.linalg.norm(lane.left[:, :2] - lane.right[:, :2], axis=1)
            if after == 'v4.6':
                # Taper near the walls and preserve the full width on exit.
                assert widths.min() >= 1.10 and widths.max() <= 1.180001
                if lane.id == 2489:
                    np.testing.assert_allclose(widths, 1.18, atol=1e-6)
            else:
                np.testing.assert_allclose(widths, width, atol=1e-6)


def test_v46_left_approach_and_straight_obstacle_zone():
    folder = ros_sim.map_directory('v4.6')
    track = yaml.safe_load((folder / 'track.yaml').read_text())
    lanes = read_lanelets(folder / 'lanelet2_map.osm')
    # Southbound, positive corridor X is the driver's left.
    x, y = turn_offsets(track, *lanes[2435].mapped_centerline[:, :2].T)
    approach = x[(y < 5.6) & (y > .45)]
    assert np.all(np.diff(approach) >= -1e-6)
    np.testing.assert_allclose(approach[[0, -1]], [1.135, 1.19], atol=1e-5)

    # The forward clearance check spans the whole zone, including both seams.
    points = np.vstack([lanes[i].mapped_centerline[:, :2] for i in (2355, 2352, 2368)])
    x, y = turn_offsets(track, *points.T)
    np.testing.assert_allclose(x, 1.36, atol=1e-6)
    assert np.ptp(y) > 7.7
    ox, oy = turn_offsets(track, *track['temporary_obstacle_xy'])
    assert y.min() < oy < y.max() and abs(ox-x[0]) < .30


@pytest.mark.parametrize('radius,max_error,min_clearance', [(1.30, .21, .30), (1.35, .30, .22)])
def test_v46_limited_steering(tmp_path, radius, max_error, min_clearance):
    """A hypothetical steering limit, independent of the servo ratio."""
    from autosdv_waypoint_lab.kinematic_bench import BenchParams
    from autosdv_waypoint_lab.path import CoursePath
    from autosdv_waypoint_lab.reference.path_tracker import PathTracker
    from compare_turns import section
    from marked_bench import turn_metrics, turn_wall_margin

    folder = prepare_map(ros_sim.map_directory('v4.6'), tmp_path / 'map')
    track = yaml.safe_load((folder / 'track.yaml').read_text())
    pts, limits, start = section(folder, True, track)
    vehicle = VehicleGeometry(max_steer_angle=math.atan(VehicleGeometry().wheel_base/radius))
    path = CoursePath(*pts.T, limits, closed=False, v_max=.35, decel=.6)
    params = BenchParams(timeout=70., steer_time_constant=.27, pose_noise_std=0., yaw_noise_std=0.)
    result = run(PathTracker({}, vehicle), path, start, vehicle=vehicle, params=params)
    poses = np.column_stack([result.x, result.y, result.yaw])
    bodies = np.asarray([footprint(*pose) for pose in poses])
    crossed, _, gap, _ = turn_metrics(track, np.asarray(result.t), *poses.T, bodies)
    assert result.finished and not result.faults and crossed and gap > 0
    assert result.cross_track_max <= max_error
    assert not outside_road(bodies, folder).any()
    assert turn_wall_margin(folder, poses) >= min_clearance
