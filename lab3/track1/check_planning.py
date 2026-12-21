"""Read back the running Track 1 map, planner, obstacle and speed settings."""
import argparse
from filecmp import cmp
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from field_config import DEFAULT_CONFIG, configured_map, load_config
from field_config import configure_v46_dds, driving_profile
from planning_params import cornering_tuning, optimizer_settings
from follow_line import prepare_map
from imu_check import check_parameters
from map_dir import map_directory
from stage_course import Course, Governor

LANE = '/planning/scenario_planning/lane_driving/'


def verify(node, folder, cfg, staged, follow):
    track = yaml.safe_load((folder/'track.yaml').read_text())
    course = Course(folder)
    profile = driving_profile(cfg, cfg.car, folder, not staged, follow)
    loader = check_parameters(node, '/map/lanelet2_map_loader',
                              dict(center_line_resolution=float(track['center_line_resolution_m']),
                                   use_waypoints=False), ('lanelet2_map_path',))
    actual = Path(loader['lanelet2_map_path'])
    if actual.name != 'lanelet2_map.osm':
        raise ValueError(f'unexpected lanelet file {actual}')
    check_parameters(node, '/map/pointcloud_map_loader',
                     dict(pcd_paths_or_directory=[str(actual.parent/'pointcloud_map.pcd')]))
    with TemporaryDirectory() as tmp:
        expected = prepare_map(folder, Path(tmp)/'map', slow_uturn=profile.slow_uturn) if follow else folder
        for name in ('lanelet2_map.osm', 'pointcloud_map.pcd', 'map_projector_info.yaml'):
            if not cmp(actual.parent/name, expected/name, shallow=False):
                raise ValueError(f'active map file {name} differs from {expected}')
    check_parameters(node, LANE+'behavior_planning/behavior_path_planner',
                     dict(planning_hz=float(cfg.planning_hz), input_path_interval=.1, output_path_interval=.1),
                     ('common.output_delta_arc_length',))
    optimizer = {'common.output_delta_arc_length': float(track['optimizer_point_interval_m'])}
    if track.get('track1_cornering'):
        tuning = cornering_tuning(True, follow, cfg.obstacle_stop_margin_m, track.get('rc_avoidance', False))
        optimizer.update(optimizer_settings(tuning))
    check_parameters(node, LANE+'motion_planning/path_optimizer', optimizer)
    check_parameters(node, LANE+'motion_planning/motion_velocity_planner', {
        'obstacle_stop.stop_planning.stop_margin': cfg.obstacle_stop_margin_m,
        'obstacle_stop.stop_planning.min_off_duration': 2.,
        'obstacle_stop.obstacle_filtering.stop_obstacle_hold_time_threshold': 2.})
    check_parameters(node, '/control/trajectory_follower/controller_node_exe', dict(ctrl_period=.03),
                     ('mpc_min_prediction_length', 'mpc_prediction_horizon', 'mpc_prediction_dt'))
    speed = check_parameters(node, '/autosdv_speed_limit', dict(use_sim_time=False), ('config_file',))
    settings = yaml.safe_load(Path(speed['config_file']).read_text())
    key = Governor(course, 1, 4, profile.ceiling, cfg.course_speed_mps, cfg.target_average_mps).key
    if not staged:
        key += profile.suffix + '/rviz'
    if settings.get('track1_stage_key') != key or settings.get('max_speed_mps') != profile.ceiling:
        raise ValueError('speed config differs from selected map, mode or speed settings')
    print(f'Checked {folder.name} | {key} | ceiling {profile.ceiling:g} m/s. '
          'Use live-log to check actual limits and wheel speed.')


def main():
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--map', type=map_directory)
    parser.add_argument('--staged', action=argparse.BooleanOptionalAction)
    parser.add_argument('--follow-line', action=argparse.BooleanOptionalAction)
    args = parser.parse_args()
    try:
        cfg = load_config(args.config)
        folder = args.map or configured_map(cfg)
        configure_v46_dds(folder)
    except (ValueError, argparse.ArgumentTypeError) as exc:
        parser.error(str(exc))
    rclpy.init(args=[])
    node = rclpy.create_node('track1_check_planning')
    try:
        verify(node, folder, cfg,
               cfg.staged if args.staged is None else args.staged,
               cfg.follow_line if args.follow_line is None else args.follow_line)
    except (OSError, ValueError, RuntimeError, yaml.YAMLError, argparse.ArgumentTypeError) as exc:
        raise SystemExit(f'Planning check failed. {exc}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
