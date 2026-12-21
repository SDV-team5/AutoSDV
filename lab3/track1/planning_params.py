"""Prepare the MTK map's path sampling parameters for the real car and the RC simulator."""
import argparse
import math
from pathlib import Path

import yaml


def write_map_loader_params(defaults, out, resolution):
    """Override the installed map loader's sampling interval before it publishes the map."""
    if not math.isfinite(resolution) or resolution <= 0.:
        raise ValueError('center_line_resolution_m must be finite and positive')
    params = yaml.safe_load(defaults.read_text())
    loader = params['/**']['ros__parameters']
    previous = loader['center_line_resolution']
    loader['center_line_resolution'] = float(resolution)
    path = out / 'lanelet2_map_loader.param.yaml'
    path.write_text(yaml.safe_dump(params))
    print(f'Map centerline sampling: installed {previous:g} m, requested {resolution:g} m', flush=True)
    return path


def write_optimizer_params(defaults, out, interval):
    if not math.isfinite(interval) or interval <= 0.:
        raise ValueError('optimizer_point_interval_m must be finite and positive')
    params = yaml.safe_load(defaults.read_text())
    settings = params['/**']['ros__parameters']
    settings['mpt']['common']['delta_arc_length'] = float(interval)
    settings['common']['output_delta_arc_length'] = float(interval)
    path = out / defaults.name
    path.write_text(yaml.safe_dump(params))
    return path


def write_smoother_params(defaults, out, dense_preview):
    params = yaml.safe_load(defaults.read_text())
    settings = params['/**']['ros__parameters']
    settings['sparse_min_interval_distance'] = 0.5
    if dense_preview:
        # Both the optimization and its final output resample the far end of the path.
        for prefix in ('', 'post_'):
            for suffix in ('min_interval_distance', 'resample_dt'):
                settings[f'{prefix}sparse_{suffix}'] = settings[f'{prefix}dense_{suffix}']
    path = out / defaults.name
    path.write_text(yaml.safe_dump(params))
    return path


def write_behavior_params(defaults, out, forward_length, planning_hz=None):
    if not math.isfinite(forward_length) or forward_length <= 0.:
        raise ValueError('forward_path_length_m must be finite and positive')
    params = yaml.safe_load(defaults.read_text())
    params['/**']['ros__parameters']['forward_path_length'] = float(forward_length)
    if planning_hz is not None:
        params['/**']['ros__parameters']['planning_hz'] = float(planning_hz)
    path = out / defaults.name
    path.write_text(yaml.safe_dump(params))
    return path


OPTIMIZER_KEYS = (
    'option.enable_outside_drivable_area_stop',
    'option.use_footprint_polygon_for_outside_drivable_area_check',
    'mpt.option.steer_limit_constraint',
    'mpt.weight.soft_collision_free_weight',
    'mpt.weight.lat_error_weight',
)


def optimizer_settings(tuning):
    return {key: tuning['path_optimizer'][key] for key in OPTIMIZER_KEYS}


def cornering_tuning(enabled, follow_line, obstacle_stop_margin, rc_avoidance):
    tuning = yaml.safe_load(Path(__file__).with_name('cornering.yaml').read_text()) if enabled else {}
    if not .50 <= obstacle_stop_margin <= 2.:
        raise ValueError('obstacle stop margin must be 0.50 to 2.0 m')
    tuning['obstacle_stop'] = {
        'obstacle_stop.stop_planning.'+name: obstacle_stop_margin
        for name in ('stop_margin', 'terminal_stop_margin', 'min_behavior_stop_margin')}
    if enabled:
        # Keep the native stop across short tracking gaps and small stop-point changes.
        tuning['obstacle_stop'].update({
            'obstacle_stop.stop_planning.min_off_duration': 2.0,
            'obstacle_stop.stop_planning.hold_stop_velocity_threshold': .05,
            'obstacle_stop.stop_planning.hold_stop_distance_threshold': .45,
            'obstacle_stop.obstacle_filtering.stop_obstacle_hold_time_threshold': 2.0,
        })
    if follow_line:
        if not enabled:
            raise ValueError('follow-line requires the Track 1 cornering profile')
        for name, changes in yaml.safe_load(Path(__file__).with_name('follow_line.yaml').read_text()).items():
            tuning[name].update(changes)
    if rc_avoidance:
        for name, changes in yaml.safe_load(Path(__file__).with_name('rc_avoidance.yaml').read_text()).items():
            tuning.setdefault(name, {}).update(changes)
    return tuning


def write_cornering_params(config, out, enabled=True, follow_line=False, obstacle_stop_margin=.65,
                           rc_avoidance=False):
    """Apply the corridor tuning to complete ROS parameter files, preserving other limits."""
    from ament_index_python.packages import get_package_share_directory

    upstream = Path(get_package_share_directory('autoware_launch')) / 'config'
    lane = upstream / 'planning/scenario_planning/lane_driving'
    sources = {
        'lanelet2_map_loader': out / 'lanelet2_map_loader.param.yaml',
        'behavior_path_planner': out / 'behavior_path_planner.param.yaml',
        'behavior_velocity_planner': lane / 'behavior_planning/behavior_velocity_planner/behavior_velocity_planner.param.yaml',
        'stop_line': lane / 'behavior_planning/behavior_velocity_planner/stop_line.param.yaml',
        'obstacle_stop': config / 'planning_rc/obstacle_stop.param.yaml',
        'static_obstacle_avoidance': (lane / 'behavior_planning/behavior_path_planner'
                                      / 'autoware_behavior_path_static_obstacle_avoidance_module'
                                      / 'static_obstacle_avoidance.param.yaml'),
        'path_optimizer': out / 'path_optimizer.param.yaml',
        'velocity_smoother': out / 'velocity_smoother.param.yaml',
        'drivable_area_expansion': lane / 'behavior_planning/behavior_path_planner/drivable_area_expansion.param.yaml',
        'elastic_band_smoother': lane / 'motion_planning/path_smoother/elastic_band_smoother.param.yaml',
        'mpc': config / 'control_rc/mpc.param.yaml',
        'vehicle_cmd_gate': upstream / 'control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml',
    }
    tuning = cornering_tuning(enabled, follow_line, obstacle_stop_margin, rc_avoidance)
    if rc_avoidance:
        print('RC avoidance | 0.5 m output spacing | 1.0 m/s design speed | 3 m goal buffer', flush=True)
    for name, source in sources.items():
        params = yaml.safe_load(source.read_text())
        for key, value in tuning.get(name, {}).items():
            parent = params['/**']['ros__parameters']
            *sections, field = key.split('.')
            for section in sections:
                parent = parent[section]
            if field not in parent:
                raise ValueError(f'{source}: unknown ROS parameter {key}')
            parent[field] = value
        (out / source.name).write_text(yaml.safe_dump(params))
    if enabled:
        print('Path optimizer | ' + ' | '.join(f'{k}={v}' for k, v in optimizer_settings(tuning).items()),
              flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('track', type=Path, help='marked Track 1 track.yaml')
    parser.add_argument('out', type=Path, help='output directory for the parameter files')
    parser.add_argument('--obstacle-stop-margin', type=float, default=.65)
    parser.add_argument('--planning-hz', type=float, choices=(10., 15.), default=10.)
    parser.add_argument('--follow-line', action='store_true', help='use the authored reference profile')
    args = parser.parse_args()
    config = Path(__file__).resolve().parents[2] / 'src/launcher/autosdv_launch/config'
    rc = config / 'planning_rc'
    track = yaml.safe_load(args.track.read_text())
    write_map_loader_params(config / 'map/lanelet2_map_loader.param.yaml', args.out,
                            track['center_line_resolution_m'])
    write_behavior_params(rc / 'behavior_path_planner.param.yaml', args.out, track['forward_path_length_m'],
                          args.planning_hz)
    print(f"Behavior path planner {args.planning_hz:g} Hz | optimizer spacing "
          f"{track['optimizer_point_interval_m']:g} m", flush=True)
    write_optimizer_params(rc / 'path_optimizer.param.yaml', args.out, track['optimizer_point_interval_m'])
    write_smoother_params(rc / 'velocity_smoother.param.yaml', args.out, track['dense_velocity_smoother_preview'])
    write_cornering_params(config, args.out, enabled=track.get('track1_cornering', False),
                           follow_line=args.follow_line, obstacle_stop_margin=args.obstacle_stop_margin,
                           rc_avoidance=track.get('rc_avoidance', False))


if __name__ == '__main__':
    main()
