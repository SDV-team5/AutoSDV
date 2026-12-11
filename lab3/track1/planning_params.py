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


def write_behavior_params(defaults, out, forward_length):
    if not math.isfinite(forward_length) or forward_length <= 0.:
        raise ValueError('forward_path_length_m must be finite and positive')
    params = yaml.safe_load(defaults.read_text())
    params['/**']['ros__parameters']['forward_path_length'] = float(forward_length)
    path = out / defaults.name
    path.write_text(yaml.safe_dump(params))
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('track', type=Path, help='marked Track 1 track.yaml')
    parser.add_argument('out', type=Path, help='output directory for the parameter files')
    args = parser.parse_args()
    config = Path(__file__).resolve().parents[2] / 'src/launcher/autosdv_launch/config'
    rc = config / 'planning_rc'
    track = yaml.safe_load(args.track.read_text())
    write_map_loader_params(config / 'map/lanelet2_map_loader.param.yaml', args.out,
                            track['center_line_resolution_m'])
    write_behavior_params(rc / 'behavior_path_planner.param.yaml', args.out, track['forward_path_length_m'])
    write_optimizer_params(rc / 'path_optimizer.param.yaml', args.out, track['optimizer_point_interval_m'])
    write_smoother_params(rc / 'velocity_smoother.param.yaml', args.out, track['dense_velocity_smoother_preview'])


if __name__ == '__main__':
    main()
