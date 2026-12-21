"""Start Track 1 using launch.yaml and optional per-run overrides."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

import yaml

from field_config import CARS, DEFAULT_CONFIG, POSE_SOURCES, ROOT, configured_map, load_config, select_car, select_serial
from field_config import V46, configure_v46_dds, driving_profile
from map_dir import map_directory
from ndt_candidate import write_v46
import steering_trial
from imu_profile import describe, vehicle_options


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--car', choices=CARS)
    parser.add_argument('--pose-source', choices=POSE_SOURCES, help='override the live NDT matcher')
    parser.add_argument('--map', type=map_directory, help='map name or complete map folder')
    parser.add_argument('--follow-line', action=argparse.BooleanOptionalAction)
    parser.add_argument('--staged', action=argparse.BooleanOptionalAction)
    parser.add_argument('--zed-serial', metavar='SN')
    parser.add_argument('--localization-mode', choices=('baseline', 'adaptive', 'turn_dr', 'turn_drl', 'plane'),
                        help='Car C low-speed localization trial in RViz mode')
    parser.add_argument('--steer-ratio', type=int, choices=steering_trial.RATIOS,
                        help='Car C RViz steering trial only, cap requests at 0.35 m/s')
    parser.add_argument('--dry-run', action='store_true', help='prepare and display settings without starting nodes')
    args = parser.parse_args()
    try:
        cfg = load_config(args.config)
        car = select_car(cfg, args.car)
        vehicle = vehicle_options(car)
        pose_source = args.pose_source or cfg.pose_source
        serial = select_serial(cfg, args.zed_serial, car)
        folder = args.map or configured_map(cfg)
        configure_v46_dds(folder)
        if folder.resolve() == V46:
            os.environ.setdefault('DISPLAY', os.environ.get('V46_DISPLAY', ':1'))
        from autosdv_speed_limit.speed_limit import track1_ceiling
        track1_ceiling(cfg.max_speed_mps)
        from ament_index_python.packages import get_package_share_directory
        component = Path('launch/components/autosdv_planning_component.launch.xml')
        installed = Path(get_package_share_directory('autosdv_launch')) / component
        launch_xml = installed.read_text()
        if not any('motion_velocity_planner_obstacle_stop_module_param_path' in line
                   and 'rc_corner_config_dir' in line for line in launch_xml.splitlines()):
            parser.error('Rebuild autosdv_launch and source install/setup.bash to load the Track 1 obstacle settings.')
    except ImportError:
        parser.error('Build autosdv_speed_limit and source install/setup.bash before using launch.sh.')
    except (ValueError, OSError, LookupError, argparse.ArgumentTypeError) as exc:
        parser.error(str(exc))

    staged = cfg.staged if args.staged is None else args.staged
    follow = cfg.follow_line if args.follow_line is None else args.follow_line
    track = yaml.safe_load((folder/'track.yaml').read_text())
    if track.get('rc_avoidance') and not any('static_obstacle_avoidance.param.yaml' in line
                                            and 'rc_corner_config_dir' in line for line in launch_xml.splitlines()):
        parser.error('Rebuild autosdv_launch and source install/setup.bash for RC obstacle avoidance.')
    if args.follow_line is None and track.get('stage_protocol') != 1 and (args.map or cfg.map == 'draft'):
        follow = False
    rviz_speed = not staged and track.get('stage_protocol') == 1
    params = Path(tempfile.mkdtemp(prefix='track1-field.'))
    os.environ.pop('FIELD_NDT_DIR', None)
    if car == 'car_c' and pose_source == 'cuda_ndt' and folder.resolve() == V46:
        write_v46(params)
        os.environ['FIELD_NDT_DIR'] = str(params)
    tool = ROOT / 'lab3/track1.sh'
    speed_file = params / ('track1_stages.yaml' if staged or rviz_speed else 'track1_field.yaml')
    profile = driving_profile(cfg, car, folder, rviz_speed, follow, args.steer_ratio, args.localization_mode)
    mode, trial, slow_uturn = profile.mode, profile.trial, profile.slow_uturn
    if mode == 'plane' and (profile.ratio is None or not slow_uturn):
        parser.error('plane requires v4.6, --follow-line and a steering trial ratio')
    if trial:
        if car != 'car_c' or not rviz_speed:
            parser.error('Trial modes require Car C, a Track 1 stage map and --no-staged')
        try:
            if profile.ratio is not None:
                steering_trial.select(params/'steering', profile.ratio)
                print(f'Car C steering ratio {profile.ratio} | localization {mode}', flush=True)
            if mode != 'baseline':
                import localization_profile
                from importlib import import_module
                import_module('turn_scan')  # Check NumPy and SciPy before launching ROS.
                localization_profile.select(params/'localization', pose_only=mode == 'plane')
                print(f'Localization trial: {mode} | hold stationary after initialization', flush=True)
        except (ImportError, OSError, LookupError, ValueError, RuntimeError, yaml.YAMLError) as exc:
            parser.error(str(exc))
        # Pass the same ceiling to the governor, its heartbeat key and the speed node.
        cfg.max_speed_mps = profile.ceiling
        settings = yaml.safe_load(args.config.read_text())
        settings.update(map=str(folder.resolve()), max_speed_mps=cfg.max_speed_mps)
        args.config = params/'trial.yaml'
        args.config.write_text(yaml.safe_dump(settings))
    slow = min(cfg.course_speed_mps, cfg.max_speed_mps)
    print(f'Track 1 {car} | {folder} | ZED {serial or "auto"} | pose_source:={pose_source} | '
          f'follow_line={follow} | staged={staged}\n'
          f'Course {slow:g} m/s | run ceiling {cfg.max_speed_mps:g} m/s | '
          f'obstacle clearance request {cfg.obstacle_stop_margin_m:g} m | {params}', flush=True)
    try:
        if staged or rviz_speed:
            if not trial:
                print(f'Stage 4 average target {cfg.target_average_mps:g} m/s', flush=True)
                if cfg.target_average_mps >= cfg.max_speed_mps:
                    print('The run ceiling leaves no room to reach the target average with a slowdown.', flush=True)
            cmd = [tool, 'stages', '--config', args.config.resolve(), '--car', car, '--map', folder]
            if car == 'car_c' and serial is not None:
                cmd.extend(['--zed-serial', str(serial)])
            subprocess.run([*cmd, '--write-config', speed_file], check=True)
            if staged:
                print('Staged mode holds zero. Run in another sourced terminal:', shlex.join(map(str, cmd)), flush=True)
            else:
                # The existing expiring heartbeat also protects the regular RViz route.
                settings = yaml.safe_load(speed_file.read_text())
                if profile.ratio is not None:
                    settings['steering_trial_ratio'] = profile.ratio
                if mode != 'baseline':
                    settings['localization_mode'] = mode
                if slow_uturn:
                    settings['slow_uturn'] = True
                    print(f'v4.6 {mode} | Stage 2 corridor and U-turn cap '
                          f'{min(slow, steering_trial.UTURN_CAP):g} m/s', flush=True)
                settings['track1_stage_key'] += profile.suffix + '/rviz'
                settings.update(source_map=str(folder.resolve()), course_speed_mps=slow,
                                target_average_mps=cfg.target_average_mps,
                                obstacle_stop_margin_m=cfg.obstacle_stop_margin_m)
                speed_file.write_text(yaml.safe_dump(settings))
                print(f'RViz goal mode | no Enter | course {slow:g} m/s | Stage 4 through 2417 '
                      f'up to {cfg.max_speed_mps:g} m/s ({cfg.max_speed_mps*3.6:g} km/h)', flush=True)
        else:
            print(f'Fixed limit {slow:g} m/s. No Stage 4 profile on this map.', flush=True)
            speed_file.write_text(yaml.safe_dump(dict(max_speed_kmh=slow*3.6)))
        if follow:
            cmd = [tool, 'prepare-line', folder, params/'map']
            if slow_uturn:
                cmd.append('--slow-uturn')
            subprocess.run(cmd, check=True)
            folder = params/'map'
        subprocess.run([sys.executable, ROOT/'lab3/track1/planning_params.py', folder/'track.yaml',
                        params, '--obstacle-stop-margin', str(cfg.obstacle_stop_margin_m),
                        '--planning-hz', str(float(cfg.planning_hz)),
                        *(['--follow-line'] if follow else [])], check=True)
    except subprocess.CalledProcessError as exc:
        raise SystemExit(exc.returncode)
    os.environ.update(FIELD_CAR=car, FIELD_CONFIG=str(args.config.resolve()),
                      FIELD_POSE_SOURCE=pose_source, FIELD_SPEED_CONFIG=str(speed_file))
    if serial is not None:
        os.environ['ZED_SERIAL'] = str(serial)
    cmd = [str(ROOT/'lab3/run.sh'), '--map', str(folder),
           f'lanelet2_map_loader_param_path:={params}/lanelet2_map_loader.param.yaml',
           f'rc_path_config_dir:={params}', f'rc_corner_config_dir:={params}',
           'centerline_goals:=true', 'use_sim_time:=false']
    if rviz_speed:
        cmd = [str(tool), 'rviz_speed', *cmd]
    if args.dry_run:
        print(f'Dry run | vehicle_id:={car} | speed_limit_config:={speed_file}')
        print(describe(vehicle))
        print(shlex.join(cmd))
        return
    os.execv(cmd[0], cmd)


if __name__ == '__main__':
    main()
