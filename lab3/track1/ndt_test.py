"""Manual RC localization test. No planner, controller or actuator is launched."""
import argparse
import math
import os
from pathlib import Path
import sys
import tempfile

import yaml

from map_dir import map_directory
from imu_profile import describe, vehicle_options
from field_config import CARS, DEFAULT_CONFIG, POSE_SOURCES, load_config, select_car, select_serial
from ndt_candidate import write_candidate, write_v46
from ndt_window import CORRECTION, TRIGGER
from planning_params import write_map_loader_params
from zed_serial import select as select_zed

ROOT = Path(__file__).resolve().parents[2]
CFG = ROOT / 'src/lab/autosdv_lab3/config'
CONFIG = ROOT / 'src/launcher/autosdv_launch/config'


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--car', choices=CARS)
    maps = parser.add_mutually_exclusive_group(required=True)
    maps.add_argument('--map', type=map_directory, help='v2.1, v2.1-trial, v2.2, v3.0, v3.1, v3.2, v3.3, v3.4, v4.1, v4.2, v4.3, v4.4, v4.5, v4.6, draft or a complete map folder')
    maps.add_argument('--pcd', type=Path, help='single local PCD without a registered Lanelet map')
    parser.add_argument('--after', type=float, metavar='SECONDS',
                        help='time with fresh NDT, EKF and wheel/gyro twist after initialization (default 10)')
    parser.add_argument('--mode', choices=('off', 'shadow', 'baseline', 'entry', 'guarded', 'turn_dr', 'plane'), default='off',
                        help='timed off/shadow, baseline, guarded fixes, or entry from 6145 to inbound 31024')
    parser.add_argument('--candidate', action='store_true', help='test 1.45 m NDT with 0.16 m input voxels')
    parser.add_argument('--replay', action='store_true', help='sensor bag on /clock, built-in CPU NDT, no drivers')
    parser.add_argument('--zed-serial', metavar='SN', help='select the live ZED and its IMU (default ZED_SERIAL)')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--pose-source', choices=POSE_SOURCES, help='override the live or replay NDT matcher')
    source.add_argument('--cuda', dest='pose_source', action='store_const', const='cuda_ndt',
                        help='alias for --pose-source cuda_ndt')
    parser.add_argument('--no-rviz', action='store_true', help='use an external RViz')
    args = parser.parse_args(argv)
    if args.mode in ('guarded', 'turn_dr', 'plane') and args.after is not None:
        parser.error(f'{args.mode} checks every fix and does not use --after')
    if args.mode == 'entry' and (args.after is not None or args.map is None
                                 or args.map.name not in ('track1-v3.1', 'track1-v3.2', 'track1-v3.3', 'track1-v3.4',
                                                           'track1-v4.1', 'track1-v4.2', 'track1-v4.3')):
        parser.error('entry requires --map v3.1, v3.2, v3.3, v3.4, v4.1, v4.2 or v4.3 and uses positions instead of --after')
    if args.after is None:
        args.after = 10.
    if args.replay and args.zed_serial is not None:
        parser.error('--zed-serial selects a live camera and cannot be used with --replay')
    try:
        cfg = load_config(args.config)
        args.car = select_car(cfg, args.car)
        args.pose_source = args.pose_source or ('ndt' if args.replay else cfg.pose_source)
        if not args.replay:
            args.zed_serial = select_serial(cfg, args.zed_serial, args.car)
    except ValueError as exc:
        parser.error(str(exc))
    manual_maps = (ROOT/'lab3/maps/track1-v4.5', ROOT/'lab3/maps/track1-v4.6')
    if args.mode == 'plane' and (args.car != 'car_c' or args.map != manual_maps[-1] or args.candidate):
        parser.error('manual plane requires Car C, v4.6 and the standard NDT profile')
    if args.mode == 'turn_dr' and (args.car != 'car_c' or args.map not in manual_maps or args.candidate):
        parser.error('manual turn_dr requires Car C, v4.5 or v4.6 and the standard NDT profile without --after')
    if not (math.isfinite(args.after) and args.after > 0):
        parser.error('--after must be finite and positive')
    if args.pcd:
        args.pcd = args.pcd.expanduser().resolve()
        if not args.pcd.is_file() or args.pcd.stat().st_size == 0 or args.pcd.suffix.lower() != '.pcd':
            parser.error('expected a nonempty local .pcd file')
    return args


def stack_options(args, params):
    simulation = str(args.replay).lower()
    opts = dict(
        **vehicle_options(args.car), map_path=str(args.map or args.pcd.parent),
        use_gnss='false', use_ntrip='false', use_sim_time=simulation,
        launch_vehicle='false', launch_vehicle_interface='false',
        launch_control='false', launch_planning='false', launch_perception='false',
        launch_empty_objects_publisher='false', launch_system='false',
        launch_system_monitor='false', use_speed_limit='false',
        launch_sensing_driver=str(not args.replay).lower(), launch_api='true',
        launch_map=str(bool(args.map)).lower(), launch_localization='true',
        pose_source=args.pose_source,
        ndt_param_file=str(CFG / 'ndt_indoor_builtin.param.yaml'),
        cuda_ndt_param_file=str(CFG / 'ndt_indoor_builtin.param.yaml'),
        ndt_voxel_grid_param_file=str(CFG / 'localization/voxel_grid_robin_w.param.yaml'),
        ndt_random_downsample_param_file=str(CFG / 'localization/random_downsample_robin_w.param.yaml'),
        pointcloud_map_filter_param_path=str(CFG / 'pointcloud_map_filter_indoor.param.yaml'),
        rviz=str(bool(os.environ.get('DISPLAY')) and not args.no_rviz).lower(), rviz_respawn='false',
    )
    if args.mode in ('turn_dr', 'plane'):
        # A map-centred camera can show the start before map -> base_link exists.
        opts['rviz_config'] = str(Path(__file__).with_name('manual-map.rviz').resolve())
    if args.candidate:
        ndt, grid = write_candidate(Path(opts['ndt_param_file']), Path(opts['ndt_voxel_grid_param_file']), params)
        opts.update(ndt_param_file=str(ndt), cuda_ndt_param_file=str(ndt), ndt_voxel_grid_param_file=str(grid))
        print('NDT candidate | 1.45 m resolution | 0.16 m input grid', flush=True)
    elif args.map == map_directory('v4.6') and args.car == 'car_c' and args.pose_source == 'cuda_ndt':
        ndt, grid, sample = write_v46(params)
        opts.update(cuda_ndt_param_file=str(ndt), ndt_voxel_grid_param_file=str(grid),
                    ndt_random_downsample_param_file=str(sample))
    if args.map:
        track = yaml.safe_load((args.map / 'track.yaml').read_text())
        opts['lanelet2_map_loader_param_path'] = str(write_map_loader_params(
            CONFIG / 'map/lanelet2_map_loader.param.yaml', params, track['center_line_resolution_m']))
    return opts


def description(args, opts):
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription, Shutdown
    from launch.launch_description_sources import AnyLaunchDescriptionSource
    from launch_ros.actions import Node, SetRemap

    def include(pkg, name, options):
        path = Path(get_package_share_directory(pkg)) / 'launch' / name
        return IncludeLaunchDescription(AnyLaunchDescriptionSource(str(path)), launch_arguments=options.items())

    # Start only the robot description from the vehicle launch. The live wheel
    # reader is the only vehicle interface executable this test needs.
    vehicle = dict(vehicle_id=args.car, vehicle_model='autosdv_vehicle', sensor_model='autosdv_sensor_kit',
                   use_sim_time=opts['use_sim_time'], launch_vehicle_interface='false',
                   config_dir=get_package_share_directory('individual_params')+f'/config/{args.car}/autosdv_sensor_kit')
    actions = [GroupAction(actions=[include('tier4_vehicle_launch', 'vehicle.launch.xml', vehicle)])]
    if not args.replay:
        actions.append(Node(package='autosdv_vehicle_interface', executable='velocity_report',
                            namespace='autosdv', name='velocity_report_node',
                            parameters=[get_package_share_directory('autosdv_vehicle_interface')+
                                        '/params/velocity_report.yaml', {'hardware': 'real'}],
                            remappings=[('~/output/velocity_status', '/vehicle/status/velocity_status')]))
    if args.pcd:
        # A new SLAM origin can differ from the lanelet frame. Load no vector map.
        actions.append(Node(package='autoware_map_loader', executable='autoware_pointcloud_map_loader',
                            namespace='map', name='pointcloud_map_loader',
                            parameters=[{'pcd_paths_or_directory': [str(args.pcd)],
                                         'pcd_metadata_path': str(args.pcd.with_name('pointcloud_map_metadata.yaml')),
                                         'enable_whole_load': True, 'enable_partial_load': True,
                                         'enable_selected_load': False, 'enable_downsampled_whole_load': False,
                                         'leaf_size': 3., 'use_sim_time': args.replay}],
                            remappings=[('output/pointcloud_map', '/map/pointcloud_map'),
                                        ('service/get_partial_pcd_map', '/map/get_partial_pointcloud_map'),
                                        ('service/get_differential_pcd_map', '/map/get_differential_pointcloud_map')]))

    # turn_dr uses the same private EKF and gyro inputs as the field bridge.
    # Do not redirect its EKF to the separate, timed test publisher.
    private = args.mode in ('turn_dr', 'plane')
    remaps = [] if private else [
        SetRemap(src='/localization/pose_twist_fusion_filter/in_pose_with_covariance', dst=CORRECTION)]
    actions.append(GroupAction(actions=remaps + [
        SetRemap(src='/localization/pose_estimator/trigger_node_srv', dst=TRIGGER),
        SetRemap(src='/localization/util/ndt_trigger_node', dst=TRIGGER),
        include('autosdv_launch', 'autosdv.launch.yaml', opts),
    ]))

    def monitor_exit(event, context):
        if not context.is_shutdown:
            return [Shutdown(reason=f'NDT test monitor exited with code {event.returncode}')]

    cmd = [sys.executable, str(Path(__file__).with_name('ndt_window.py')), args.mode, str(args.after),
           opts['use_sim_time']]
    if private:
        cmd = [sys.executable, str(Path(__file__).with_name('manual_turn.py')), str(args.map),
               opts['use_sim_time'], args.mode]
    elif args.mode == 'entry':
        cmd.append(str(args.map))
    actions.append(ExecuteProcess(cmd=cmd, output='screen', on_exit=monitor_exit))
    return LaunchDescription(actions)


def main():
    args = arguments()
    from launch import LaunchService
    os.chdir(ROOT)
    with tempfile.TemporaryDirectory(prefix='track1-ndt-') as folder:
        if args.mode in ('turn_dr', 'plane'):
            import localization_profile
            localization_profile.select(Path(folder) / 'localization', pose_only=args.mode == 'plane')
        if args.zed_serial is not None:
            select_zed(args.zed_serial, Path(folder) / 'zed')
        opts = stack_options(args, Path(folder))
        print(describe(opts), flush=True)
        test = args.mode if args.mode in ('entry', 'guarded', 'turn_dr', 'plane') else f'{args.mode} after {args.after:g} s'
        print(f"Manual RC only | {args.car} | {args.map or args.pcd} | {opts['pose_source']} | "
              f"{test} | no actuator", flush=True)
        service = LaunchService(argv=[])
        service.include_launch_description(description(args, opts))
        return service.run()


if __name__ == '__main__':
    sys.exit(main())
