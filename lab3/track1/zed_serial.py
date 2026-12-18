"""Select one ZED and its built-in IMU for this launch only."""
import argparse
import os
from pathlib import Path
import re
import sys
import tempfile

import yaml

from field_config import DEFAULT_CONFIG, load_config, select_serial
from imu_profile import describe, vehicle_options


def prepare(source, prefix, serial):
    """Mirror the installed wrapper share, replacing only its stereo parameters."""
    # Both sensor-kit XML launchers load this file directly into ZedCamera.
    # They bypass zed_camera.launch.py and its serial_number launch argument.
    config = source / 'config' / 'common_stereo.yaml'
    original = config.read_text()
    expected = yaml.safe_load(original)
    try:
        general = expected['/**']['ros__parameters']['general']
        if type(general['serial_number']) is not int:
            raise ValueError(f'Expected integer general.serial_number in {config}')
    except (KeyError, TypeError) as exc:
        raise ValueError(f'Missing general.serial_number in {config}') from exc
    general['serial_number'] = serial
    # Retain the vendor file's types, quoting, comments and formatting.
    updated, count = re.subn(r'(?m)^([ \t]+serial_number:[ \t]*)[0-9]+\b',
                             lambda m: m[1] + str(serial), original)
    if count != 1 or yaml.safe_load(updated) != expected:
        raise ValueError(f'Cannot uniquely override general.serial_number in {config}')

    share = prefix / 'share'
    wrapper = share / 'zed_wrapper'
    (wrapper / 'config').mkdir(parents=True)
    for folder, skip in [(source, 'config'), (source / 'config', config.name)]:
        for item in folder.iterdir():
            if item.name != skip:
                (wrapper / item.relative_to(source)).symlink_to(item)
    (wrapper / 'config' / config.name).write_text(updated)
    marker = share / 'ament_index/resource_index/packages/zed_wrapper'
    marker.parent.mkdir(parents=True)
    marker.touch()


def select(serial, prefix=None):
    from ament_index_python.packages import get_package_share_directory
    source = Path(get_package_share_directory('zed_wrapper'))
    if prefix is None:
        prefix = Path(tempfile.mkdtemp(prefix='track1-zed-'))
    prepare(source, prefix, serial)
    os.environ['AMENT_PREFIX_PATH'] = str(prefix) + os.pathsep + os.environ['AMENT_PREFIX_PATH']
    if Path(get_package_share_directory('zed_wrapper')) != prefix / 'share/zed_wrapper':
        raise RuntimeError('The temporary ZED configuration was not selected')
    print(f'Requesting ZED serial {serial} for the camera and IMU. Verify the opened serial in live-log.',
          file=sys.stderr)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--car', required=True)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--replay', action='store_true')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if not args.command:
        parser.error('expected a launch command')
    if any(arg.startswith(('vehicle_id:=', 'imu_corrector_param_file:=')) for arg in args.command):
        parser.error('Select the chassis once with --car. The IMU profile follows the chassis.')
    try:
        options = vehicle_options(args.car)
        if not args.replay:
            serial = select_serial(load_config(args.config), None, args.car)
            if serial is not None:
                select(serial)
    except (ImportError, LookupError, OSError, RuntimeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    print(describe(options), file=sys.stderr)
    args.command.extend(f'{key}:={value}' for key, value in options.items())
    os.execvp(args.command[0], args.command)
