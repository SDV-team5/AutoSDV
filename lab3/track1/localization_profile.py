"""Isolate the two filter inputs in a private ament prefix for this launch only."""
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

PACKAGE = 'tier4_localization_launch'
POSE = '/track1/localization/verified_pose'
IMU = '/track1/localization/imu'
RAW = '/localization/pose_estimator/pose_with_covariance'
SENSOR = '/sensing/imu/imu_data'
FUSION = 'pose_twist_fusion_filter/pose_twist_fusion_filter.launch.xml'
GYRO = 'pose_twist_estimator/gyro_odometer.launch.xml'


def prepare(source, prefix, *, pose_only=False):
    share = prefix/'share'
    target = share/PACKAGE
    # Dereference a symlink install. Never edit the installed launch files.
    shutil.copytree(source, target, symlinks=False)
    pose_file = target/'launch'/FUSION
    pose = ET.parse(pose_file)
    items = pose.findall(".//arg[@name='input_pose_with_cov_name']")
    if len(items) != 1 or items[0].get('value') != RAW:
        raise ValueError('Unexpected installed EKF pose input')
    items[0].set('value', POSE)
    pose.write(pose_file, encoding='utf-8')

    gyro_file = target/'launch'/GYRO
    gyro = ET.parse(gyro_file)
    includes = [i for i in gyro.iter('include') if 'autoware_gyro_odometer' in i.get('file', '')]
    if len(includes) != 1 or gyro.findall(".//arg[@name='input_imu_topic']"):
        raise ValueError('Unexpected installed gyro odometer inputs')
    if not pose_only:
        ET.SubElement(includes[0], 'arg', name='input_imu_topic', value=IMU)
        gyro.write(gyro_file, encoding='utf-8')
    marker = share/'ament_index/resource_index/packages'/PACKAGE
    marker.parent.mkdir(parents=True)
    marker.touch()
    return target


def select(prefix, *, pose_only=False):
    from ament_index_python.packages import get_package_share_directory as lookup
    target = prepare(Path(lookup(PACKAGE)), prefix, pose_only=pose_only)
    os.environ['AMENT_PREFIX_PATH'] = str(prefix) + os.pathsep + os.environ['AMENT_PREFIX_PATH']
    if Path(lookup(PACKAGE)) != target:
        raise RuntimeError('Private localization launch not selected')
    print(f'Localization launch {target} | EKF <- {POSE} | gyro odometry <- {SENSOR if pose_only else IMU}', flush=True)
