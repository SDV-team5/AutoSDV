"""The topic files students pass to ros2 bag record match what the tools read."""

from pathlib import Path

import pytest

from autosdv_lab3 import record

RECORD = Path(__file__).resolve().parents[1] / 'config' / 'record'


def topics(name):
    # plain topic names, one per line, nothing else: the file is passed with $(cat ...)
    lines = (RECORD / name).read_text().splitlines()
    assert all(ln and ln == ln.strip() and ln.startswith('/') for ln in lines)
    return lines


@pytest.mark.parametrize('name, kind', [('map_topics.txt', 'map'), ('run_topics.txt', 'run')])
def test_topic_file_matches_the_recorder(name, kind):
    t = topics(name)
    assert len(t) == len(set(t))
    assert t == record.topics_for(kind, 'robin_w')


def test_replay_plays_only_sensor_inputs_the_run_bag_holds():
    # lab3/replay.sh runs the sensing chain itself (LiDAR preprocessing, the
    # IMU corrector, the velocity converter, the sensor kit's TF): replaying their
    # outputs, /tf, or anything localization and planning publish would give each
    # topic two publishers
    t = topics('replay_topics.txt')
    assert set(t) <= set(topics('run_topics.txt'))
    assert t == ['/sensing/lidar/iv_points', '/sensing/camera/zedxm/imu/data',
                 '/vehicle/status/velocity_status']


def test_trial_inputs_and_limits_are_recorded_together():
    required = {'/track1/localization/status', '/track1/localization/imu',
                '/track1/localization/verified_pose', '/track1/stages/status',
                '/track1/stages/limit', '/planning/scenario_planning/max_velocity_default',
                '/planning/scenario_planning/max_velocity', '/api/operation_mode/state',
                '/sensing/camera/zedxm/imu/data', '/sensing/imu/imu_data'}
    assert required.issubset(topics('run_topics.txt'))
