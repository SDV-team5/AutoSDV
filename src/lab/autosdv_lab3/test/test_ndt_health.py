"""Field-monitor regressions using stamped sensor streams, without ROS or a car."""
import math

import pytest

from autosdv_lab3.ndt_health import Health, Limits


@pytest.fixture
def monitor():
    health = Health(Limits())
    health.at(10.)
    health.initialization(True)
    return health


def sample(h, i, *, pose=(0., 0., 0.), speed=0., rate=0., score=3., iterations=8):
    stamp = 10 + i / 10
    h.at(stamp)
    h.twist(stamp, speed, rate)
    h.quality(stamp, score)
    if h.accept('iterations', stamp):
        h.iterations = iterations
    h.accept('matcher', stamp)
    if pose is not None:
        h.pose(stamp, *pose)
    return h.status(stamp)


@pytest.mark.parametrize('v,w', [(0., 0.), (-1., 0.), (1., 1.)])
def test_motion_and_yaw_wrap(monitor, v, w):
    yaw0 = 3.
    for i in range(40):
        t = i / 10
        yaw = yaw0 + w*t
        if w:
            x = v/w * (math.sin(yaw) - math.sin(yaw0))
            y = v/w * (math.cos(yaw0) - math.cos(yaw))
        else:
            x, y = v*t*math.cos(yaw0), v*t*math.sin(yaw0)
        level, _ = sample(monitor, i, pose=(x, y, math.remainder(yaw, 2*math.pi)), speed=v, rate=w)
        if i:
            assert level == 0


@pytest.mark.parametrize('pose,speed', [((1., 0., 0.), 0.), ((0., 0., .6), 0.),
                                        ((0., 0., 0.), 1.)])
def test_good_score_does_not_mask_jump_or_frozen_pose(monitor, pose, speed):
    sample(monitor, 0)
    for i in range(1, 10):
        level, reason = sample(monitor, i, pose=pose, speed=speed)
    assert level == 2 and 'disagreement' in reason
    for i in range(10, 45):
        level, _ = sample(monitor, i, pose=pose)
    assert level == 2
    monitor.initialization(True)  # repeated initialization status is not a reset
    assert monitor.status(14.4)[0] == 2
    monitor.initialization(False)
    assert monitor.status(14.4)[0] == 3
    monitor.initialization(True)
    assert not monitor.accept('pose', 13.)
    sample(monitor, 45, pose=pose)
    assert sample(monitor, 46, pose=pose)[0] == 0


def test_low_score_duration_recovery_and_iteration_limit(monitor):
    sample(monitor, 0)
    assert sample(monitor, 1, score=1.9)[0] == 1
    for i in range(2, 8):
        level, reason = sample(monitor, i, score=1.9)
    assert level == 2 and 'low NVTL' in reason
    assert sample(monitor, 8)[0] == 0
    assert sample(monitor, 9, iterations=30) == (1, 'iteration limit reached')


def test_dropped_pose_with_fresh_scores_and_motion(monitor):
    sample(monitor, 0)
    for i in range(1, 25):
        level, reason = sample(monitor, i, pose=None)
        if i > 6:
            assert level == 3 and 'pose stale' in reason
    level, reason = sample(monitor, 25)
    assert level == 2 and 'resumed after a gap' in reason


def test_missing_motion_coverage(monitor):
    sample(monitor, 0)
    monitor.at(10.8)
    monitor.pose(10.8, 1., 0., 0.)
    assert 'twist stale' in monitor.status(10.8)[1]
    assert monitor.motion_error is None
    assert not monitor.latched_reason


def test_bad_data_and_clock_reset(monitor):
    sample(monitor, 0)
    sample(monitor, 1)
    assert not monitor.accept('pose', 10.1)
    assert not monitor.accept('pose', 10.)
    assert not monitor.accept('pose', 1234.)
    assert 'future timestamp' in monitor.status(10.1)[1]
    monitor.quality(10.15, math.nan)
    monitor.pose(10.15, 0., 0., 0., valid=False)
    assert monitor.status(10.15)[0] == 2
    assert sample(monitor, 2)[0] == 0
    monitor.at(1.)
    assert monitor.status(1.)[0] == 3
    assert not monitor.stamps


def test_matcher_severity_is_preserved(monitor):
    sample(monitor, 0)
    sample(monitor, 1)
    for level in (1, 2, 3):
        monitor.matcher = (level, 'native diagnostic')
        assert monitor.status(10.1) == (level, 'matcher: native diagnostic')
