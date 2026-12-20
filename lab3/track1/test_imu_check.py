"""Regression checks for stale IMU profiles, mixed publishers and stationary spin."""
from types import SimpleNamespace

import pytest

from imu_check import check_sample, check_steering, compare, corrector
import imu_profile


def test_reject_invalid_car_c_file(tmp_path, monkeypatch):
    path = tmp_path/'imu.yaml'
    text = imu_profile.PROFILE.read_text()
    monkeypatch.setattr(imu_profile, 'PROFILE', path)
    for bad in (None, 'broken: [', '{}', text.replace('0.00339', '0.03'), text.replace('z: 0.0\n', 'z: -0.1\n')):
        if bad is not None:
            path.write_text(bad)
        with pytest.raises(ValueError):
            imu_profile.vehicle_options('car_c')
        assert imu_profile.vehicle_options('car_b') == {'vehicle_id': 'car_b'}


def test_check_readback():
    params = imu_profile.car_c_parameters()
    compare(params, params)
    for change in (dict(angular_velocity_offset_x=-.005799), dict(angular_velocity_stddev_xx=.03),
                   dict(angular_velocity_offset_y=False), dict(angular_velocity_offset_z=None)):
        with pytest.raises(ValueError):
            compare(params, {**params, **change})


def test_car_c_steering_direction():
    check_steering('car_b', -166.)
    check_steering('car_c', 132.)
    for ratio in (-166., 0., None, float('nan'), float('inf')):
        with pytest.raises(ValueError):
            check_steering('car_c', ratio)


def test_one_corrector_must_actually_use_zed():
    pub = SimpleNamespace(node_namespace='/sensing/imu', node_name='active', endpoint_gid=[1, 2])
    pubs, subs = [pub], [pub]
    node = SimpleNamespace(get_publishers_info_by_topic=lambda _: pubs, count_publishers=lambda _: 1,
                           get_subscriptions_info_by_topic=lambda _: subs,
                           get_node_names_and_namespaces=lambda: [('active', '/sensing/imu')])
    assert corrector(node) == ('/sensing/imu/active', (1, 2))
    pubs.append(pub)
    with pytest.raises(ValueError):
        corrector(node)
    pubs.pop()
    subs.clear()
    with pytest.raises(ValueError):
        corrector(node)


def test_stationary_imu_screen():
    row = dict(zed_expected=12345678, zed_match=True, zed_serial=12345678, wheel_mps=0.,
               zed_imu_frame='zedxm_imu_link', corrected_imu_frame='base_link',
               zed_imu_mean_z_dps=.013, corrected_imu_mean_z_dps=.016,
               zed_imu_samples_3s=300, corrected_imu_samples_3s=270)
    check_sample(row)
    for change in (dict(zed_match=None), dict(zed_match=False), dict(zed_imu_mean_z_dps=5.73),
                   dict(corrected_imu_mean_z_dps=-5.73), dict(corrected_imu_mean_z_dps=None),
                   dict(zed_imu_samples_3s=1), dict(corrected_imu_frame='other'), dict(wheel_mps=.4),
                   dict(wheel_mps=float('nan')), dict(zed_imu_mean_z_dps=float('nan'))):
        with pytest.raises(ValueError):
            check_sample({**row, **change})


def test_marked_start_position_angle_freshness_and_drift():
    from imu_check import check_start
    import math
    ref = dict(x=2.33, y=-.25, yaw=math.pi-.03)
    rows = [(10+i/10, (2.33, -.25, -math.pi+.01)) for i in range(31)]
    check_start(dict(odom=rows, ndt=rows), ref, 13.)
    for bad in (rows[:-6], rows[:10]+rows[15:], rows+[(13., rows[-1][1])],
                [(t, (2.02, -.32, 3.09)) for t, _ in rows],
                [(t, (2.33, -.25, 2.9)) for t, _ in rows],
                [(t, (2.33+(t-10)*.04, -.25, 3.11)) for t, _ in rows]):
        with pytest.raises(ValueError):
            check_start(dict(odom=rows, ndt=bad), ref, 13.)
