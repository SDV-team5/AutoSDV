"""Exercise the real ROS message bindings without a DDS participant or a vehicle."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
from builtin_interfaces.msg import Time
from std_msgs.msg import Header

from autosdv_lab3.ndt_health import Health, Limits
from autosdv_lab3 import ndt_health_node as node


def test_field_callbacks_and_published_diagnostic():
    health = Health(Limits())
    health.at(1.)
    status = node.DiagnosticStatus
    receiver = SimpleNamespace(health=health, now=lambda: health.clock,
                               levels=(status.OK, status.WARN, status.ERROR, status.STALE),
                               report=Mock(), diagnostics=Mock(), get_clock=Mock(),
                               get_logger=Mock(), last_level=None, last_log=0.)
    node.NdtChecker.initialization(receiver, node.LocalizationInitializationState(
        state=node.LocalizationInitializationState.INITIALIZED))
    for ns in (0, 100_000_000):
        stamp = Time(sec=1, nanosec=ns)
        health.at(node.seconds(stamp))
        twist = node.TwistWithCovarianceStamped(header=Header(stamp=stamp, frame_id='base_link'))
        node.NdtChecker.twist(receiver, twist)
        pose = node.PoseWithCovarianceStamped(header=Header(stamp=stamp, frame_id='map'))
        pose.pose.pose.orientation.w = 1.
        node.NdtChecker.pose(receiver, pose)
        node.NdtChecker.iteration(receiver, node.Int32Stamped(stamp=stamp, data=12))
        node.NdtChecker.score(receiver, node.Float32Stamped(stamp=stamp, data=3.0))
        msg = node.DiagnosticArray(header=Header(stamp=stamp), status=[
            status(name='scan_matching_status', hardware_id='ndt_scan_matcher', level=status.OK)])
        node.NdtChecker.matcher(receiver, msg)
    receiver.get_clock.return_value.now.return_value.to_msg.return_value = stamp
    node.NdtChecker.publish_status(receiver)
    published = receiver.report.publish.call_args.args[0]
    assert published.status[0].level == status.OK
    assert 'nvtl' in {kv.key for kv in published.status[0].values}
    receiver.diagnostics.publish.assert_called_with(published)
    health.at(1.2)
    msg.header.stamp = Time(sec=1, nanosec=200_000_000)
    msg.status[0].name = 'ndt_scan_matcher: scan_matching_status'
    msg.status[0].values = [node.KeyValue(key='is_activated', value='false')]
    node.NdtChecker.matcher(receiver, msg)
    assert health.status(1.2) == (2, 'matcher: deactivated')
