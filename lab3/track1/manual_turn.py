"""Localization-only Car C test. No motion commands, stage heartbeat or engagement."""
from pathlib import Path
import sys

from gyro_calibration import INPUT_TIMEOUTS
from localization_bridge import Bridge
from ndt_window import ODOM
from stage_course import Course


def run(node, folder, mode='turn_dr'):
    import rclpy
    from autoware_vehicle_msgs.msg import VelocityReport
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    def check_isolation():
        if (node.count_publishers('/control/command/control_cmd')
                or 'actuator_node' in node.get_node_names()):
            raise RuntimeError('Another driving stack is running. End manual test.')

    check_isolation()
    if mode == 'plane':
        from plane_bridge import PlaneBridge
        bridge = PlaneBridge(node, Course(folder), manual=True)
    else:
        bridge = Bridge(node, Course(folder), folder, 'turn_dr', manual=True)
    node.create_subscription(Odometry, ODOM, lambda m: bridge.observe('odom', m), qos_profile_sensor_data)
    node.create_subscription(VelocityReport, '/vehicle/status/velocity_status',
                             lambda m: bridge.observe('wheel', m), qos_profile_sensor_data)
    node.create_timer(.5, check_isolation)

    def sample():
        # No operation-mode controller exists in this stack. Permit calibration
        # only before the first movement after initialization. Bias independently
        # checks wheel speed, scan stability, NDT fixes and stationary IMU noise.
        if mode == 'turn_dr':
            bias = bridge.bias
            bridge.set_stop(bool(bridge.ready and bias.speeds and not bridge.moved
                                 and (not bias.fault or bias.fault in INPUT_TIMEOUTS)
                                 and not bridge.selector.fault))
        try:
            bridge.checked_pose(bridge.now())
        except ValueError:
            # checked_pose publishes WAIT/FAULT. Never generate a speed request.
            pass

    node.create_timer(.05, sample)
    node.get_logger().info(f'Manual RC only. Remain stationary until {mode} | FUSED. Stop on WAIT or FAULT.')
    rclpy.spin(node)


if __name__ == '__main__':
    import rclpy
    from rclpy.parameter import Parameter

    folder, simulation, *options = sys.argv[1:]
    rclpy.init(args=[])
    node = rclpy.create_node('track1_manual_turn', parameter_overrides=[
        Parameter('use_sim_time', value=simulation == 'true')])
    try:
        run(node, Path(folder), *options)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
