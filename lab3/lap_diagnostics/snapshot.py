"""Read the parameters that distinguish a late scan, a control fault and a planned stop."""
import json
from pathlib import Path
import sys
import time

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python


def main(output, topics):
    stop = "obstacle_stop.stop_planning."
    slow = "obstacle_slow_down.slow_down_planning.object_type_specified_params.default."
    parameters = {
        "/localization/pose_estimator/ndt_scan_matcher": [
            "use_sim_time", "ndt.num_threads", "ndt.resolution", "ndt.max_iterations",
            "validation.critical_upper_bound_exe_time_ms", "sensor_points.timeout_sec",
            "sensor_points.required_distance", "validation.initial_to_result_distance_tolerance_m",
            "score_estimation.converged_param_nearest_voxel_transformation_likelihood",
        ],
        "/control/control_validator": ["thresholds.nominal_latency", "diag_error_count_threshold"],
        "/control/autonomous_emergency_braking": [
            "longitudinal_offset_margin", "collision_keeping_sec", "use_pointcloud_data",
        ],
        "/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner": [
            stop + key for key in ("stop_margin", "terminal_stop_margin", "min_behavior_stop_margin",
                                   "stop_on_curve.enable_approaching", "stop_on_curve.additional_stop_margin",
                                   "stop_on_curve.min_stop_margin")
        ] + [slow + side + "." + motion + ".max_lat_margin"
             for side in ("left", "right") for motion in ("moving", "static")]
          + ["obstacle_slow_down.obstacle_filtering.max_lat_margin"],
        "/planning/scenario_planning/velocity_smoother": ["min_curve_velocity", "decel_distance_before_curve"],
        "/autosdv/actuator_node": [
            "vehicle_id", "dry_run", "emergency_stop_on_any_mrm", "control_cmd_timeout",
            "control_cmd_max_stamp_age", "velocity_timeout", "enable_debug_publishing",
            "wheel_speed_check_enabled", "wheel_speed_check_time", "wheel_speed_check_min_speed",
        ],
    }
    rclpy.init(args=[])
    node = rclpy.create_node("lap_diagnostic_parameter_reader")
    try:
        clients = {name: node.create_client(GetParameters, name + "/get_parameters") for name in parameters}
        results = {}
        requests = {}
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and len(results) < len(clients):
            for name, client in clients.items():
                if name in results:
                    continue
                if name not in requests and client.service_is_ready():
                    requests[name] = client.call_async(GetParameters.Request(names=parameters[name]))
                future = requests.get(name)
                if future is not None and future.done():
                    error = future.exception()
                    if error:
                        results[name] = {"error": str(error)}
                    else:
                        results[name] = dict(zip(parameters[name], map(parameter_value_to_python, future.result().values)))
            rclpy.spin_once(node, timeout_sec=0.1)
        for name in clients.keys() - results.keys():
            results[name] = {"error": "no parameter service response during snapshot"}
        output.write_text(json.dumps(results, indent=2, sort_keys=True) + "\n")
        publishers = {
            topic: sorted({info.node_namespace.rstrip("/") + "/" + info.node_name
                           for info in node.get_publishers_info_by_topic(topic)})
            for topic in topics
        }
        inventory = output.with_name("publishers.json")
        temp = inventory.with_suffix(".tmp")
        temp.write_text(json.dumps(publishers, indent=2, sort_keys=True) + "\n")
        temp.replace(inventory)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(Path(sys.argv[1]), sys.argv[2:])
