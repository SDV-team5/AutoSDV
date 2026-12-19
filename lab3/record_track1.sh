#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "$0")/.." && pwd)
if (( $# > 1 )); then
    echo "Usage: $0 [output_bag_directory]" >&2
    exit 2
fi
revision=$(git -C "$root" rev-parse --short HEAD)
if [[ -n $(git -C "$root" status --porcelain --untracked-files=no) ]]; then
    revision+=-dirty
fi
output=${1:-"$root/lab3/bags/track1_$(date +%Y_%m_%d-%H_%M_%S)_$revision"}
mkdir -p -- "$(dirname -- "$output")"
mapfile -t topics < "$root/src/lab/autosdv_lab3/config/record/run_topics.txt"
extra=(
    /rosout /diagnostics /diagnostics_graph/struct /diagnostics_graph/status
    /parameter_events /system/operation_mode/availability
    /system/fail_safe/mrm_state /system/emergency/hazard_status /api/fail_safe/mrm_request/list
    /map/vector_map /goal_pose /planning/mission_planning/goal
    /initialpose3d /localization/twist_estimator/twist_with_covariance
    /localization/pose_twist_fusion_filter/biased_pose_with_covariance
    /track1/ndt_test/{status,correction}
    /track1/stages/{status,limit} /planning/scenario_planning/max_velocity_default
    /localization/pose_estimator/exe_time_ms
    /localization/pose_estimator/initial_pose_with_covariance
    /localization/pose_estimator/initial_to_result_distance
    /localization/pose_estimator/initial_to_result_relative_pose
    /localization/pose_twist_fusion_filter/pose_instability_detector/debug/diff_pose
    /perception/object_recognition/{detection/objects,detection/irregular_object/objects,tracking/objects,objects}
    /perception/obstacle_segmentation/pointcloud /sensing/lidar/concatenated/pointcloud
    /planning/scenario_planning/lane_driving/behavior_planning/{path_with_lane_id,path}
    /planning/scenario_planning/lane_driving/motion_planning/{path_smoother/path,path_optimizer/trajectory}
    /planning/scenario_planning/{lane_driving/trajectory,current_max_velocity,max_velocity_candidates}
    /planning/scenario_planning/status/stop_reasons /planning/trajectory
    /planning/planning_factors/{stop_line,obstacle_stop,obstacle_slow_down,obstacle_cruise,goal_planner}
    /planning/planning_validator/validation_status /control/control_validator/validation_status
    /control/trajectory_follower/control_cmd /control/command/emergency_cmd /system/emergency/control_cmd
    /control/trajectory_follower/lateral/{predicted_trajectory,diagnostic}
    /control/autonomous_emergency_braking/debug/rss_distance
    /vehicle/status/{control_mode,gear_status}
    /autosdv/actuator_node/debug/{mode,esc_state,pwm_values,control_values,pid_values}
)
echo "Recording Track 1 to $output. Stop this recorder before shutting down the stack."
exec ros2 bag record --qos-profile-overrides-path "$root/lab3/track1/record_qos.yaml" \
    -o "$output" "${topics[@]}" "${extra[@]}"
