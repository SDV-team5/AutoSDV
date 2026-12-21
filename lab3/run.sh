#!/bin/bash
# The live Lab 3 stack. The default map is the Lab 3 lap. Track 1 supplies its own
# map and path-planning parameters via --map MAP_DIR [launch arguments...].
set -eu
root=$(cd -- "$(dirname -- "$0")/.." && pwd)
map_dir="$root/lab3/map"
if (( $# )); then
    if [[ $1 != --map || $# -lt 2 || -z ${2:-} ]]; then
        echo "Usage: $0 [--map MAP_DIR [name:=value ...]]" >&2
        exit 2
    fi
    map_dir=$(cd -- "$2" && pwd)
    shift 2
fi
cd -- "$root"
cfg=$PWD/src/lab/autosdv_lab3/config
ndt=$cfg/ndt_indoor_builtin.param.yaml
grid=$cfg/localization/voxel_grid_robin_w.param.yaml
sample=$cfg/localization/random_downsample_robin_w.param.yaml
if [[ -n ${FIELD_NDT_DIR:-} ]]; then
    ndt=$FIELD_NDT_DIR/ndt.param.yaml
    grid=$FIELD_NDT_DIR/voxel_grid.param.yaml
    sample=$FIELD_NDT_DIR/random_downsample.param.yaml
fi
if [[ -n ${DISPLAY:-} ]]; then rviz=true; else rviz=false; fi
exec python3 lab3/track1/zed_serial.py --car "${FIELD_CAR:-car_c}" \
    --config "${FIELD_CONFIG:-launch.yaml}" \
    play_launch launch autosdv_launch autosdv.launch.yaml \
    "map_path:=$map_dir" \
    use_gnss:=false \
    use_ntrip:=false \
    "pose_source:=${FIELD_POSE_SOURCE:-cuda_ndt}" \
    "ndt_param_file:=$cfg/ndt_indoor_builtin.param.yaml" \
    "cuda_ndt_param_file:=$ndt" \
    "ndt_voxel_grid_param_file:=$grid" \
    "ndt_random_downsample_param_file:=$sample" \
    "pointcloud_map_filter_param_path:=$cfg/pointcloud_map_filter_indoor.param.yaml" \
    planning_profile:=rc \
    use_speed_limit:=true \
    "speed_limit_config:=${FIELD_SPEED_CONFIG:-$PWD/src/planning/autosdv_speed_limit/config/speed_limit.yaml}" \
    rviz:=$rviz \
    rviz_respawn:=true "$@"
