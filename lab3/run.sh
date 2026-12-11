#!/bin/bash
# Car B's live stack. The default map is the Lab 3 lap. Track 1 supplies its own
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
<<<<<<< Updated upstream
if [[ -n ${DISPLAY:-} ]]; then rviz=true; else rviz=false; fi
exec play_launch launch autosdv_launch autosdv.launch.yaml \
    vehicle_id:=car_b \
    "map_path:=$map_dir" \
=======
if [ -n "$DISPLAY" ]; then rviz=true; else rviz=false; fi
play_launch launch autosdv_launch autosdv.launch.yaml \
    vehicle_id:=car_c \
    map_path:=$PWD/lab3/map \
>>>>>>> Stashed changes
    use_gnss:=false \
    use_ntrip:=false \
    pose_source:=cuda_ndt \
    "ndt_param_file:=$cfg/ndt_indoor_builtin.param.yaml" \
    "cuda_ndt_param_file:=$cfg/ndt_indoor_builtin.param.yaml" \
    "ndt_voxel_grid_param_file:=$cfg/localization/voxel_grid_robin_w.param.yaml" \
    "ndt_random_downsample_param_file:=$cfg/localization/random_downsample_robin_w.param.yaml" \
    "pointcloud_map_filter_param_path:=$cfg/pointcloud_map_filter_indoor.param.yaml" \
    planning_profile:=rc \
    use_speed_limit:=true \
    "speed_limit_config:=$PWD/src/planning/autosdv_speed_limit/config/speed_limit.yaml" \
    rviz:=$rviz \
    rviz_respawn:=true "$@"
