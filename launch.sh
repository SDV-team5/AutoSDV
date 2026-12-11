#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
FIELD_CAR=${FIELD_CAR:-car_c}

cfg="$PWD/src/lab/autosdv_lab3/config"
field_map="$PWD/lab3/maps/track1-marked-draft"

case "$FIELD_CAR" in
  car_b|car_c)
    params=$(mktemp -d "${TMPDIR:-/tmp}/track1-field.XXXXXXXX")
    python3 lab3/track1/planning_params.py "$field_map/track.yaml" "$params"
    printf 'max_speed_kmh: 1.8\n' > "$params/speed_limit.yaml"
    exec play_launch launch autosdv_launch autosdv.launch.yaml \
      "vehicle_id:=$FIELD_CAR" \
      "map_path:=$field_map" \
      "lanelet2_map_loader_param_path:=$params/lanelet2_map_loader.param.yaml" \
      "rc_path_config_dir:=$params" "rc_corner_config_dir:=$params" \
      use_gnss:=false use_ntrip:=false \
      pose_source:=cuda_ndt \
      "ndt_param_file:=$cfg/ndt_indoor_builtin.param.yaml" \
      "cuda_ndt_param_file:=$cfg/ndt_indoor_builtin.param.yaml" \
      "ndt_voxel_grid_param_file:=$cfg/localization/voxel_grid_robin_w.param.yaml" \
      "ndt_random_downsample_param_file:=$cfg/localization/random_downsample_robin_w.param.yaml" \
      "pointcloud_map_filter_param_path:=$cfg/pointcloud_map_filter_indoor.param.yaml" \
      planning_profile:=rc use_speed_limit:=true \
      "speed_limit_config:=$params/speed_limit.yaml" \
      use_sim_time:=false rviz:=true rviz_respawn:=true
    ;;
  *) echo '車號未確認，尚未啟動。' >&2; exit 2 ;;
esac
