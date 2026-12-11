FIELD_CAR=car_c

cfg="$PWD/src/lab/autosdv_lab3/config"
field_map="$PWD/lab3/maps/track1-marked-draft"
field_limit=$(mktemp /tmp/track1-field-speed.XXXXXX)
printf 'max_speed_kmh: 1.8\n' > "$field_limit"

case "$FIELD_CAR" in
  car_b|car_c)
    play_launch launch autosdv_launch autosdv.launch.yaml \
      "vehicle_id:=$FIELD_CAR" \
      "map_path:=$field_map" \
      use_gnss:=false use_ntrip:=false \
      pose_source:=cuda_ndt \
      "ndt_param_file:=$cfg/ndt_indoor_builtin.param.yaml" \
      "cuda_ndt_param_file:=$cfg/ndt_indoor_builtin.param.yaml" \
      "ndt_voxel_grid_param_file:=$cfg/localization/voxel_grid_robin_w.param.yaml" \
      "ndt_random_downsample_param_file:=$cfg/localization/random_downsample_robin_w.param.yaml" \
      "pointcloud_map_filter_param_path:=$cfg/pointcloud_map_filter_indoor.param.yaml" \
      planning_profile:=rc use_speed_limit:=true \
      "speed_limit_config:=$field_limit" \
      use_sim_time:=false rviz:=true rviz_respawn:=true
    ;;
  *) echo '車號未確認，尚未啟動。' ;;
esac
