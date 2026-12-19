#!/bin/bash
# Step 4: the stack of run.sh without sensor drivers or motor, on the bag's clock, for a
# replay (lab3/play_bag.sh in another terminal). Keep the settings as in run.sh.
set -euo pipefail
caller=$PWD
cd -- "$(dirname -- "$0")/.."
cfg=$PWD/src/lab/autosdv_lab3/config
map=$PWD/lab3/map
matcher=ndt
speed_config=$PWD/src/planning/autosdv_speed_limit/config/speed_limit.yaml
ndt=$cfg/ndt_indoor_builtin.param.yaml
grid=$cfg/localization/voxel_grid_robin_w.param.yaml
extra=()
if [[ ${1:-} == --track1 ]]; then
    shift
    choice=draft
    if [[ ${1:-} == --map && -n ${2:-} ]]; then
        choice=$2
        shift 2
    fi
    resolver=$PWD/lab3/track1/map_dir.py
    map=$(cd -- "$caller" && python3 "$resolver" "$choice")
    params=$(mktemp -d "${TMPDIR:-/tmp}/track1-replay.XXXXXXXX")
    trap 'rm -rf -- "$params"' EXIT
    python3 lab3/track1/planning_params.py "$map/track.yaml" "$params"
    printf 'max_speed_kmh: 1.8\n' > "$params/speed_limit.yaml"
    speed_config=$params/speed_limit.yaml
    extra=("lanelet2_map_loader_param_path:=$params/lanelet2_map_loader.param.yaml"
           "rc_path_config_dir:=$params" "rc_corner_config_dir:=$params" centerline_goals:=true)
    if [[ ${1:-} == --candidate ]]; then
        shift
        python3 - "$ndt" "$grid" "$params" <<'PY'
from pathlib import Path
import sys
import yaml

ndt, grid, out = map(Path, sys.argv[1:])
for path in (ndt, grid):
    data = yaml.safe_load(path.read_text())
    params = data['/**']['ros__parameters']
    if path == ndt:
        params['ndt']['resolution'] = 1.45
    else:
        for axis in 'xyz':
            params['voxel_size_' + axis] = 0.16
    (out / path.name).write_text(yaml.safe_dump(data))
PY
        ndt=$params/${ndt##*/}
        grid=$params/${grid##*/}
    fi
    if [[ ${1:-} == --cuda ]]; then
        shift
        matcher=cuda_ndt
    fi
fi
if (( $# )); then
    echo "Usage: $0 [--track1 [--map draft|v2.1|v2.1-trial|v2.2|v3.0|v3.1|v3.2|v3.3|v3.4|v4.1|v4.2|v4.3|DIR] [--candidate] [--cuda]]" >&2
    exit 2
fi
python3 lab3/track1/zed_serial.py --car car_c --replay \
    play_launch launch autosdv_launch autosdv.launch.yaml \
    "map_path:=$map" \
    use_gnss:=false \
    use_ntrip:=false \
    "pose_source:=$matcher" \
    "ndt_param_file:=$ndt" \
    "cuda_ndt_param_file:=$ndt" \
    "ndt_voxel_grid_param_file:=$grid" \
    ndt_random_downsample_param_file:=$cfg/localization/random_downsample_robin_w.param.yaml \
    pointcloud_map_filter_param_path:=$cfg/pointcloud_map_filter_indoor.param.yaml \
    planning_profile:=rc \
    use_speed_limit:=true \
    "speed_limit_config:=$speed_config" \
    launch_sensing_driver:=false \
    launch_vehicle_interface:=false \
    is_simulation:=true \
    use_sim_time:=true \
    rviz:=true \
    rviz_respawn:=false "${extra[@]}"
