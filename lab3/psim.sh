#!/bin/bash
# Practise the baseline lap, a supplied planning map, or the Track 1 speed-zone case.
set -eu
invocation_dir=$PWD
cd "$(git rev-parse --show-toplevel)"
map_dir="$PWD/lab3/map"
speed_config="$PWD/src/planning/autosdv_speed_limit/config/speed_limit.yaml"
if [[ $# -eq 1 && $1 == --speed-zone ]]; then
    mkdir -p "$PWD/tmp"
    scenario_dir=$(mktemp -d "$PWD/tmp/speed-zone.XXXXXX")
    trap 'rm -rf -- "$scenario_dir"' EXIT
    cp "$map_dir"/{lanelet2_map.osm,pointcloud_map.pcd,map_projector_info.yaml} "$scenario_dir/"
    python3 -m autosdv_lab3.lanelet_speed "$scenario_dir" --lanelet 14=2
    speed_config="$scenario_dir/speed_limit.yaml"
    echo "max_speed_kmh: 3.0" > "$speed_config"
    map_dir="$scenario_dir"
elif [[ $# -eq 2 && $1 == --map && -n $2 ]]; then
    map_dir=$2
    if [[ $map_dir != /* ]]; then
        map_dir="$invocation_dir/$map_dir"
    fi
elif [[ $# -ne 0 ]]; then
    echo "Usage: $0 [--speed-zone | --map MAP_DIR]" >&2
    exit 2
fi
for file in lanelet2_map.osm map_projector_info.yaml pointcloud_map.pcd; do
    if [[ ! -r "$map_dir/$file" ]]; then
        echo "Missing planning map file: $map_dir/$file" >&2
        exit 1
    fi
done
play_launch launch autosdv_lab3 lab3_planning_sim.launch.xml "map_path:=$map_dir" "speed_limit_config:=$speed_config"
