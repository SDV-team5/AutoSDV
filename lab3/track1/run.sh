#!/usr/bin/env bash
# Launch the live Car B stack. Set the initial pose, route and Auto mode in RViz.
set -eu
if (( $# )); then
    echo "Usage: $0" >&2
    exit 2
fi
lab_dir=$(cd -- "$(dirname -- "$0")/.." && pwd)
map_dir="$lab_dir/maps/track1-marked-draft"
for file in pointcloud_map.pcd lanelet2_map.osm map_projector_info.yaml track.yaml; do
    if [[ ! -s "$map_dir/$file" || ! -r "$map_dir/$file" ]]; then
        echo "Missing or unreadable Track 1 map file: $map_dir/$file" >&2
        exit 1
    fi
done

# Keep this launch's parameters available to play_launch and its respawned nodes.
params=$(mktemp -d "${TMPDIR:-/tmp}/autosdv-track1-live.XXXXXXXX")
python3 "$lab_dir/track1/planning_params.py" "$map_dir/track.yaml" "$params"
export FIELD_CAR=${FIELD_CAR:-car_b}
echo "Launching $FIELD_CAR with CUDA NDT on $map_dir (parameters in $params)"
exec "$lab_dir/run.sh" --map "$map_dir" \
    "lanelet2_map_loader_param_path:=$params/lanelet2_map_loader.param.yaml" \
    "rc_path_config_dir:=$params" "rc_corner_config_dir:=$params"
