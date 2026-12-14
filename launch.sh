#!/usr/bin/env bash
set -euo pipefail
usage() {
    echo "Usage: $0 [--map draft|v2.1|v2.1-trial|v2.2|v3.0|MAP_DIR] [--follow-line]" >&2
    exit 2
}
selection=
profile=()
while (( $# )); do
    case "$1" in
        --map)
            [[ -z $selection && -n ${2:-} && $2 != --* ]] || usage
            selection=$2
            shift 2 ;;
        --follow-line)
            (( ${#profile[@]} == 0 )) || usage
            profile=(--follow-line)
            shift ;;
        *) usage ;;
    esac
done
if [[ ${FIELD_CAR:-car_c} != car_c ]]; then
    echo "Track 1 requires the Car C chassis profile. Check FIELD_CAR." >&2
    exit 2
fi
field_map=$(python3 "$(dirname -- "$0")/lab3/track1/map_dir.py" "${selection:-draft}")
cd -- "$(dirname -- "$0")"
params=$(mktemp -d "${TMPDIR:-/tmp}/track1-field.XXXXXXXX")
if (( ${#profile[@]} )); then
    lab3/track1.sh prepare-line "$field_map" "$params/map"
    field_map=$params/map
fi
python3 lab3/track1/planning_params.py "$field_map/track.yaml" "$params" "${profile[@]}"
printf 'max_speed_kmh: 1.8\n' > "$params/speed_limit.yaml"
echo "Track 1: car_c, 0.50 m/s, map $field_map, parameters $params"
export FIELD_CAR=car_c FIELD_SPEED_CONFIG="$params/speed_limit.yaml"
exec lab3/run.sh --map "$field_map" \
    "lanelet2_map_loader_param_path:=$params/lanelet2_map_loader.param.yaml" \
    "rc_path_config_dir:=$params" "rc_corner_config_dir:=$params" \
    centerline_goals:=true use_sim_time:=false
