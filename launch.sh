#!/usr/bin/env bash
set -euo pipefail
usage() {
    echo "Usage: $0 [--map draft|v2.1|v2.1-trial|v2.2|v3.0|v3.1|v3.2|MAP_DIR] [--follow-line] [--staged] [--zed-serial SN]" >&2
    exit 2
}
selection=
profile=()
staged=false
while (( $# )); do
    case "$1" in
        --map)
            [[ -z $selection && -n ${2:-} && $2 != --* ]] || usage
            selection=$2
            shift 2 ;;
        --staged)
            staged=true
            shift ;;
        --zed-serial)
            [[ -n ${2:-} ]] || usage
            export ZED_SERIAL="$2"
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
speed_file=$params/speed_limit.yaml
if $staged; then
    python3 -c 'from autosdv_speed_limit.speed_limit import staged_limit' || {
        echo 'Build autosdv_speed_limit and source install/setup.bash before using --staged.' >&2
        exit 1
    }
    speed_file=$params/track1_stages.yaml
    lab3/track1.sh stages --map "$field_map" --write-config "$speed_file"
    echo "Staged mode holds zero until the stages terminal grants permission."
else
    printf 'max_speed_kmh: 1.8\n' > "$speed_file"
    echo "Track 1 field cap 0.50 m/s"
fi
if (( ${#profile[@]} )); then
    lab3/track1.sh prepare-line "$field_map" "$params/map"
    field_map=$params/map
fi
python3 lab3/track1/planning_params.py "$field_map/track.yaml" "$params" "${profile[@]}"
echo "Track 1 car_c, map $field_map, parameters $params"
export FIELD_CAR=car_c FIELD_SPEED_CONFIG="$speed_file"
exec lab3/run.sh --map "$field_map" \
    "lanelet2_map_loader_param_path:=$params/lanelet2_map_loader.param.yaml" \
    "rc_path_config_dir:=$params" "rc_corner_config_dir:=$params" \
    centerline_goals:=true use_sim_time:=false
