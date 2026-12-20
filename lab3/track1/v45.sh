#!/bin/bash
# Manual sensing, field checks and an explicit, supervised Car C driving launch.
set -eo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
cd "$repo"
if [[ ! -f install/setup.bash ]]; then
    echo "Build the AutoSDV workspace before running this field helper." >&2
    exit 1
fi
source install/setup.bash
export PYTHONPATH="$repo/lab3/track1:$repo/src/lab/autosdv_lab3:$repo/src/lab/autosdv_waypoint_lab:$repo/src/planning/autosdv_speed_limit:${PYTHONPATH:-}"
export DISPLAY="${V45_DISPLAY:-:1}"
export ZED_SERIAL=50838800
args=(--car car_c --map v4.5 --pose-source cuda_ndt --zed-serial 50838800)
action=${1:-}
mode=baseline
case "$action" in
    manual-dr|drive-dr|dry-run-dr) mode=turn_dr; action=${action%-dr} ;;
esac
ratio=150
if [[ $action == drive || $action == dry-run ]]; then
    ratio=${2-150}
    case "$ratio" in 150|160|165|175) ;; *) echo 'Use 150, 160, 165 or 175.'; exit 2 ;; esac
    if (( $# > 2 )); then echo 'Unexpected arguments.'; exit 2; fi
fi
drive=(--follow-line --no-staged --steer-ratio "$ratio" --localization-mode "$mode")
case "$action" in
 manual|drive)
    if command -v xdpyinfo >/dev/null; then xdpyinfo >/dev/null || exit 1; fi
    if pgrep -u "$(id -u)" -f '(/rviz_speed[.]py|/ndt_window[.]py|/ndt_test[.]py|[p]lay_launch .*autosdv[.]launch[.]yaml|/actuator_node([[:space:]]|$))' >/dev/null; then
      echo "Another stack may be running. Stop it first."; exit 1
    fi
    if [[ "$action" == manual ]]; then
      echo "Manual localization only. No actuator. Mode $mode"
      exec lab3/track1.sh ndt-test --mode "$mode" "${args[@]}"
    fi
    echo "Car C real actuator. Keep STOP, physical override ready. No automatic engagement."
    ./launch.sh "${args[@]}" "${drive[@]}" --dry-run
    exec ./launch.sh "${args[@]}" "${drive[@]}" ;;
 dry-run) exec ./launch.sh "${args[@]}" "${drive[@]}" --dry-run ;;
 record)
    mkdir -p ../bags
    df -h ../bags
    exec lab3/record_track1.sh "../bags/v45-uturn-$(date +%Y%m%d-%H%M%S)" ;;
 monitor|probe)
    # direnv can differ between tmux windows. Match the running NDT for all
    # three read-only tools, without modifying the driver or the parent shell.
    discovery=$(python3 lab3/track1/ndt_readback.py --observer-env)
    while IFS= read -r setting; do
        if [[ "$setting" == *=* ]]; then
            export "$setting"
        else
            unset "$setting"
        fi
    done <<< "$discovery"
    if [[ "$1" == probe ]]; then
        exec python3 lab3/track1/field_probe.py
    fi
    python3 lab3/track1/ndt_readback.py
    flags=()
    if [[ "${2:-}" == drive ]]; then flags=(--drive); fi
    lab3/track1.sh imu-check --zed-serial 50838800 "${flags[@]}"
    mkdir -p "$repo/lab3/bags"
    exec lab3/track1.sh live-log --car car_c --zed-serial 50838800 --hz 5 --out "$repo/lab3/bags/live_$(date +%Y%m%d_%H%M%S)_v45" ;;
 *) echo 'Usage: lab3/track1/v45.sh manual[-dr] | dry-run[-dr] [ratio] | drive[-dr] [ratio] | record | monitor [drive] | probe'; exit 2 ;;
esac
