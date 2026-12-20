#!/bin/bash
# Track 1 simulation tools, run from a sourced ROS workspace or a local Python with NumPy and PyYAML.
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
export PYTHONPATH="$root/src/lab/autosdv_waypoint_lab:$root/src/lab/autosdv_lab3:$root/src/planning/autosdv_speed_limit${PYTHONPATH:+:$PYTHONPATH}"
if [[ ${1:-} == turn-bench ]]; then
    shift
    exec python3 "$root/lab3/track1/turn_localization_bench.py" "$@"
fi
if [[ ${1:-} == stage-bench ]]; then
    shift
    exec python3 "$root/lab3/track1/stage_bench.py" "$@"
fi
if [[ ${1:-} == stages || ${1:-} == benchmark || ${1:-} == rviz_speed ]]; then
    command_name=$1
    shift
    exec python3 "$root/lab3/track1/$command_name.py" "$@"
fi
if [[ ${1:-} == ndt-test ]]; then
    shift
    exec python3 "$root/lab3/track1/ndt_test.py" "$@"
fi
if [[ ${1:-} == live-log ]]; then
    shift
    exec python3 "$root/lab3/track1/live_log.py" "$@"
fi
if [[ ${1:-} == check-planning ]]; then
    shift
    exec python3 "$root/lab3/track1/check_planning.py" "$@"
fi
if [[ ${1:-} == imu-check ]]; then
    shift
    exec python3 "$root/lab3/track1/imu_check.py" "$@"
fi
if [[ ${1:-} == watch-localization ]]; then
    shift
    exec python3 "$root/lab3/track1/watch_localization.py" "$@"
fi
if [[ ${1:-} == prepare-line ]]; then
    shift
    exec python3 "$root/lab3/track1/follow_line.py" "$@"
fi
if [[ ${1:-} == compare-turns ]]; then
    shift
    exec python3 "$root/lab3/track1/compare_turns.py" "$@"
fi
if [[ ${1:-} == marked-bench ]]; then
    shift
    exec python3 "$root/lab3/track1/marked_bench.py" "$@"
fi
if [[ ${1:-} == ros-sim ]]; then
    shift
    exec python3 "$root/lab3/track1/ros_sim.py" "$@"
fi
exec python3 "$root/lab3/track1/bench.py" "$@"
