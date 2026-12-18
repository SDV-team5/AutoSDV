#!/bin/bash
# Step 1: the sensors and the vehicle interface, for the mapping drive. Teams 4-6: car_c.
set -eu
cd "$(dirname -- "$0")/.."
if (( $# )); then
    if [[ $# != 2 || $1 != --zed-serial ]]; then
        echo "Usage: $0 [--zed-serial SN]" >&2
        exit 2
    fi
    export ZED_SERIAL="$2"
fi
unset DISPLAY LD_PRELOAD   # the ZED does not open from a VNC terminal otherwise
echo "Mapping with vehicle_id:=car_c (fixed chassis, using the Car C camera setting)."
exec python3 lab3/track1/zed_serial.py --car car_c play_launch launch autosdv_lab3 lab3_mapping.launch.xml
