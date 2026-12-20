#!/bin/bash
# Step 1: record the mapping bag into lab3/bags/rosbag2_<date>-<time>.
set -eu
cd -- "$(dirname -- "$0")/.."
topics=()
while IFS= read -r topic || [[ -n "$topic" ]]; do
    topics+=("$topic")
done < src/lab/autosdv_lab3/config/record/map_topics.txt
mkdir -p lab3/bags
cd lab3/bags
echo "Recording the active sensors. Verify vehicle_id:=car_c in the lab3/mapping.sh terminal."
exec ros2 bag record "${topics[@]}" /diagnostics
