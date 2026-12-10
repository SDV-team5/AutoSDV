#!/usr/bin/env bash
# Run from the Mac. Use a fresh overlay inside the running desktop container.
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
target=${AUTOSDV_CONTAINER:-autosdv}
map=${1:-"$root/lab3/maps/track1-marked-draft"}
for file in track.yaml lanelet2_map.osm pointcloud_map.pcd map_projector_info.yaml; do
    [[ -s $map/$file ]] || { echo "Missing map file: $map/$file" >&2; exit 1; }
done
work=$(docker exec "$target" mktemp -d /tmp/track1-mtk.XXXXXX)
mkdir -p "$root/tmp/track1"
out=$(mktemp -d "$root/tmp/track1/docker-XXXXXX")
echo "Local run directory: $out"
echo "Container run directory: $work"
docker exec "$target" mkdir -p "$work/map" "$work/results"
# Preserve any course workspace already mounted inside the desktop.
COPYFILE_DISABLE=1 tar -C "$map" -cf - track.yaml lanelet2_map.osm pointcloud_map.pcd map_projector_info.yaml |
    docker exec -i "$target" tar -C "$work/map" -xf -
packages=(src/launcher/autosdv_launch src/sim/autosdv_rc_sim src/lab/autosdv_coach_lab
          src/lab/autosdv_waypoint_lab src/lab/autosdv_lab3 src/planning/autosdv_speed_limit)
COPYFILE_DISABLE=1 tar -C "$root" --exclude='__pycache__' -cf - lab3/track1.sh lab3/track1 "${packages[@]}" |
    docker exec -i "$target" tar -C "$work" -xf -

# Keep diagnostics for a failed launch as well as the trace of a complete run.
status=0
docker exec -i "$target" bash -s -- "$work" <<'IN_CONTAINER' 2>&1 | tee "$out/console.log" || status=$?
set -eo pipefail
cd "$1"
for setup in /opt/ros/humble/setup.bash /opt/autoware/1.5.0/setup.bash \
             "${AUTOSDV_HOME:-/opt/AutoSDV}/install/setup.bash" /workspace/install/setup.bash \
             /etc/profile.d/autosdv-display.sh; do
    if [[ -f $setup ]]; then source "$setup"; fi
done
export PATH="$HOME/.cargo/bin:$HOME/.local/bin:$PATH"
for command in ros2 play_launch colcon; do
    command -v "$command" || { echo "Missing command in the container: $command"; exit 2; }
done
echo "Checking the installed vehicle interface and Autoware packages"
for pkg in autoware_launch autosdv_vehicle_launch autosdv_vehicle_interface autosdv_vehicle_description individual_params; do
    ros2 pkg prefix "$pkg" || exit 2
done
params_dir=$(ros2 pkg prefix --share individual_params)
if [[ ! -r $params_dir/config/sim/autosdv_sensor_kit/imu_corrector.param.yaml ]]; then
    echo "Missing simulated vehicle parameters in $params_dir/config/sim"
    exit 2
fi
PYTHONPATH="$PWD/src/sim/autosdv_rc_sim:$PWD/src/lab/autosdv_coach_lab${PYTHONPATH:+:$PYTHONPATH}" \
    python3 -c 'import scipy.spatial, rclpy; from autosdv_rc_sim import plant_node'

echo "Building the Track 1 simulator overlay"
colcon build --paths src/launcher/autosdv_launch src/sim/autosdv_rc_sim src/lab/autosdv_coach_lab \
    --executor sequential --cmake-args -DBUILD_TESTING=OFF
source install/local_setup.bash
if [[ -z ${AUTOSDV_DATA_PATH:-} && -d ${AUTOSDV_HOME:-/opt/AutoSDV}/data/autoware_data ]]; then
    export AUTOSDV_DATA_PATH="${AUTOSDV_HOME:-/opt/AutoSDV}/data/autoware_data"
fi
echo "Starting the MTK simulation with RViz on ${DISPLAY:-the container desktop}"
bash lab3/track1.sh ros-sim --rviz --map "$PWD/map" --out "$PWD/results"
IN_CONTAINER
docker cp "$target:$work/results/." "$out/"
echo "Local logs and results: $out"
exit "$status"
