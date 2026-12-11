# Lab 3 team scripts

Run them from your clone of AutoSDV, in a terminal where direnv has loaded the
environment (`cd` into the clone), for example `lab3/record_map.sh`. Each script is a
few lines around one standard command; read it before you run it.

| folder | holds | in git |
|---|---|---|
| `lab3/map/` | your map: `pointcloud_map.pcd`, `lanelet2_map.osm`, `map_projector_info.yaml`, `lab3_map.yaml` | yes, commit it |
| `lab3/bags/` | recordings (mapping bag, replays, laps) | no |
| `lab3/glim/` | GLIM's output | no |

Team 5's `lab3-develop-tuning` baseline (`6241b43`) selects `car_b`. Its live
run selects CUDA NDT; its replay selects built-in NDT. Both active backends
receive `ndt_indoor_builtin.param.yaml`.

## Track 1 speed change in the planning simulator

Run `lab3/psim.sh` for the baseline, then exit the simulator and run
`lab3/psim.sh --speed-zone` with the same starting pose and goal. The second
run uses a temporary copy of the tuning branch map with lanelet 14 limited to
2 km/h. Its temporary global cap of 3 km/h keeps the effective limits on
lanelets 51 → 14 → 68 at 3 → 2 → 3 km/h. The baseline reads the team cap of
6.75 km/h from the checkout. Compare planned and simulated vehicle
speed against position at both boundaries. Both runs use the RC planning profile.

## Final project — MTK corridor

The four scored segments, in driving order, are parking and departure, the
4 × 4 m elevator U-turn, obstacle handling, and speed control. The final brief
allows stopping for a temporary obstacle and continuing after its removal.
This implementation uses that option. The Team 5 Lab 3 map covers the same site.
The practice layout uses its own frame. The December 8 MTK rebuild contains a
Local-projector point cloud and a mapping bag. Its survey frame differs from the
old loop frame. Register the road geometry and identify the challenge marks in
the new frame before using the course coordinates for a field run.

### Track 1 on the car

From the repository root on Car C, run the following on the Track 1 branch.
Build once after updating the checkout so ROS loads the updated launch files.

```sh
git submodule update --init --recursive
just setup-autoware-data
just build
source install/setup.bash
./launch.sh
```

The field launcher selects Car C, CUDA NDT, the car's actuator calibration and
a 1.8 km/h (0.50 m/s) speed cap. For Car B at that same field speed, use
`FIELD_CAR=car_b ./launch.sh`. The separate `lab3/track1/run.sh` defaults to
Car B and the Lab 3 speed-limit file at 6.75 km/h.

The marked OSM contains explicit reference paths through the parking bays,
elevator and obstacle corridor. When editing those lane boundaries, check the
reference paths against the new edges. Track 1 samples the behavior path every
0.10 m and the elastic band and path optimizer every 0.20 m. The optimizer uses
3 cm of preferred road clearance and a 1 cm hard margin. It checks the vehicle
footprint at the road edge. The field MPC permits up to 68°/s of tire steering
at low speed, within the nominal command gate's 1.20 rad/s limit. The parameters
used by the car and planning simulator are in [cornering.yaml](track1/cornering.yaml).

1. Place the car on the confirmed start mark. In RViz, use **2D Pose Estimate**
   at the car's actual position and heading. Wait for the live LiDAR scan to
   align with the mapped walls. The draft start faces along negative map X.
2. In a second terminal with the same workspace sourced, run
   `lab3/record_lap.sh` before sending the first goal.
3. Set a **2D Goal Pose** for the first parking bay on lanelet `2113` and check
   the planned path. Select **Auto** in the Autoware panel when available. At
   arrival, hold for 3 s, then clear the route and repeat on lanelet `2157`.
   After that dwell, set the finish goal, check the planned U-turn and engage
   the final leg. The operator supplies each goal. The car uses its live
   perception for the removable obstacle.
4. At the finish, wait for standstill. Stop the recorder with Ctrl-C first,
   then stop the launcher. The lap bag is under `lab3/bags/`.

The parking boxes and finish pose are provisional until matched to the physical
marks. [Marked course](maps/track1-marked-draft/track.yaml)

### Team 5 MTK simulation baseline

The marked December 8 map, both parking poses and the provisional challenge
marks are in `lab3/maps/track1-marked-draft/`. From the repository root, with
the `autosdv` desktop container running, reproduce the two-parking-stop run with:

```sh
bash lab3/track1/docker-sim.sh
```

The wrapper copies the marked map and builds a fresh simulation overlay.
It saves each run in `tmp/track1/docker-*/`. The baseline completed the
Autoware loop and passed 7 of 8 checks. Both parking stops, obstacle handling,
the U-turn (0.150 m observed wall clearance), the 1.48 s high-speed hold and
the finish (0.076 m error) passed. At the final corner exit the measured
speed peaked at 1.0293 m/s while the vehicle was outside the straight's
0.30 m lateral tolerance. The pre-straight speed check remains open for
field verification. See [the recorded metrics](track1/baseline/metrics.json).

From the repository root, run the following with Python 3.10+, NumPy and PyYAML.

```sh
lab3/track1.sh --out tmp/track1/nominal
lab3/track1.sh --pose-noise 0.02 --seed 5 --out tmp/track1/noise
lab3/track1.sh --keep-obstacle --out tmp/track1/blocked
```

Each run writes the measured poses and speeds to `trace.csv`, the checks to
`metrics.json`, and a synthetic planning map to `map/`. Use a separate output
directory per experiment. The bench reuses the Lab 2 kinematic bicycle, steering
lag, acceleration limits and reference path tracker. It drives one continuous
route. The obstacle is supplied by the scenario. The speed bump is a marked
crossing on a flat plane; suspension, wheel slip, perception and NDT need
separate validation. The older `psim.sh --speed-zone` remains a low-speed
regression on the previous Team 5 map.

| Segment | Practice scenario and measurement |
|---|---|
| Parking | Approach along the 24 m corridor, shift right into the synthetic bay, hold the **entire footprint** inside for 3 s, then depart left. The dwell and bay coordinates are practice choices. |
| U-turn | Cross the elevator gate inbound and outbound on opposite headings. Track body corners against the 4 × 4 m boundary. The gate opening allows the body to straddle the entry edge while crossing. The synthetic arc radius is 1.1 m. |
| Obstacle | On the 25 m straight, stop with positive clearance to a 0.30 m test box. Remove it after 2 s at rest, then verify passage. In the persistent-box control, success means the car stays stopped through the observation window. |
| Speed | Cap segments 1–3 at 1 m/s. In segment 4, target 1 m/s over the first 10 m and across the bump, accelerate in the remaining 17.5 m, hold near 3 m/s for at least 1 s, then stop. Report measured speed, time and end-position error. |

Internal tolerances are in `track1/bench.py`. A speed sample of 2.95–3.01 m/s
counts toward the high-speed hold. The measurement must be continuous. The PDF
specifies 1 m/s average and 3 m/s maximum across two subsegments; this first
test measures the average on the approach to the bump and also retains the full
trace for any updated grading convention.

### Autoware planning simulator

For an interactive baseline on a supplied planning map, use
`lab3/psim.sh --map MAP_DIR`. The folder must contain the PCD, projector YAML
and `lanelet2_map.osm` in the same coordinate frame. An optional `track.yaml`
holds the simulator start and goal poses. Use the registered old loop to check
baseline routing, then the surveyed four-segment lanelets for the final mission.

In a built ROS/Autoware workspace with the modified launch files installed,
run `lab3/track1.sh ros-sim --out tmp/track1`. The runner starts a headless RC
simulator on a dedicated localhost domain, requests a parking goal and a final
goal, and records odometry. It releases the parking goal after a measured dwell.
A simulated stationary object feeds planning on `/track1/sim/objects`. The
scenario removes it after a measured stop; Autoware plans and controls the car.
The scenario uses a 0.5 m velocity-smoother sampling interval. Each run has
its own subdirectory with logs, trace and metrics. The RC speed publisher for
this test uses the segment 4 ceiling of 10.8 km/h. The existing Lab 3 vehicle
speed-limit node enforces 10 km/h. Resolve the on-car limit with the TA before
the 3 m/s field test.

### Rebuilt map and demonstration

Survey the four pairs of segment marks with headings, the parking-box corners,
elevator gate and turning envelope, obstacle location, bump edges and finish
line in the new map frame. Replace the provisional geometry and verify the
speed tags and connected road lanelets in planning simulation. Check localization
and the obstacle signal on a recorded bag before tuning on the car.

The Dec 22 demo has 15 minutes. Capture a continuous attempt and retain
segment-level evidence for retries. The brief allows up to three attempts to
start over each segment and up to 20 bonus points for a single round without
restart or repositioning. Prepare the team repository archive, modified map,
lap bags, short video, presentation and teamwork review for submission.
