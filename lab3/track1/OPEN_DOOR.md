# Track 1 map choices for December 20

| Map | Direction at the elevator | Scan | Main arc radius |
|---|---|---|---|
| v3.2 | Clockwise | December 14 | 1.270 m |
| v3.3 | Clockwise | December 14 | 1.375 m |
| v3.4 | Compact clockwise | December 14 (v3.2) | 1.020 m |
| v4.1 | Clockwise | December 19, open door | 1.375 m |
| v4.2 | Counterclockwise | December 19, open door | 1.375 m |
| v4.3 | Compact clockwise | December 19, open door | 1.020 m |
| v4.4 | Wider clockwise entry | December 19, open door | 1.090 m |
| v4.5 | Left-offset clockwise entry | December 19, open door | 1.150 m |

See the [v4.4 field notes](V44_FIELD_NOTES.md), [v4.5 geometry and steering trials](V44_TURN_ANALYSIS.md)
and [v4.5 U-turn starting pose](figures/v45-uturn-start.png).
The core turn is 1.04 m wide on v4.4 and 1.18 m on v4.5.

The six U-turn lanelets in v3.3, v3.4 and the v4 maps have a 1.26 km/h (0.35 m/s)
limit. On v3.3, the lane widens from 0.70 m to about 0.89 m. The wider arc starts
earlier and the approach and exit blend into the two corridor legs.
The first left turn, parking stops and speed section retain their geometry.
Use v3.3 and v4.1 for a clockwise comparison. v4.2 reverses the loop and
changes both connections to keep the same travel direction elsewhere.

## Compact turn on the v3.2 scan (v3.4)

[Compare the manual trajectory with v3.4](figures/v34-manual.png).

Select `./launch.sh --map v3.4 --follow-line`. Use the v3.2 coordinate
frame for initialization and goals. The December 14 PCD and projector
files are byte-identical to v3.2. The PCD still includes the object
reported removed on the return leg. Check alignment against fixed walls.

The approach runs straight for about 4 m before steering begins 1.33 m
inside the nominal lobby. The 1.02 m clockwise arc uses the same radius as
v4.3. A 0.65 m straight links the steering transitions on exit. The return
then runs straight past the former object location. For a short test, a
goal on 2255 is near (−22.06, 3.58), heading +85.8° from map +X.
Verify the actual rear axle pose, heading and route before enabling Auto.

![v3.4 compact path over the v3.2 scan](figures/v34-compact.png)

Each prepared route finished all 33 perturbed bicycle trials in bounds.
Minimum simulated body clearance to the original wall slice was 0.290 m
on v3.2 and 0.362 m on v3.4. Excluding only the presumed object region
from the clearance calculation gave 0.410 m on v3.4. This sensitivity
check omitted points with 0.22 < x < 0.50 and 2.8 < y < 4.0 in metres
relative to the lobby centre and aligned with the course. The result
is an estimate. The deployed PCD is unchanged.

The separate steering sweep stayed in bounds at 1.10 m minimum achievable
radius and left the lane at 1.15 m for all three lags. Verify Car C steering
and NDT in the field. The bicycle model does not test NDT convergence.

```bash
out=$(mktemp -d)
lab3/track1.sh prepare-line v3.2 "$out/v3.2"
lab3/track1.sh prepare-line v3.4 "$out/v3.4"
lab3/track1.sh compare-turns --elevator --map "$out/v3.2" --map "$out/v3.4" --out "$out/turns.csv"
```

## Car C steering trial on v3.4

Start with the car stopped and Auto disengaged. Use the sourced vehicle workspace.
The trial keeps the installed Car C profile intact and changes the ratio in a
temporary copy. A normal launch without `--steer-ratio` uses the installed
settings, including the ordinary Stage 4 speed profile.

```bash
./launch.sh --car car_c --map v3.4 --follow-line --no-staged --steer-ratio 150 --dry-run
./launch.sh --car car_c --map v3.4 --follow-line --no-staged --steer-ratio 150
```

Wait for `Verified Car C steering ratio 150.0 and 0.349 rad limit`. The RViz
speed node withholds its heartbeat until the actuator parameters match. A
dry run only checks the prepared files. The trial caps speed requests at
0.35 m/s throughout the route. Measure actual wheel speed separately.
This RViz mode has no Enter prompt. Verify localization and the short goal
before engaging Auto.

Use 132 for a low-speed baseline. Test both steering directions in a clear
area with manual takeover available before trying the elevator. Check for
binding, overshoot and speed surges. Stop and restart between trials.
The optional ratios 150, 160, 165 and 175 require physical calibration.
At 175 the estimated full-lock commands are 325 and 475 counts, only
five counts inside the configured range. The actual steering linkage
may reach its stop sooner. Verify free travel in both directions with
propulsion disabled before any driving trial. Keep the map and localization
unchanged when comparing steering response. Compare
wheel distance divided by absolute IMU yaw change in radians over a steady
arc with the 1.02 m reference. Steering status echoes the command.
Do not use the Lab 2 PWM-offset fit directly here, as it omits the 13-count
deadband.

## Car C localization trials

These optional RViz modes cap speed requests at 0.35 m/s across the entire map.
Use the sourced vehicle workspace with NumPy, SciPy and PyYAML. Both modes
can run without a steering override. Keep the ratio fixed between trials.

```bash
python3 -c 'import numpy, scipy.spatial, yaml'
./launch.sh --car car_c --map v3.4 --follow-line --no-staged --steer-ratio 150 --localization-mode adaptive --dry-run
./launch.sh --car car_c --map v3.4 --follow-line --no-staged --steer-ratio 150 --localization-mode adaptive
```

Monitor from another sourced shell.

```bash
ros2 topic echo /track1/localization/status --qos-durability transient_local
ros2 topic echo /track1/stages/status
```

1. Select **STOP**, keep the vehicle stationary on the straight before the
   lobby, verify steering readback and initialize in RViz. Allow at least
   8–10 seconds. Wait for repeated `FUSED` reports, a current stage heartbeat,
   stable heading and good wall and rear axle alignment. Selecting Auto
   prematurely cancels sampling. Return to STOP to restart it. The bridge
   never engages Auto. Use a short goal on 2255 for the first trial.
2. Test in a closed, clear area with a dedicated operator ready to stop.
   Confirm manual takeover and stopping at low speed before the turn.
   RViz mode has no Enter gate. Engage Auto only after checking the route.
   Monitor actual motion and localization throughout. Take over on drift,
   unexpected rotation, stale data or a fault. A zero speed request alone
   cannot guarantee a stop. Disengage Auto before diagnosing a hold.
3. Stop and disengage Auto before shutting down. Repeat with
   `--localization-mode turn_dr` (alias `turn_drl`). To compare with unmodified
   localization at the same cap, keep the steering trial and use `baseline`.
   Omitting both options restores normal speed settings.

### Stationary calibration and recovery

Only these trials use private EKF and gyro odometer inputs. The NDT matcher
and original IMU topics remain active. Record from another sourced shell with
`bash lab3/record_track1.sh`. The run topic list also includes the localization
status, trial IMU, verified pose, stage request, stage status and default limit.

The bridge learns an offset only in STOP with wheel speed below 0.03 m/s,
a stationary LiDAR scene and consistent accepted NDT observations. Normal
calibration uses two 1.5 s windows. Offsets above 0.3°/s or fault recovery
require three 2 s windows, with the last reserved for validation. An already
verified offset interrupted by vibration in STOP may be reconfirmed unchanged
over 3 s. Signals beyond ±6°/s, flat readings, inconsistent medians, missing
observations and excessive noise prevent calibration. These are experimental
limits for the low-speed trial. Nothing is written to the camera or its profile.

Status updates at about 2 Hz show the base_link gyro input, stationary estimate,
applied bias, residual (estimate minus bias), and actual output in degrees/s.
A zero output at rest can result from stationary suppression. Check the
residual too. `lab3/track1.sh imu-check --drive` still checks the upstream
sensor without trial compensation. Investigate a large offset even if the
trial reports FUSED. Verify yaw sign and magnitude against LiDAR during a
supervised manual turn before trusting a compensated stream. A stationary
test cannot establish the sensor's response in motion.

During a drive the offset is frozen. The bridge compares time-aligned wheel
and gyro integrals with LiDAR position and heading changes over about 1–1.6 s.
An angular discrepancy above 4° or displacement discrepancy above 0.20 m
requests zero and invalidates the calibration. Stop the vehicle, disengage
Auto and select STOP before rechecking. Sensor or localization faults may
also require reinitialization on the straight. A fresh initialization discards
the calibration.

### Localization during the turn

The EKF continues to use wheel speed and yaw rate. In the turn a planar wall
match on the same LiDAR scan provides an alternative pose measurement. It
shares the map, sensor and EKF seed with NDT and can also fail. Weak wall
geometry, excessive corrections or large residuals invalidate that measurement.

- `adaptive` checks timestamped NDT against EKF pose and attitude, also
  checking wall agreement in the turn. `DEGRADED` uses accepted wall fixes.
  `RECOVERY` requires four consecutive consistent NDT fixes before fusion.
- `turn_dr` withholds NDT corrections throughout the mapped bend (`TURN_DR`).
  The v3.4 window runs from about 33.61 to 41.34 m along the route.
  Four fresh consistent fixes are required after exit.
- `WAIT` or `FAULT` requests zero. During fallback, a verified observation
  gap over 0.5 s, exit without recovery for 2 s or fallback over 35 s
  latches a fault. Check the reason, sensors and alignment before a new
  initialization or restart. Do not override Autoware diagnostics.

The offline tests exercise simulated poses and map-derived ranges. They
cannot establish real-world tracking, clearance or Jetson runtime behavior.

## Open-door scan

The 329,808-point source was recorded on December 19 and saved at 10:13
in lab3/map/pointcloud_map.pcd. Its SHA-256 is
`73bf6c8377d68304d082ccee10ea61c8423d67fa336db70033c62f2fcd580256`.
Two floor surfaces appeared over 1 m apart near the start. On the speed
straight the same walls appeared displaced by about 1.1 m relative to the
alignment at the elevator. A single transform placed the straight on a wall.
The cause of the disagreement has not been established.

All v4 folders contain the same **registered subset** of 195,504 points
from this scan. Point-to-plane registration against the December 14 geometry
was fitted separately for the elevator, corridor, parking and straight sections.
Away from the elevator, points had to match a surface in the reference
within 0.13–0.15 m. At the elevator the 13,813 points in the local crop
were retained without that filter, including the view through the door.
The reference supplied no points to the output. This filtering can omit
other changed features. Check the corridor transitions and walls in RViz.

The common v4 frame applies +1.0478° yaw and translation
(+0.30341, +0.03145, +0.00681) m to the v3 geometry. The OSM nodes,
elevations, parking boxes, headings, obstacle and timing marks move together.
Use the files as a set. The raw PCD and saved v3 poses cannot be substituted.

| RViz location | v3.3 position and heading | v4.1, v4.2 or v4.3 position and heading |
|---|---|---|
| Start on 2106 | (2.02, −0.32), +177.3° | (2.33, −0.25), +178.3° |
| Stage 4 setup on 2396 | (−19.90, 25.41), +25.7° | (−20.06, 25.07), +26.7° |
| Goal on 2417 | (6.77, 24.44), −2.4° | (6.62, 24.59), −1.4° |

Use the actual rear axle pose at initialization. With the door open, check
stationary yaw, the first left and both legs of the elevator corridor under
manual RC with the normal NDT corrections. Keep the doorway and escape
route clear. Stop if localization jumps. Close the manual test before launching
a driving stack.

```bash
source install/setup.bash
lab3/track1.sh ndt-test --mode baseline --map v4.1
# After closing the manual test
./launch.sh --map v4.1 --follow-line --dry-run
```

## Compact clockwise turn (v4.3)

Select this version explicitly with `./launch.sh --map v4.3 --follow-line`.
The existing v4.1 map remains available. The six turn lanelets use new
centerlines and boundaries, with the same stop signs, bend limits and scan.
The rear axle starts turning 1.33 m into the nominal 4 m lobby. Steering
builds over 1.11 m to a 1.02 m main radius, then unwinds into the return
leg. The deepest point is 0.53 m closer to the entrance than on v4.1.

![Lanelet2 paths on the wall returns](figures/v43-compact.png)

Car C bag `rosbag2_2026_12_19-15_00_56` contains the same 195,504 map
points. There are no route or control command messages. The last lobby
pass at 244–262 s is the manual run identified by the driver. Integrating
wheel speed and base-link yaw rate over 249.5–256.5 s gives a distance
per radian of about 0.96 m. The plot starts at the EKF pose at 244 s.
Wheel slip, yaw bias and initial pose error can shift this estimate.
Even on that pass NDT and interpolated EKF positions at matched timestamps
differed by up to 1.04 m. This difference does not measure absolute error.

![Wheel and gyro estimate and localization disagreement](figures/v43-manual.png)

In 33 bicycle trials per map the smallest body clearance to the wall
returns increased from 0.338 m to 0.557 m. All 33 compact runs finished
within the mapped road. In a separate steering limit sweep the compact
route stayed in bounds at a minimum achievable radius of 1.10 m but
left the lane in all three trials at 1.15 m. Check actual steering on
Car C. The model does not simulate LiDAR acquisition or NDT convergence.

```bash
lab3/track1.sh compare-turns --elevator --map v4.1 --map v4.3 --out /tmp/compact.csv
```

## Earlier inset U-turn centerlines (through v4.2)

Only the authored XY centerlines in 2435, 2489, 2498, 2476, 2521 and 2512
changed. The wider clockwise and counterclockwise loops start the main arc
6.5 cm closer to the corridor entrance along the course axis. The approach
moves inward by up to 13 cm. On v3.2 the largest adjustment is on the return
leg. The main radii, road boundaries, elevations, point clouds and speed tags
are unchanged.

Minimum simulated body-to-wall distances over 33 bicycle trials per map
include both corridor legs. The comparison uses the original map limits
and the same three steering lags, noise levels and seeds on both routes.

| Map | Before (716fa36) | Inset | Completed within road |
|---|---:|---:|---:|
| v3.2 | 0.169 m | 0.284 m | 33/33 |
| v3.3 | 0.327 m | 0.363 m | 33/33 |
| v4.1 | 0.251 m | 0.338 m | 33/33 |
| v4.2 | 0.238 m | 0.314 m | 33/33 |

```bash
lab3/track1.sh compare-turns --elevator --map v3.2 --map v3.3 --map v4.1 --map v4.2 --out /tmp/inset.csv
```

With the follow-line speed reductions applied to v3.2 the minimum changed
from 0.172 to 0.290 m. The other three maps already contain the bend limits.
These distances use observed returns 0.55–1.60 m above the mapped floor.
They exclude unobserved obstacles and large localization jumps. In separate
steering saturation tests, a minimum achievable radius of 1.45 m still
caused road departures on v3.2 and poor exit alignment on v4.1.
Verify steering and localization on Car C before relying on these results.

## Earlier results before the centerline adjustment

The 95th percentile of the local median floor error at centerline nodes
was below 1.9 cm for each v4 map. The maximum was 5.7 cm. These checks
compare nearby points to the mapped height. They cannot detect every
registration error or predict NDT convergence.

In separate 33-trial bicycle simulations both directions finished without a
footprint leaving the road. The smallest modeled distances to the wall
returns in the selected height slice were 0.25 m clockwise and 0.24 m
counterclockwise. Repeat with the following command.

```bash
lab3/track1.sh compare-turns --elevator --map v4.1 --map v4.2 --out /tmp/open-door.csv
```

An isolated 10 Hz Autoware RC simulation of the v3.3 turn took 28.26 s
inside the nominal box with 0.29 m minimum box margin and no emergency
stop. The v3.2 simulation also completed the turn. On a bicycle model
with minimum steering radii from 0.88 to 1.45 m and three steering lags,
v3.2 crossed the boundary in 15 of 27 runs, starting at 1.32 m.
v3.3 stayed inside in all 27 runs. The car's actual steering radius,
perception and localization remain unverified.

### Measured geometry and planning simulations

| Map | Width along 2476 | Main arc steering estimate | Time in box | Smallest box margin |
|---|---:|---:|---:|---:|
| v3.2 | 0.700 m | 14.10° | 28.10 s | 0.317 m |
| v3.3 | 0.880–0.885 m | 13.06° | 28.26 s | 0.294 m |
| v4.1 | 0.880–0.885 m | 13.06° | 28.30 s | 0.294 m |
| v4.2 | 0.865–0.885 m | 13.06° | 28.26 s | 0.295 m |

Steering assumes a 0.319 m wheelbase and bicycle kinematics. Timings use
the 10 Hz behavior planner on a short simulated route with ideal localization.
The wider turn trades about 2 cm of box margin for a larger radius.
No footprint left the mapped road on the three new maps. The v4.2 run
had no emergency stops. One v4.1 trial could not engage Auto. A slower
simulation of v4.1 exited the box at 47.8 s and recorded emergency stops
at 48.2 and 57.5 s with trajectory rate errors. The 15 Hz v3.3 experiment
also suffered emergency stops and took 43.8 s in the box. Machine load
varied between trials. Keep 10 Hz and check actual trajectory timestamps
on the car before attributing a missed turn to planner frequency.

In an exploratory check, 76 LiDAR frames sampled every 0.5 s from the
December 19 mapping bag at 122–159.5 s had mean ICP inlier fractions of
96.5% on v4.1 and 84.6% on v3.3 at 12 cm. The poses were fitted on v4.1
and the frames contributed to the map. This tests consistency with the
recording. It cannot establish whether opening the door prevents a wrong
NDT match in another run.
