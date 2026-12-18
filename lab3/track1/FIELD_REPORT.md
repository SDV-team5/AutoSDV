# Track 1 field investigation

**Resolve the reported stationary spin before an autonomous test.** A complete
LiDAR scan alone cannot establish heading. Compare stationary IMU yaw rate,
the transformed gyro, NDT heading and EKF heading after the TA calibration
check. The new lanelets do not correct a gyro, TF or localization fault.
The team reports that both Stage 1 stops and the Stage 3 obstacle stop
worked on `09c288b`. The first turn and the U-turn near 2476 still failed.
The site report describes a possible wrong-turn localization match. The
two diagnostic lap bags predate that trial. The two recordings contain no
independent ground truth. Times below are seconds from the start of each bag.

## Final challenge v2 rehearsal

**18 December 2026.** The [v2 guide](../../exec_guide/README.md#5-final-challenge-v2)
supersedes the older one-second hold tests below. We measure from entering
2385 to the first stop within 0.30 m of the inset goal on 2417. Confirm
these timing marks on site. Speed requests have a 2.0 m/s ceiling and a
1.05 m/s whole-section target. The team has kept the existing hardware
PID settings and lanelet limits.

The RC longitudinal model ran eight vehicle variants on each of v3.1
and v3.2 with three extra command delays. These are simulated wheel
measurements with ideal position, modeled stopping and no physical bump,
localization error or full Autoware planner.

| Extra delay | Runs | Whole-section average (m/s) | Peak (m/s) |
|---|---:|---:|---:|
| 0 ms | 16 | 1.0103–1.0154 | 1.9818–1.9932 |
| 200 ms | 16 | 1.0126–1.0173 | 1.9822–1.9928 |
| 350 ms | 16 | 1.0143–1.0185 | 1.9810–1.9927 |

All 48 runs cleared the official 1 m/s minimum and stayed under the
ceiling. None reached the 1.05 target. All failed only the peak check,
earning an estimated 0/10 for peak and 5/5 for slowing down. The speed
request reached 2.0 in this model. Once measured speed exceeds 1.90,
the governor reserves 0.025 m/s to reduce overshoot. It budgets 0.60 m
plus 350 ms for braking before the 2 km/h final lane and uses the remaining
time to pace its last 3.31 m. The real car can still overshoot or lag.

Run this example with both maps and each delay above. The command exits
with status 1 when any check fails, including a peak below 2 m/s.

```bash
lab3/track1.sh stage-bench --map v3.1 --variant all --delay-ms 200 --out /tmp/v31-delay200.json
```

An isolated ROS test on v3.1 ran the installed speed publisher and
Autoware selector with simulated wheel, pose and route feedback. One Enter
prompt released Stage 4, the selected limit reached 1.975 m/s and the
console requested zero on arrival. The different feedback response caused
the governor to apply its reserve earlier.

Separate nominal bicycle simulations timed the modeled U-turn gates at
17.47 s on v3.1 and 17.43 s on v3.2, with 0.326 m and 0.317 m minimum
clearance inside the modeled box. Both waited 1.97 s at about 0.65 m from
the simulated obstacle and resumed after removal. Confirm the box, real
times and front clearance with an observer.

## First-turn localization experiment

Use the [Saturday execution guide](../../exec_guide/README.md) for the two
manual passes. The team placed the physical car at 6153 (−21.06, 0.46)
and the RViz icon near 6322 (−21.98, 4.75), following a right turn.
The map points are 4.39 m apart. The forward tangent at 6322 points
126° clockwise from the tangent at 6153. These are map measurements.
The incident bag and a measured heading at the moment of divergence are
unavailable. A sequence of bad matches, a bad seed or a yaw error could
all put the icon there.

![Map positions and peak EKF errors under injected poses](../../exec_guide/entry.png)

The live configuration sets the initial-to-result distance tolerance to
3 m. In the pinned CUDA matcher's synchronous path,
[the convergence decision](https://github.com/NEWSLabNTU/cuda_ndt_matcher/blob/6a8712f79fb8a1ae7a05fc4e6314e9aca0ab943a/src/cuda_ndt_matcher/src/node/processing.rs#L179-L212)
checks iterations, oscillation and score. The
[pose publisher](https://github.com/NEWSLabNTU/cuda_ndt_matcher/blob/6a8712f79fb8a1ae7a05fc4e6314e9aca0ab943a/src/cuda_ndt_matcher/src/node/callbacks.rs#L141-L155)
uses that decision. Do not assume the distance parameter rejects a 4 m
match. Compare the recorded NDT initial pose, result, EKF, corrected yaw
rate and an external mark at the same timestamps. An EKF seed already
on the wrong branch could even give a small initial-to-result distance.

### Isolated Autoware EKF tests on v3.1

The local Autoware 1.5.0 EKF ran at 50 Hz with the car's parameters,
synthetic wheel and gyro twist at 50 Hz and poses at 10 Hz with a 60 ms
delay. The reference moved at 0.50 m/s. Eleven consecutive poses near
6153 were replaced by the position and heading of 6322. This tests the
response to wrong poses. It does not estimate how often NDT produces them.

| Input to test EKF | False poses forwarded | Peak position error | Peak heading error |
|---|---:|---:|---:|
| Baseline, all fixes | 11/11 | 2.26 m | 54.9° |
| Entry, ideal twist | 0/11 | 0.012 m | 0.36° |
| Entry, +0.09°/s gyro bias and 2 ms pose delay | 0/11 | 0.034 m | 1.00° |

For the ideal run the gate held fixes from 2.13 s to 11.28 s, then
resumed at 11.63 s. The first EKF missing-pose error arrived at 4.19 s.
The [local EKF parameters](../../src/launcher/autosdv_launch/config/localization/ekf_localizer.param.yaml)
set the warning and error thresholds to 50 and 100 cycles. See the
[Autoware EKF localizer documentation](https://autowarefoundation.github.io/autoware_core/main/localization/autoware_ekf_localizer/).
The autonomous launcher and its diagnostics remain unchanged. A separate
reversed-yaw test produced STOP before the exit. With persistent false
poses, the monitor reported STOP two seconds after the exit and forwarded
none of 98 false fixes. STOP only warns the RC driver.

The section is 4.57 m long. Translation comes from wheel speed, heading
change from the gyro. Integrating acceleration would add another source
of drift. In a separate 20 Hz model, each ground-truth displacement was
scaled by the wheel error and rotated by the accumulated yaw error. The
test used speeds from 0.30 to 0.50 m/s in 0.05 increments, wheel scale
errors of 0, ±2 and ±5%, and gyro biases of 0, ±0.09, ±0.5 and ±1°/s.
With accurate fixes after the turn, all 45 cases within ±2% and ±0.09°/s
resumed fusion. The other 130 cases reached STOP. At 0.50 m/s with exact
wheel speed, +0.09°/s produced 3 cm and 0.82° of error by the exit.
+1°/s produced 33 cm and 9.15°. These are sensitivity tests with no slip
or sensor noise. They are not probabilities of recovery on the car.

### Updated lane boundaries on v3.1 and v3.2

The earlier centerline smoothing at `2577eff` left long, straight lane
edges. The updated bounds follow the same centerline through 2427, 2424
and 2438, blending into 2435. The maximum change between consecutive
boundary headings fell from 40.1° to 4.5° on the left and from 94.8°
to 4.5° on the right. Sampling the centered footprint every 5 cm on
2424 and 2438, the nearest corner-to-edge gaps rose from 5.9 to 17.3 cm
on the left and 6.1 to 16.6 cm on the right. The centerline, stops,
cloud and physical wall locations did not move. One new boundary is
closer to the wall returns. Check actual clearance on site.

All 132 repeated entry trials stayed inside the lane with a minimum
modeled wall gap of 33.2 cm. The native planner returned all 540 expected
routes and still segfaulted during teardown. A short v3.1 follow-line
MPC simulation at 0.25× with ideal localization had 1.76 cm peak lateral
error, no road departures and no emergency stops. It reached 0.526 m/s
and stopped 0.56 m short of the test goal, outside the 0.30 m tolerance.
The larger lane margin had negligible effect on nominal tracking.

## ZED IMU comparison

The two December 11 laps have identical `zedxm_left_camera_frame` to
`zedxm_imu_link` rotations. The December 14 mapping run differs by 0.91°.
The chassis-to-camera transform is identical in all three. This is
consistent with a change of camera or factory calibration. The bags lack
driver diagnostics, so none identifies a physical serial number.

| Recording | Camera-to-IMU quaternion (x, y, z, w) | ZED gyro Z | Corrected gyro Z |
|---|---|---:|---:|
| Dec 11 10:35 | −0.00154, +0.00141, +0.00094, +1.00000 | −0.003°/s | +0.087°/s |
| Dec 11 13:18 | −0.00154, +0.00141, +0.00094, +1.00000 | +0.003°/s | +0.092°/s |
| Dec 14 10:07 | −0.00113, −0.00327, −0.00543, +0.99998 | +0.006°/s | +0.090°/s |

Rates are means over the first ten seconds shared by both IMU streams
and wheel feedback, using bag receipt time. Wheel speed read zero in all
three windows. It cannot exclude someone moving the car by hand. The
Car C configuration includes a −0.001499 rad/s gyro Z offset. Subtracting
it adds about +0.086°/s. This is consistent with the observed small bias
and does not explain a rapid stationary spin. There is no recording of
that incident here. No offset or mounting transform was changed.

To compare a live camera with the table, use
`ros2 run tf2_ros tf2_echo zedxm_left_camera_frame zedxm_imu_link`.
Opposite signs on all four quaternion entries describe the same rotation.
Confirm identity with the [driver diagnostics](../README.md#selecting-a-zed-and-checking-its-imu).

## December 15 staged runs

Start with [v3.1](../maps/track1-v3.1) for its larger simulated clearance.
[V3.2](../maps/track1-v3.2) provides the clockwise comparison. Both use the
unchanged v3.0 cloud and projector. See [operating instructions](../README.md#stage-permissions-and-speed-control).

![Two circular paths, the new parking target and a nominal Stage 4 speed trace](figures/stages-v31-v32.png)

### Map changes and evidence

- The second parking target, its stop line, sign, simulated box and lane
  boundaries moved 16 cm away from the wall. The approach and departure
  blend back to the original path. At the two requested poses the modeled
  body gaps to returns 0.12–1.60 m above the road are 47.6 cm at 2113 and
  48.9 cm at 2157, previously 32.9 cm at 2157. Check the real bay markings.
- The v3.0 reference already curved within 2462 and 2469 despite the short
  straight boundary segments. Both IDs have been removed. The three centerline
  ways on 2498, 2476 and 2521 now sample one 1.27 m radius circle. On v3.1 the
  order is 2435 → 2489 → 2498 → 2476 → 2521 → 2512. On v3.2 it is
  2435 → 2521 → 2476 → 2498 → 2489 → 2512. The connectors retain the
  southbound entry and northbound return with driving-relative left and right.
- The first 1.32 m radius candidate passed the bicycle lane checks but failed
  the elevator gate heading check on both full laps. The revised transitions
  passed that check. Maximum reference steering rates at 0.50 m/s were
  14.5°/s and 14.8°/s respectively.
- Autoware's native mission planner accepted all 270 requests per map.
  Each of the ten start-stage and end-stage combinations used 27 goal
  variations at 0 or ±5 cm in X and Y and 0 or ±5° in yaw. The returned IDs
  matched the intended route in every case. The installed planner process
  still crashed on teardown after returning the routes, as seen on v3.0.

| Model test | v3.1 | v3.2 |
|---|---:|---:|
| Entry runs completed inside the mapped road | 66/66 | 66/66 |
| Elevator runs completed inside the mapped road | 66/66 | 66/66 |
| Minimum projected entry gap | 33.2 cm | 33.2 cm |
| Minimum projected elevator gap, original limits | 24.6 cm | 16.9 cm |
| Minimum projected elevator gap, follow-line | 26.2 cm | 17.3 cm |

Each group combines 33 trials per profile with varying steering lag and
pose noise. These distances use the same 0.55–1.60 m local wall slice as
v3.0. The bicycle model cannot test NDT, tire grip or the physical clearances.

### Corridor entry through 2424 and 2438

This comparison covers the centerline revision from `23a6f58` to
`2577eff`. See the [updated lane boundaries](#updated-lane-boundaries-on-v31-and-v32)
for the current edge clearances.

![Centerlines, reference angles, driven offsets and simulated steering commands](figures/entry-v31-v32.png)

Both maps used the same left turn. The centerline moved by at most 7.03 cm
from `23a6f58`. The Stage 2 start position, connection to 2435, lane boundaries,
speed limits and both elevator layouts were unchanged. The shared point
between 2424 and 2438 moved 1.65 cm along the boundary between them.

| Entry measurement | Previous | Smoothed |
|---|---:|---:|
| Minimum reference steering angle, positive left | −0.81° | +0.03° |
| Maximum reference steering angle | 9.78° | 8.90° |
| Peak reference steering rate at 0.50 m/s | 3.23°/s | 2.36°/s |
| Mean of each run's maximum cross-track error | 2.40 cm | 2.22 cm |
| Minimum modeled body gap to wall returns | 31.4 cm | 33.2 cm |

The first three rows use the authored centerline, including both joins,
and a 0.319 m wheelbase. The last two use the same 132 entry trials per
revision across both maps and speed profiles. All 132 finished inside the
road on each revision. With the same noise seeds and steering delays,
120 of 132 runs had a lower peak tracking error and all 132 had more wall
clearance. The worst individual tracking error stayed near 3.5 cm.

There is less room for a rightward tracking error midway through 2424.
Sampling the centered vehicle every 5 cm, its nearest corner was 10.9 cm
from the right lane boundary before smoothing and 6.1 cm afterward.
The minimum on the left is still 5.9 cm. These are distances to mapped lane edges.
The wall gap in the table measures distance to the point cloud.

**Autoware check on v3.1.** The short route starts 0.12 m into 2427
and ends 3 m into 2435. The two runs use the nominal RC plant, MPC,
`--follow-line`, a 0.50 m/s cap and a 0.25× simulation clock. The plant
supplies pose directly. An earlier attempt on the smoothed map at 0.45×
timed out with 15 emergency entries and repeated transform timeouts.
One baseline launch timed out before receiving a pose and was retried.

Both completed 0.25× runs stayed inside the road without an emergency
stop. The previous map produced a 0.76° right correction during the left
turn. On the revised map the steering command stayed between 0.33° and
8.91° left throughout 2424 and 2438. Summing the absolute changes between
consecutive commands gives 17.48° before smoothing and 13.52° afterward.
Peak centerline error fell from 1.90 cm to 1.76 cm.
This is a single comparison with simulated pose. It cannot establish
how the car will track when localization drifts.

Both runs exceeded the speed cap briefly at 0.526 m/s. Autoware reported
arrival but the car stopped 59 cm and 55 cm short of the temporary goal,
respectively. Both miss the 30 cm finish tolerance. This short test skips
the parking stops and obstacle and cannot earn a full lap pass.

### Permission and speed tests

These are historical v1 results. Use the [v2 rehearsal](#final-challenge-v2-rehearsal)
for current scoring.

The isolated ROS test used the installed external velocity selector,
the staged speed publisher, a simulated AD API, synthetic localization and
wheel feedback. One route remained set through four Enter prompts. In a
separate selector test, stale, wrong-map and out-of-range inputs resulted in
zero. A valid request raised the selected limit from 0.5 to 2 m/s. There was
no hardware connection or real autonomous engagement.

The speed section runs from the beginning of 2385 to an inset goal 0.82 m
before the end of 2417. The v3.0 bump center projects 8.63 m from this start,
shorter than the nominal 10 m. The ±0.50 m bump window is provisional.
The evaluation uses the measured wheel speed, a ±0.10 m/s tolerance on the
approach average, ±0.05 m/s across the bump and a continuous second in
1.95–2.00 m/s. Any sampled peak above 2.00 m/s fails. The terminal lane
still carries 2 km/h. The protocol applies the 2 m/s rehearsal ceiling
requested by the team. The original challenge's 3 m/s criterion remains open.

The [longitudinal test](stage_bench.py) runs the RC plant, actuator and
wheel estimator with an ideal route coordinate, simulated speed feedback
and a modeled goal stop. It omits the physical bump, NDT and the full
Autoware planner. The simulator uses integral gain 20 after a gain and ramp
sweep. Hardware uses Car C's existing calibration and different PID timing.
An exploratory run substituting Car C's motor thresholds in the generic
plant produced a 0.96 m/s minimum drive speed, inconsistent with the car's
recorded low-speed calibration. It failed the terminal speed test. Do not
transfer the simulation gains directly to the car.

Both nominal synthetic ROS bags graded at 0.980 m/s average to the bump,
0.978–1.022 m/s across it, a 1.985 m/s peak, a 1.45 s hold and a stop
8 cm short of the goal. Across eight simulated plant variants all eight
wheel estimates passed. Seven chassis traces passed. The low-battery
chassis held the band for only 0.60 s. Verify measured speeds, the bump
position and the ability to stop under real load before scoring a run.

## v3.0 map alignment

The [v3.0 folder](../maps/track1-v3.0) pairs the December 14 PCD with the
v2.1-trial lanelets. The new scan stays in its native Local frame. Autoware's
cloud loader published all 311,459 XYZI points. The OSM retains all 739 node
IDs, the 25-lanelet chain, the authored centerlines, both stop signs, their
stop lines and all speed limits. Only node coordinates and elevations changed.
Use the [new poses](../maps/track1-v3.0/track.yaml) for this map.

![Two parking bays, corridor entry, elevator loop and floor profile on the December 14 scan](figures/v3-alignment.png)

### Coordinate transfer

Point-to-plane registration of the two scans estimated −2.75° yaw. Local
wall fits differed along the course, particularly where the older scan has
two outlines at the elevator. I used one planar rotation for the entire route
and small translations blended along the corridors. For original trial
coordinates in metres, let `S(t) = u²(3 − 2u)` with `u` clamped from `t` to
the interval [0, 1]. The transfer is

```text
(X, Y) = R(−2.75°) (x, y) + (−0.491, −0.517)
       + (0.012, 0)       S((−y − 1.3) / 5.3)
       + (0.048, −0.079)  S((y − 2.5) / 21.5)
```

The parking area and each tight turn keep their shape. A separate 30 cm
southward shift of the loop reduced the modeled clearance at the entrance,
so v3.0 keeps the trial's longitudinal placement. Parking rectangles rotate
about their centers. The two poses, obstacle, turn center and finish marks
use the same coordinate transfer as the OSM.

I estimated ground height at every transferred node from a 1.15 m neighborhood
of the new scan, correcting for slope and downweighting outliers. The resulting
centerline spans −1.98 to +0.21 m in map Z. A second comparison to nearby
floor returns within 25 cm gave a median absolute height difference of 2 mm
and a 95th percentile of 8.5 mm across 614 samples. Both measurements use the
same scan. The physical grade and live NDT accuracy still need independent checks.

### Offline results

Autoware's Lanelet2 loader and mission planner accepted 27/27 through goals,
27/27 goals in 2113 and 27/27 in 2157 with each of the original and
`--follow-line` speed profiles. I varied goal X and Y by 0 or ±5 cm and
heading by 0 or ±5° from a fixed simulated start. Every through route followed
all 25 lanelets in order, including 2476. With start and goal Z set to zero,
each profile also accepted all 135 requests targeting 2435, 2512, 2255, 2352
and the finish. Every route ended on the intended lanelet.

The local ROS planner crashed on
component unload or shutdown after returning the results. The same teardown
failure reproduced on the unmodified v2.1-trial map.

| Bicycle test at a 0.50 m/s cap | Completed | Footprint outside | Smallest projected gap |
|---|---:|---:|---:|
| Corridor entry, original limits | 33/33 | 0 | 31.4 cm |
| Corridor entry, follow-line | 33/33 | 0 | 31.4 cm |
| Elevator, original limits | 33/33 | 0 | 28.0 cm |
| Elevator, follow-line | 33/33 | 0 | 28.0 cm |

The [turn comparison](compare_turns.py) varies steering lag and pose noise.
The gaps measure projected returns 0.55–1.60 m above the nearest local
centerline. Lower objects and unobserved surfaces can reduce actual clearance.
The nominal full-lap bicycle model held both stops for 3.03 s each, waited
for the scripted obstacle and stopped 6 cm from the goal. It failed the
3 m/s hold criterion, as did v2.1-trial. The inherited 8 km/h limit allows
2.22 m/s on the finish straight. The live field cap remains 0.50 m/s.
These tests do not establish real steering, localization or stopping performance.

## Versions and evidence

- The local branch and its origin tracking ref were at `5e1ef0d`, directly
  after the car version `c9c76ce`. The new commit already corrected lane bounds
  and supplied reference ways for 22 of 23 lanelets. It also changed map and
  planner sampling, steering limits and optimization. Crediting all improvement
  to the stop patch would overstate its effect.
- The merged NEWSLabNTU develop snapshot ends at `3f61611`. Live GitHub access
  failed, so changes beyond that snapshot remain unknown. `def8aca` changes the
  RC velocity smoother sparse spacing from 4 to 0.5 m. The lanelet loader has
  its own spacing. `16a7f37` adds `just tool preflight`. The ZED converter update
  fixes box axes, nonfinite detections and labels. The default perception
  preset is LiDAR only.
- Both December 11 bags contain the same 349,969 XYZ points as the marked
  draft PCD within floating-point tolerance. The earlier bag (10:35:52)
  has one published route on a different lanelet layout and seven entries
  into MRM operation. The later bag (13:18:31) has nine routes. Its first
  includes 2113, 2157 and 2222, ending on 2215. Three further routes stay
  on 2215 and the next three begin on the return side. Neither bag shows
  an accepted route through 2248. The bags lack rejected request payloads,
  the active vector map, launch arguments and planner logs.
- Submodules are uninitialized in this checkout. I inspected the matching
  pinned individual parameters (`5f124ef4`) and vehicle interface
  (`2a3388533`) in a local week 4 checkout. The ROS tests used the local
  Autoware 1.5.0 installation with rebuilt AutoSDV launch and RC sim overlays.

## 1. Which car and whether to rebuild

Use **car_c** for computer B on chassis C. The pinned B and C sensor calibration
values agree, including provisional IMU settings. Actuation differs materially.
B uses −166 PWM counts/rad and motor neutral 390. C uses a provisional +132,
neutral 385, steering center 400, 13 counts of deadband and limits 320–480.
Selecting B can invert a steering command on this chassis. The steering status
topic is derived from commands. It cannot establish wheel angle or servo motion.
The launcher used to set C while the alternative Track 1 script defaulted to
B at a higher speed. Both now use C and the 0.50 m/s request.

`lab3/record_map.sh` subscribes to topics. `lab3/mapping.sh` selects C.
The Robin-W GLIM configuration uses raw ZED IMU, LiDAR and a fixed
`T_lidar_imu`. `lab3/to_pcd.sh` converts the exported cloud and voxelizes at
0.1 m. The PCD stores geometry and intensity. A bad time offset or extrinsic
during SLAM could still leave a warped wall, tilt or duplicated surface.
The exact warning and mapping input bag were unavailable. Floor elevations
vary by roughly half a meter over this map, which alone cannot identify drift.

Check measured widths and fixed features at the start, 2222 and elevator.
Manually traverse both directions while recording and compare scan overlays
against the same surveyed features. Check the sensor mounts, static transforms,
stationary gyro bias and timestamp alignment. If repeatable discrepancies exceed
the measured clearance budget, reprocess the original raw mapping bag first.
Re-record if it is missing, has bad input timing or lacks coverage. Re-register
the lanelets and all marks if the survey frame changes.

## 2A. Routing through the elevator

A native C++ harness loaded the local projection, generated Autoware's binary
map and called the installed DefaultPlanner with the RC mission and vehicle
parameters. Each of eight start/goal pairs had 27 goal variations, using
0 and ±0.10 m along both axes and 0 and ±10° yaw. Five pairs required the turn.

| Map and settings | All accepted | Through 2248 |
|---|---:|---:|
| Car version, 5 m loader | 75/216 | 0/135 |
| Car version, 0.10 m loader | 75/216 | 0/135 |
| Your pushed geometry with authored paths | 201/216 | 123/135 |
| Current stop signs and split entry | 201/216 | 123/135 |

The car map appeared connected in XML. After loading, 2248 had left bound
2213 → 2228 and right bound **2225 → 2210**, breaking the join. Your push
restored the right bound to 2210 → 2225. All eight nominal goals now route.
From the recorded approach (−21.579, −1.278, −1.598 rad), each set of 27 goals
around (−21.54, 2.55), (−21.55, −4.5) and (−21.20, 14.60), yaw +1.57, routed.
The full-course finish passed 21/27 variations. Keep the footprint validity
check and use the surveyed goal and heading.

## 2B. Why the pose went wrong near 2222

The afternoon run has two successive steering directions. The reference turns
from negative X toward negative Y, a **left turn** in the map frame. A right
correction immediately precedes it.

| Window | Integrated IMU yaw | EKF yaw change | NDT yaw change |
|---|---:|---:|---:|
| 171–175 s | −36° | −39° | −35° |
| 175–183 s | +68° | +67° | +66° |

The smoothed command-based bicycle yaw rate and gyro agree best with about
0.53 s lag (correlation 0.97 over 171–183 s). This weighs against a persistent
reversed gyro. The EKF and NDT are coupled. A brief physical steering mismatch
still needs synchronized wheel video, command, PWM and IMU evidence.

| Afternoon measurement | 140–171 s | 172–186 s |
|---|---:|---:|
| NDT to time-interpolated EKF XY gap, median / P95 | 0.060 / 0.099 m | 1.062 / 1.641 m |
| Median sampled input points | 1,944 | 439 |
| Median NDT iterations | 3 | 20 |
| Median nearest voxel transformation likelihood | 3.11 | 3.11 |
| Median scan stamp to recorded pose | 184 ms | 203 ms |

The gap peaked at 2.076 m. NDT Z rose from about 0.39 to 1.13 m between
171 and 177 s. Only 133 poses appeared alongside 140 score messages during
the difficult window. Then no NDT pose was published between 185.65 and
210.05 s. All 240 iteration reports from 186 to 210 s were at the 30-iteration
limit, even though likelihood stayed above 2. This is a concrete explanation
for why the localization stayed lost. Scan age includes processing and transport. A high
likelihood did not flag this translation problem. A route-obstacle factor
and zero trajectory and command appeared near 182.5 s. No simultaneous MRM
transition explains that stop. Loss of scan constraints is a stronger lead
than a constant sign flip. The recorded data cannot identify which estimate
was physically correct.

![Position disagreement, scan density, NDT iterations and likelihood during the afternoon turn](figures/localization.png)

### Manual-drive localization

The RC Hall sensor counts edges without direction. The pinned vehicle
interface documents this in `autosdv_vehicle_interface/velocity_estimator.py`.
Neither bag has negative wheel speed. A reverse roll can feed forward motion
into the filter that supplies the next scan matching estimate. Autoware's
[NDT inputs](https://autowarefoundation.github.io/autoware_core/main/localization/autoware_ndt_scan_matcher/)
include the EKF pose. A planning goal is unnecessary for this feedback.

In the afternoon bag from 404 to 410 s, the converter reported positive
speed while sequential NDT positions moved backward along the heading.
I compared 19 pairs of raw scans separated by 0.3 s, rotating by the
integrated gyro and testing forward, backward and zero translation.
Twelve preferred reverse travel, seven preferred zero and none preferred
forward. Median unsigned travel was 13.4 cm and median signed NDT progress
was −11.6 cm. This is evidence of disagreement, without a measured gear
or independent pose. The operation mode was outside autonomous driving.

I also propagated each starting pose with the recorded wheel magnitude and
gyro and changed only the wheel sign. The table shows CPU matches passing the
same iteration and likelihood screen at 2.00 m resolution.

| Afternoon interval | Forward assumption | Reverse assumption |
|---|---:|---:|
| 167–172 s, forward comparison | 17/17 | 10/17 |
| 392.55–396.1 s | 2/12 | 11/12 |
| 403.95–409.96 s | 6/20 | 20/20 |

At 396.3–398.55 s the wheel read zero. NDT moved at most about 3.4 cm
from its first position as the EKF moved roughly 27 cm toward it. This
looks like a correction of the preceding disagreement. Around 710 s the
input collapsed to 128 points and the reported pose jumped nearly 2 m.
The team may have picked up the car. Exclude this event from stationary
calibration and drift estimates. Forward motion at 172–183 s still needs
attention. Of 36 raw scan comparisons there, 35 preferred forward travel.

Use a forward-only manual baseline with a measured start and stop. If reverse
is essential, provide a verified signed velocity source to localization.
Do not infer it from unsigned Hall pulses, a steering command or NDT itself.
After handling the chassis, verify the pose at a mark and reinitialize.
The car's velocity, actuation and localization settings remain unchanged.

`lab3/track1.sh watch-localization` only subscribes. Use `--replay` for a
bag publishing /clock. Its 4 Hz display compares NDT XY to interpolated EKF
at the scan stamp. It flags a gap above 20 cm, fewer than 500 input points,
30 or more iterations, missing streams and contrary motion. These are
investigative flags, not engagement criteria. The two poses can agree and
both be wrong. I replayed the recorded localization topics around 400–415 s
and observed both the direction warning and the subsequent missing NDT
updates. During sensor-only replay the live stack supplies those topics.

### Timed NDT comparison

I replayed the December 11 afternoon bag twice, starting at 65 s. Both
tests used the v2.1 map, Autoware 1.5.0 CPU NDT, the recorded LiDAR, ZED
IMU, wheel reports and the RViz initialization request at 74.74 s. Neither
test consumed the recorded localization outputs. The baseline kept
corrections on. The comparison used `--mode shadow --after 92` to close the
correction input at 169.8 s, just before the old first turn. The longer
timer accounts for the long wait before the car moved. For a new field
test start close to the bend and use the 10 s default.

![Paired CPU replays of the first turn showing similar heading but diverging estimates of position and height](figures/ndt-test.png)

At 170 s the two EKFs were less than 1 cm apart. At 183 s the difference
was **2.04 m in XY and 3.5° in yaw**, interpolating the 10 Hz log samples
at odometry timestamps. The continuously corrected height rose from
0.37 m to 1.11 m. The other filter held height at 0.36 m because it had
no new height observations. Both headings indicated a left turn from
175 to 183 s. The difference shows how much the pose updates influenced
the old result. It cannot tell us which position was correct or prove
what happened near 2476 in the later field trial.

I also tested 47 subsampled scans from 172–186 s against the original PCD
using the CPU multigrid NDT library at 2 m resolution. I propagated the
172 s pose with unscaled forward wheel speed and corrected IMU yaw rate.
I tried ten yaw offsets per scan, holding the other seed coordinates fixed.
With no yaw perturbation, 39/47 matches passed the iteration and likelihood
screen. All 39 were within 11° of the propagated yaw. With a deliberately
wrong −90° seed, 4/47 passed and three remained within 20° of a quarter
turn error. No +90° seeds passed. A bad seed can survive this screen.
This does not demonstrate a spontaneous quarter turn from a good seed.

The [NDT matcher](https://autowarefoundation.github.io/autoware_core/main/localization/autoware_ndt_scan_matcher/)
uses an EKF-derived initial pose. In shadow mode NDT can still follow a
drifting seed. Compare against measured marks and video. Look for the
first disagreement in twist direction, yaw, lateral position or height.
The [EKF diagnostics](https://autowarefoundation.github.io/autoware_core/main/localization/autoware_ekf_localizer/)
stay active. This profile warns after 50 cycles and reports an error
after 100 cycles without a pose update, about one and two seconds.

In a separate 10 s cutoff replay I observed 100 corrections delivered
to the EKF. One more raw result arrived during deactivation and never
reached the filter. In a single-PCD shadow run 100 corrections reached
the EKF, then another 120 raw results remained visible. I also verified
two successive initializations and cutoffs in one session. These were
CPU replays. The field launch was expanded without executing hardware.
The new one-direction cloud and site bag were unavailable for comparison.

Keep both PCDs. A single-direction recording changes coverage and the
vehicle viewpoints represented in the cloud. It cannot guarantee that two
similar walls will be distinguishable. Compare the same recorded sensor
stream against both clouds, initializing from the same physical mark in
each map frame. Check surveyed corners, wall thickness and turn exits
before registering the lanelets to a new SLAM frame.

### Replay candidate

I ran 23,901 CPU scan registrations using Autoware's multigrid NDT library.
The sweep used 776 scans across both bags at 20 resolutions, 6,345 perturbed
starts, 940 revoxelized corner trials, 776 additional dense-input trials
and 320 registrations testing recovery during the dropout.
Seeds used EKF pose or short gyro and wheel integrations in the difficult
sections, recorded Z and zero roll/pitch. The sensitivity grid varied wheel
scale (0.87, 0.93, 1), lateral offset (±0.15 m) and yaw (±0.05 rad).
Raw-cloud trials approximated filtering with the recorded rotation, a forward
crop and at most 2,000 points. The simple screen was fewer than 30 iterations
and likelihood ≥2. A large shift below means over 0.50 m from the seed among
screened results. These are consistency tests with correlated samples.

| Input and NDT resolution | Screened | Large shifts | Corner P95 shift, all 47 seeds |
|---|---:|---:|---:|
| Recorded input, 2.00 m | 690/776 | 50 | 2.21 m |
| Recorded input, 1.45 m | 661/776 | 0 | 0.36 m |
| 0.16 m input, 1.45 m | 673/776 | 0 | 0.26 m |

On the 1,269 perturbed corner trials per resolution, P95 shift fell from
2.23 m at 2.00 m to 0.53 m at 1.45 m. Screened results over 1 m fell from
291 to zero. The denser candidate screened 45/47 corner scans but only
154/239 morning scans. Median CPU alignment time on the afternoon set rose
from roughly 11 to 20 ms. CUDA timing and closed-loop accuracy remain unknown.
The field launcher retains the original 2.00 m resolution, 0.25 m input
and acceptance gates.

**Recovery depended strongly on the starting estimate.** I sampled 80 scans
from 186–210 s. At both 2.00 and 1.45 m resolution, 0/80 passed the screen
when initialized at the recorded EKF pose. With an independent propagation
from the 172 s pose using wheel speed ×0.93 and gyro Z minus 0.001 rad/s,
80/80 passed at each resolution. The two seeds were about 3.2 m apart.
Neither solution is surveyed truth. A resolution change alone cannot be
relied upon to recover. If the scan and walls diverge, stop, keep control
manual and reinitialize from a physically verified position and heading.

Run each case separately in an isolated ROS domain with no vehicle connected.
Start the replay stack in one terminal and the sensor bag in another. Use
the same initial pose, time and playback rate. Add `--cuda` at the end of
each replay command on the GPU computer to compare the actual backend.

```sh
lab3/replay.sh --track1
lab3/replay.sh --track1 --candidate

lab3/play_bag.sh ../bags/rosbag2_2026_12_11-13_18_31 --rate 0.5
```

Compare the two passes at 172–186 s and the rest of both bags, including
pose availability, position and yaw corrections, Z, execution time and scan
age at real time. Keep the current gates. Do not promote the candidate solely
because the correction got smaller.

## 2C–D. References, steering and motion planning

An explicit OSM `centerline` member matters when loaded as the reference.
Track 1 selects `use_waypoints: false` and preserves those ways. A drawn line
alone has no effect. Inspect the loaded route, behavior path, optimized
trajectory and driven footprint separately. The optimizer and tracking
controller can still shorten a bend. In the afternoon bag the closest point
on a sampled trajectory near bay 2 was (−14.92, 1.62), about 0.44 m from
the current bay target. It still carried 0.50 m/s.

The 0.319 m wheelbase and 0.349 rad angle limit imply a 0.877 m minimum
bicycle radius. The reference requires about 0.234 rad near 2222 and
0.338 rad on the elevator exit (0.908 m radius on 2306). That leaves
roughly 3% steering margin before correction. At 0.50 m/s the reference
peaks at about 21°/s and 0.28 m/s². The velocity smoother allows 30°/s
and 1 m/s², with a 0.25 m/s curve speed floor. MPC has a 0.24 s input
delay, 0.27 s steering lag and up to 68°/s at low speed. The gate permits
1.20 rad/s nominally and 1.0 rad/s in transition. Measure rolling steering
radius and delay on C before changing limits. The physical servo calibration
has more uncertainty than the remaining angle margin.

**Route acceptance and motion planning failed separately.** With perfect
simulated odometry the motion-planning process segfaulted in
`osqp_solve` under MPT steering optimization. It lost trajectory output
and triggered an emergency stop. This happened with simultaneous hard and soft
road constraints at 16, 7 and 4 m preview. This reproduces a bug on the newer
settings. There is no process log proving such a crash on the recorded car.

| 7 m preview experiment | Observed outcome |
|---|---|
| Original 2248, both road constraints | Crash near (−21.49, −8.44) |
| Original 2248, soft road bounds | Path ended early, stuck near (−23.38, −7.98) |
| Split entry, both road constraints | Crash near (−21.49, −8.37) |
| Split entry, soft road bounds | Reached the northbound return in both the isolated and full runs |

The incoming strip crosses the return at 2306. The patch splits 4025 off
2248 at y = −8.36124 without moving the reference or widening the road.
It limits preview to 7 m and uses the upstream soft-only road formulation
with weight 100 and 3 cm preferred clearance. **The extra 1 cm hard optimizer
margin is no longer enforced.** Steering constraints, the polygon-based stop
outside the drivable area and the goal footprint check remain active.
The isolated turn had repeated simulated TF timeouts and 61 samples outside
the road on the return. Check the full-run results below before interpreting
the crossing as successful tracking.

## 2E. Parking and obstacle stops

The afternoon through trajectory commanded 0.50 m/s at both parking bays.
The patch adds native stop-sign relations 4006 and 4016 and transverse
reference lines 4004 and 4014 to 2113 and 2157. Each applies when traversing
that lanelet, regardless of the preceding or following lane ID. The planner
samples the velocity path at 0.10 m. It requests 3.5 s stopped with a 0.50 m
hold margin. In an earlier trial a 0.15 m hold margin left the car stopped
too far before the line to release. Lines are offset for the simulated early
stop. Verify the front bumper, full body and uninterrupted dwell on the car.

At 538.5–539.8 s the real route-obstacle stop point moved from approximately
y = 16.26 to 16.66 m and then disappeared. Near 540 s the car reached
y = 16.01 m at 0.51 m/s with a 0.50 m/s command. There are no recorded
object IDs or segmented clouds to distinguish a moving object, dropout or
filtering. The RC obstacle planner has a 0.25 m stop margin, 0.3 s on and
1 s off timing. Raw point-cloud obstacle checks are disabled in its
inside/outside filters. Inspect predicted objects and planning factors.
A transient stop factor alone does not demonstrate braking.

In a separate simulation a persistent 0.30 m UNKNOWN box at (−21.2, 16.1)
produced 2.04 s of standstill with 0.62 m forward gap. The harness removed
the simulated object after the measured stop. There is no timed release
for a real obstacle in this patch. Until the live chain is verified, use a
separate supervised stopping goal before the obstacle, such as the validated
map goal (−21.20, 14.60, +1.57), and keep drive disabled if the area is occupied.
Test with a soft prop in a closed area. Check sustained detection, zero
trajectory and command, physical standstill while present and recovery only
after removal. Never use a person as a target.

## Through-route rehearsal on the marked draft

The RC simulator ran the installed Autoware mission, path and velocity planners,
MPC, command gate and nominal PWM plant. It used ideal odometry, a synthetic
predicted object and a 0.65 real-time factor. The plant uses a simulated
steering ratio of −143. It cannot verify C steering, real sensor delay, AEB,
perception or NDT. I used ROS launch and Fast DDS shared memory in the
restricted environment, with extra startup retries. I compared the generated
parameter files and map to the field configuration.

One accepted route reached standstill on the finish straight without an MRM
transition. **The run failed three acceptance checks.**

| Measurement | Full run |
|---|---|
| 2113 and 2157 | Each module held 3.60 s. Measured body-in-box dwell was 3.84 s each, with only 2.3 and 3.0 cm of box margin. |
| 2222 and approach | Maximum sampled axle-to-reference distance about 0.10 m. No sampled footprint outside the road here. |
| Elevator | Crossed and returned. Minimum gap to sampled 0.55–1.60 m high PCD returns was 0.126 m. |
| Return lane **failed** | 60 footprint samples crossed the road edge between 107.58 and 110.54 s on 2255. A rapid steering reversal preceded the departure. |
| Stage 3 | Stopped 2.00 s with 0.51 m forward gap. Departed after the harness removed the box. |
| Physical speed in simulation **failed** | Peak 0.791 m/s leaving the first bay despite the requested 0.50 m/s. |
| Finish **failed** | Stopped at (5.957, 25.214), 0.593 m from the test goal, outside 0.30 m. |

An experimental increase in tracking weights and extra MPC smoothing still
produced a departure in the isolated turn. Those settings were discarded.
The independent nominal kinematic bench passed its scripted draft mission.
It cannot establish that the Autoware stack or the car passes.

## Comparing the proposed maps

The source OSM files under `new_map_proposal` were left untouched. Each
new folder has its own OSM and course settings plus the same PCD and Local
projector. Both retain all 25 proposed lanelet IDs, the two distinct approaches
and the proposed speed tags. I removed the backtrack through node 2108 on way
2148 where the first bay boundary crossed its end seam and dropped the
unused node 2428 from each copy. The new centerlines
share nodes at lanelet joins. They were fitted to the two approaches, parking
poses and sampled corridor clearances with a curvature penalty. I also ported
the two parking signs, positioning the second line across the new bay width.

Both proposals make a counterclockwise loop at the elevator. The unmodified
midpoints led into mapped returns near (−21.9, −6.0). On both raw proposals,
the old finish failed nominally and only 3/27 nearby goals were accepted.
The road ends at approximately x = 6.82 m. The front extends 0.362 m from the
reference point. I used **(6.00, 25.35, 0.006 rad)** as the test goal and
kept the challenge marks intact. Reconcile that endpoint with the physical
finish before grading. Both packaged maps passed 27/27 full-route variations
and 192/216 overall. The remaining failures were perturbed intermediate
return goals. The proposed 8 km/h lane cap also precludes a 3 m/s challenge
speed. The 0.50 m/s field request is independent of that higher lane cap.

To repeat the first-turn comparison, run
`lab3/track1.sh compare-turns --out tmp/track1/first-turn.csv`.
Each map got 33 bicycle trials from bay 2 at a requested 0.50 m/s. Steering
time constants were 0.10, 0.27 and 0.40 s. For each lag I ran one nominal
case and five seeds each with independent XY and yaw noise at 0.02 and
0.05 in meters and radians. These small random errors do not model the
meter-scale localization event. All trials entered the corridor.

| Map | First-turn lane departures | Worst cross-track error | Smallest sampled PCD gap |
|---|---:|---:|---:|
| Marked draft | 0/33 | 7.8 cm | 26.7 cm |
| v2.1, diagonal approach | 0/33 | 3.6 cm | 24.1 cm |
| v2.2, early bend then short straight | 14/33 | 7.2 cm | 2.6 cm |

![How the two planned lanes and ROS simulation traces enter the corridor](figures/stage2.png)

I also requested the same short ROS mission on each proposal, from 2136
through the second bay and around the elevator to the northbound lane.
The plot shows those runs. Both held in the second box for 3.90 s.
Between x = −15.6 m after parking and the first crossing of y = −3.7 m,
the v2.1 trace stayed inside the road with a maximum sampled reference error
of 7.3 cm. The v2.2 trace reached 10.6 cm error, with 28 samples outside
the edge starting near (−20.95, −0.70) and a minimum gap of 1.7 cm to mapped
returns. Both later overlapped mapped returns in the elevator section.
The v2.1 run also had simulated transform timeouts, which confound a direct
comparison of the two Autoware runs. The short missions skip bay 1 and
stage 3, so their full-course checks cannot pass.

A second v2.1 run by itself reproduced the first-turn result. It had
zero first-turn edge violations and a 7.2 cm maximum reference error.
It still reported TF timeouts and nine MRM entries. Its first later
departure was near (−23.44, −7.95) in the elevator loop. Parallel simulation
alone does not explain the timing problem. No controller or diagnostic
threshold was relaxed to make the runs pass.

**Prefer v2.1 for the next supervised first-turn comparison.** The shared
elevator entrance is still too tight to recommend either for autonomous use.
Both nominal scripted full-course runs reached the end. The simulated body
came within about 1 mm of selected point-cloud returns near the turn.
These planar gaps are only a screening measurement. Survey the protrusion
around (−21.9, −6.0) on site and revise the approach bounds if appropriate.
The earlier real localization disagreement dwarfs those margins.

## Elevator trial

Keep v2.1 for the initial manual localization baseline. The separate
`v2.1-trial` map retains the first diagonal, lane IDs, two parking controls,
PCD, projector and finish. It moves the southbound reference on 2435 from
x = −21.605 to −21.427 m near y = −6 m, away from the protrusion.
The inbound and return boundaries are provisional. Verify them on site.

![Original and revised elevator geometry over two height bands](figures/elevator-comparison.png)

The peak right turn on 2489 moves approximately 37 cm south, changing
radius from 1.36 to 1.19 m. The following left opens from 1.14 to 1.29 m
on 2498. The return on 2512 moves about 11 cm toward positive X near the
same protrusion. The maximum reference steering magnitude on the loop
decreases from 0.297 to 0.262 rad. The modified OSM needs a physical survey.

All three proposals with the optional follow-line profile accepted 27/27
full-route variations in the native mission planner. The old intermediate
goal (−21.8, −5.46, −1.56) now lies outside the revised entrance.
The trial accepted 0/27 variations there and 173/216 across the original
test matrix. For diagnostic requests from the recorded approach, points
on 2435 (−21.783, −2.794, −1.417) and 2512 (−21.752, −3.804, 1.656)
each accepted 27/27. Units are metres and radians. A single through goal
avoids an unintended stop at the bend.

### Path consistency

The optional profile checks the reference, reduces lane limits on curves
of at least 0.70 inverse metres, narrows the elastic band's adjustment
and increases lateral tracking weights. MPT still has steering constraints,
the outside-road check and the normal obstacle and stop processing. It can
deviate from the line. The profile never publishes a replacement trajectory.

The [bicycle comparison](../README.md#follow-the-authored-path) used the
same 33 lag and noise cases as the first-turn tests. All finished.
This test exercises the geometry and lane limits with a separate tracker.

| Elevator geometry | Bend speed request | Runs outside the road | Minimum projected gap |
|---|---:|---:|---:|
| v2.1 | 0.50 m/s | 20/33 | 0 cm |
| v2.1 | 0.35 m/s | 19/33 | 0 cm |
| v2.1-trial | 0.50 m/s | 0/33 | 14.9 cm |
| v2.1-trial | 0.35 m/s | 0/33 | 13.8 cm |

I also tested the ROS planner, follower, gate and nominal RC plant
between (−21.783, −2.794) southbound and (−21.783, −2.297) northbound.
The sandbox used isolated shared-memory transport and ROS launch with
stock containers. The plant supplies pose directly, so these tests
do not measure NDT. The table compares representative runs, including
transform timeouts that triggered emergency stops. Those interruptions
confound comparisons of the controller settings.

| Map and profile | Max car-to-plan error near 2498 | Road samples outside | Emergency entries | Lower-band gap |
|---|---:|---:|---:|---:|
| v2.1, standard | 6.6 cm | 36 | 6 | 5.1 cm |
| v2.1, follow-line | 2.6 cm | 0 | 44 | 8.5 cm |
| Trial, follow-line | 2.8 cm | 0 | 12 | 11.7 cm |
| Trial, follow-line, 0.45× simulator clock | 2.9 cm | 0 | 0 | 11.7 cm |

The original v2.1 trajectory near 2498 was within 1.6 cm of its reference
while the car cut inside. A preliminary geometry-only trial still crossed
the inside edge by 6.6 cm. A higher optimizer weight experiment failed to
engage. No diagnostic threshold was relaxed. The last run peaked at
0.526 m/s and stopped 0.42 m short of its test goal, failing both checks.
These short tests omit the bays and stage 3 and cannot pass the full mission.

The projected gap uses points with map Z of 0.55–1.60 m. The lower band
uses 0.20–0.45 m. Neither is height above a surveyed floor. In particular,
some points near (−21.80, −6.04) are more than a metre high. A projected
overlap cannot establish physical contact. Verify that feature and the
lower returns near (−22.79, −7.33) on site with the real chassis and sensor
mounts. Hold off on autonomous running.

## MPC preview

The lateral controller predicts the car's motion along a reference. Its
prediction window differs from the behavior planner's 7 m forward path.
The RC configuration uses a 0.319 m wheelbase, 0.10 m trajectory resampling,
50 prediction points and a nominal 0.10 s interval. The controller updates
every 0.03 s. The [MPC implementation](https://github.com/autowarefoundation/autoware_universe/blob/main/control/autoware_mpc_lateral_controller/src/mpc.cpp)
can lengthen the prediction interval to cover a minimum distance. The
installed controller's output is the best way to check the effective window.

I ran the installed Autoware 1.5.0 trajectory follower on isolated ROS
domains with fixed odometry, constant target speeds and repeated references.
I used a straight and a sampled section of the revised 2435–2489 entry,
holding the follow-line weights and delay model fixed. Each cell gives the
median XY arc length of the published predictions over the final 1.5 s
of a 3.5 s case, about 50 messages. The 5 m row isolates the minimum from
the other differences between standard and follow-line profiles.

| Points and minimum | Straight at 0.35 m/s | Turn at 0.35 m/s | Turn at 0.50 m/s |
|---|---:|---:|---:|
| 50, 5 m | 4.92 m | 4.82 m | 4.78 m |
| 50, 2 m | 1.92 m | 1.88 m | 2.40 m |
| 50, 1 m | 1.72 m | 1.68 m | 2.40 m |
| 35, 2 m | 1.92 m | 1.86 m | 1.83 m |
| 35, 1.5 m | 1.42 m | 1.37 m | 1.65 m |

The 50-point, 2 m profile spanned 5.36 s at 0.35 m/s on the turn.
The 50-point, 5 m case spanned 13.76 s. These are controller output
measurements. Fixed odometry cannot establish tracking quality. The solver
also reported polishing warnings while meeting its requested tolerance.
Full-stack comparison runs suffered trajectory and transform timeouts,
including an instance of 0.25 m/s from the follower and zero from the
gate. No new tuning was promoted from this experiment.

Use the existing 50-point, 2 m follow-line profile as the first simulator
comparison. Check steering oscillation, actual wheel delay, lateral error
and the whole footprint before considering a shorter horizon. Preserve
the physical limits and verify the real servo before changing the 0.24 s
input delay or 0.27 s model time constant.
