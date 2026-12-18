# Track 1 execution guide · Saturday, 19 December 2026

Start with **Car C, v3.1, manual RC and continuous NDT**. Compare a second
manual pass with NDT corrections withheld through the first left turn. Keep
the same camera, start, speed and door positions for both passes. Save a
separate bag for each. If stationary heading spins, resolve the IMU or
mounting issue before testing the turn.

Edit [launch.yaml](../launch.yaml) at the repository root for the car,
map, mode, stage range, NDT, ZED and speed settings. Each setting lists its
valid choices. For this chassis keep **`car: car_c`**, even on computer B.
Car C defaults to **ZED 51152367**. Confirm it is connected at the expected
mount. Its startup reading can change each time the camera opens.
The Stage 4 ceiling is **2.0 m/s** and the whole-section target is
**1.05 m/s**. The target leaves a 5% margin over the scoring threshold
when achieved. See [the v2 checks](#5-final-challenge-v2).

| Changes since `fcf5cd4` | What to select |
|---|---|
| v3.1 and v3.2 move the second parking stop 16 cm away from the wall and smooth the first left turn. | `--map v3.1` for the counterclockwise elevator loop or `--map v3.2` for clockwise. Bare `./launch.sh` still selects the draft. |
| ZED camera and built-in IMU are selected together by chassis. | `zed_serial.car_c` is 51152367. Car B uses automatic selection. |
| Car C uses zero fixed gyro offsets from this checkout. | Run `lab3/track1.sh imu-check` at rest after each start. Add `--drive` with the driving stack. |
| The live launcher and manual NDT test share a matcher selection. | Set `pose_source: ndt` for Autoware CPU or `pose_source: cuda_ndt` for CUDA (default). |
| A new manual test withholds NDT only at the first turn. | `lab3/track1.sh ndt-test --mode entry --map v3.1`. Always spell out the mode. Omitting it requests timed NDT shutdown. |
| One route can cover multiple stages with Enter at each stop. | Pair `./launch.sh --staged` with one `lab3/track1.sh stages` terminal. Without `--staged` the field cap remains 0.50 m/s. |
| Recorders include diagnostics. The Track 1 recorder includes stage permissions and speed limits too. | Use `lab3/record_track1.sh` for these tests. Use `benchmark` for a recorded Stage 4 attempt. |

## 1. Prepare the car

With the old stack stopped, update the car's AutoSDV checkout on the team
branch once with `git pull --ff-only`. Open **each terminal** inside it. Run these
commands to move to the repository root and load the local build.

```bash
cd "$(git rev-parse --show-toplevel)"
source install/setup.bash
unset ZED_SERIAL FIELD_CAR
git log -1 --oneline
ros2 pkg prefix --share individual_params
```

There are **no new submodule pins** since `fcf5cd4`. Check the speed
publisher and installed obstacle planner launch before driving. This
command prepares the temporary files without starting ROS nodes.

```bash
./launch.sh --dry-run --map v3.1 --follow-line --staged
```

Check for `vehicle_id:=car_c`, `ZED 51152367`, `gyro offsets 0/0/0` and an absolute path to
[imu_car_c.param.yaml](../src/lab/autosdv_lab3/config/localization/imu_car_c.param.yaml)
inside this checkout. This change alone needs **no rebuild, fork or submodule
update** on a working car. The field launcher, manual NDT test, mapping and
replay scripts pass this file directly to the IMU corrector and, when enabled,
the gyro bias estimator. A bare ROS launch can still use the installed defaults.
Restart the stack after updating. A dry run only checks the requested file.

The installed `individual_params` package still supplies the sensor mounts
and chassis settings. Its IMU YAML may still contain the old offsets. If
the prefix is unexpected, first source the intended workspace in a fresh
shell and check again. If the package is missing or stale, check for local
calibration edits with the TA before restoring the pinned version.

```bash
git submodule status -- src/param/autoware_individual_params
git submodule update --init -- src/param/autoware_individual_params
colcon build --packages-select individual_params --symlink-install
source install/setup.bash
ros2 pkg prefix --share individual_params
```

If the dry run reports an outdated install, build the two changed packages
in the configured AutoSDV environment and source the result again in every
terminal. A symlink install passing the check already has the changes.
A fresh clone needs the
[normal workspace setup](../README.md) first.

```bash
colcon build --packages-select autosdv_speed_limit autosdv_launch --symlink-install
source install/setup.bash
./launch.sh --dry-run --map v3.1 --follow-line --staged
```

Record the commit from `git log` with each bag. The new staged map keys
are `track1-4ce771a8569c45a8f626` for v3.1 and `track1-1d0500a546958475f62c`
for v3.2. These keys change if any of the four source map files change.
The staged sender also includes the ceiling, course speed and average target.

### Selecting a run

The checked-in defaults leave plain `./launch.sh` on the draft, at 0.50 m/s
without stage prompts. For the Saturday staged run set `map: v3.1`,
`follow_line: true` and `staged: true` in the YAML, or use the explicit
commands in section 4. Set `from_stage: 4` and `through: 4` for a speed-only
attempt. With a staged YAML, the two commands are `./launch.sh` in A and
`lab3/track1.sh stages` in D. Leave the recorder and monitor running.

- Command-line flags override the file. Pass the same `--car` to launch and
  stages if overriding the file. Use `--car car_b` only for a physical B
  chassis. It keeps the installed B gyro settings. Unset any conflicting `FIELD_CAR`. The manual
  NDT test reads the same car and ZED settings. Specify its map explicitly.
- A separate copy works with `--config FILE` in both launch and stages.
  The launcher prints the matching terminal command. Restart both after
  edits. Use `--no-follow-line` and `--no-staged` to override true settings.

### Choosing the NDT matcher

Set `pose_source` in `launch.yaml` or use `--pose-source` on the launcher
for one run. Confirm the printed `pose_source:=ndt` or `pose_source:=cuda_ndt`
before driving. These checks leave the car idle.

```bash
./launch.sh --map v3.1 --follow-line --staged --pose-source ndt --dry-run
./launch.sh --map v3.1 --follow-line --staged --pose-source cuda_ndt --dry-run
```

The dry run checks settings only. In the sourced car terminal, confirm
the chosen matcher is installed. CPU needs `autoware_ndt_scan_matcher`.
CUDA needs both `cuda_ndt_matcher` and `cuda_ndt_matcher_launch`.

```bash
# CPU
ros2 pkg prefix autoware_ndt_scan_matcher
# CUDA
ros2 pkg prefix cuda_ndt_matcher
ros2 pkg prefix cuda_ndt_matcher_launch
```

To compare matchers, repeat the manual baseline in section 2 with
`--pose-source ndt` and then `--pose-source cuda_ndt` on the `ndt-test`
command. Restart between runs and save distinct bags. Keep the same
matcher for the baseline and entry pair in sections 2 and 3. Both use the
same indoor parameters. Changing matcher does not recalibrate the ZED IMU.
Mapping uses neither matcher.

### Recording a fresh Car C map

Stop all other stacks first. **Mapping is pinned to Car C** regardless
of the field chassis selection. It reads the Car C serial from the root
`launch.yaml`. Verify `vehicle_id:=car_c` and the requested serial in A.
The recorder subscribes to active topics. Only the launcher selects the
camera. Keep the car under manual RC control.

```bash
# A
lab3/mapping.sh
```

```bash
# B, once the sensors are publishing and the car is still
lab3/track1.sh imu-check && lab3/record_map.sh
```

Keep the car still for the initial IMU samples. Check the opened camera
serial and the LiDAR and IMU streams. GLIM reads the camera IMU directly.
Changing the downstream corrector cannot repair a spinning camera stream.
Stop B with Ctrl+C before stopping A.
The new bag is under `lab3/bags/`. Check its topics with `ros2 bag info`
before leaving the site. A new scan can have a different map origin.

## 2. Baseline with the physical car under RC control

**One launcher at a time.** The manual test provides sensors, wheel speed,
localization and RViz. It has no actuator commands, planning, collision
avoidance or MRM. The RC operator is responsible for stopping. Never engage
Auto during either manual test.

**Terminal A** · With all stacks stopped, list the cameras. Match the
[serial number](https://support.stereolabs.com/articles/8431598864-how-can-i-get-the-serial-number-of-my-camera)
to its physical mount with the TA. If 51152367 is missing or on the wrong
mount, stop and set the verified Car C serial in `launch.yaml` before starting
the stack. Restart all terminals after a change.

```bash
/usr/local/zed/tools/ZED_Explorer --all
lab3/track1.sh ndt-test --map v3.1 --mode baseline
```

**Terminal B** · Record before setting the pose. Use a new name on each
attempt. Keep this terminal open so you can inspect the same bag afterward.

```bash
BAG="../bags/v31-baseline-$(date +%Y%m%d-%H%M%S)"
lab3/record_track1.sh "$BAG"
```

**Terminal C** · The check and monitor use the configured serial. The monitor
writes `samples.csv` and `events.jsonl` under the directory it prints.

```bash
lab3/track1.sh imu-check &&
  lab3/track1.sh live-log --hz 5
```

**Wait for PASS with Auto off.** The Car C check reads the six parameters
from the running corrector on the ZED topic and checks the expected serial
from the opened camera’s diagnostics. Hold still for five seconds. The screen requires a wheel
reading below 0.03 m/s in magnitude and at least 100 samples per IMU stream
in the last three seconds. The absolute mean Z rate must be at most
0.005 rad/s (0.29°/s) in both camera and base frames. These are screening
thresholds. Still check heading and turn direction below. If the check fails,
stay in manual, check the selected camera and workspace, restart while still
and retest. A persistent fault needs the TA to inspect the camera and mount.

1. Verify the opened device in the monitor or the driver's `Serial Number ->`
   message. The serial selects the whole ZED. It does not recalibrate its
   chassis transform or gyro offsets. Treat a mismatch or unknown mount as a stop.
2. Park on the approach to 2424, for example on 2427 near **(−16.6, 2.12)**
   facing decreasing map X. In RViz set **2D Pose Estimate** at the actual
   rear axle and heading. Confirm the scan fits both walls. Stay still for
   20 seconds. Expect near-zero wheel speed and corrected gyro Z, gravity
   near +9.8 m/s² on the upward axis and a stable EKF heading. Wait for
   `BASELINE`. The ten-second countdown leaves NDT enabled in this mode.
3. With the course clear, confirm corrected gyro Z is positive on a physical
   left turn and negative on a right turn under manual control. Stop for a
   sign error, spin, stale data or clear divergence. Restart the driver and
   repeat the stationary check if changing cameras.
4. Make one slow forward pass. Have an observer note the actual rear axle
   and heading at 6145, 6153 and 31024 with a timestamp or video. Stop if
   RViz goes toward 6322. Avoid reversing or lifting the car during a run.
   Wheel speed is unsigned. Record any interventions.
5. Once stationary, stop **B first** with Ctrl+C, then C and A. In B run
   `ros2 bag info "$BAG"`. Check for wheel, IMU, LiDAR, NDT pose, kinematic
   state, test status and correction messages. Missing planning and MRM
   signals are expected during these manual runs.

## 3. Repeat with the first-turn NDT test

Use the same approach in the same shells. Start A, B and C separately,
then initialize again while stationary. Keep the RC transmitter in manual.

```bash
# A
lab3/track1.sh ndt-test --map v3.1 --mode entry
```

```bash
# B
BAG="../bags/v31-entry-$(date +%Y%m%d-%H%M%S)"
lab3/record_track1.sh "$BAG"
```

```bash
# C
lab3/track1.sh imu-check &&
  lab3/track1.sh live-log --hz 5
```

![First-turn marks, reported RViz offset and synthetic EKF comparison](entry.png)

| Monitor | What the RC operator should check |
|---|---|
| Waiting → APPROACH → ARMED | Initialize upstream of 6145. Wait for fresh accepted NDT at rest. ARMED begins on inbound 2424. Stop if the state is wrong at the mark. |
| HOLD at 6145 (−19.89, 1.08) | The matcher continues publishing. The test EKF uses wheel speed and gyro yaw rate alone. Expect about 9.1 s over 4.57 m at 0.50 m/s. |
| Near 6153 (−21.06, 0.46) | Compare the physical left turn with EKF and raw NDT. The reported wrong branch is 6322 (−21.98, 4.75). |
| CHECK at 31024 (−22.38, −2.26) | This point on inbound 2435 is next to the requested return way 5015. Look for three consecutive post-exit fixes agreeing with the EKF within 15 cm and 6° at their scan times. |
| RESUMED | Verify the real pose against the map, stop and save the bag. The test is for one crossing. |
| **STOP** or missing monitor | **Stop by RC immediately.** STOP is a warning and blocks corrections. It cannot brake. Restart from upstream after investigating. |

A `pose is not updated` EKF error appeared about two seconds into HOLD
in simulation. This is why the experiment is isolated from the driving
stack. Leave the diagnostics enabled. Treat other faults or a persistent
error after recovery as a reason to stop. A stale EKF or twist during HOLD,
loss of the inbound path, two seconds without recovery after the exit or
20 seconds total without recovery leaves corrections blocked.

The test also checks fixes on the approach and after recovery. A bad initial
pose or biased gyro can keep valid NDT out. Agreement between two estimates
alone cannot verify the real pose. Use the observer's marks.

| Evidence at the same scan time | What to investigate first |
|---|---|
| The corrected gyro or fused twist points right while the car turns left. | Camera identity, IMU frame and mounting, gyro calibration and timestamps. Withholding NDT can make this worse. |
| The EKF follows the physical turn through HOLD while the NDT pose moves toward 6322. | Compare the NDT seed, result, input points and score for a false match. Save both passes. |
| Both drift together or both disagree with the observer. | Check the initial alignment, wheel scale, slip, timing and TF. NDT is seeded by the EKF, so the estimates are coupled. |

Compare `/localization/pose_estimator/pose_with_covariance` with
`/localization/kinematic_state` and `/localization/twist_estimator/twist_with_covariance`.
During HOLD, `/track1/ndt_test/status` should show HOLD and
`/track1/ndt_test/correction` should be silent. Stop the recorder first
as above. See the [measurements and simulation limits](../lab3/track1/FIELD_REPORT.md#first-turn-localization-experiment).

## 4. Staged driving after normal localization is reliable

Close the manual test. Use normal NDT for this launch. If the baseline
still jumps, keep the session manual even if the entry experiment worked.
Keep a manual override available. Check the physical course and both turns.

```bash
# A
./launch.sh --map v3.1 --follow-line --staged
```

```bash
# B
BAG="../bags/v31-staged-$(date +%Y%m%d-%H%M%S)"
lab3/record_track1.sh "$BAG"
```

```bash
# C
lab3/track1.sh live-log --hz 5
```

Terminal D automatically runs the five-second Car C check
before it can send requests. It also verifies the vehicle ID, real hardware
mode, live clock, dry-run flag and positive steering ratio. Check the printed
steering center and ratio against the car's calibration. The pinned C profile
uses 400 and +132. To run this check separately in a sourced shell, use
`lab3/track1.sh imu-check --drive`.

Initialize in RViz near the start on 2106, **(2.02, −0.32)** facing
decreasing X. Clear any previous route and leave Auto off. The launch holds
a zero speed request until permission. In **terminal D** use the command
printed by A. With the shipped settings this is equivalent to the following
full run.

```bash
lab3/track1.sh stages --map v3.1 --from-stage 1 --through 4
```

**For Stage 4 alone**, use the same A, B and C commands. Start the rear
axle about 1.15 m before 2385, near **(−19.90, 25.41)** with heading
**+26°** from map +X on both v3 maps. Initialize at the actual pose.
Run only this stages command in D.

```bash
lab3/track1.sh stages --map v3.1 --from-stage 4 --through 4
```

- To finish after the elevator loop, use `--through 2`. To run only that
  stage, use `--from-stage 2 --through 2` with the rear axle 0.4–2.4 m
  before 2424. The same offset applies before 2385 for a Stage 4 only run.
- Wait for the stationary prompt in D, then press **Enter**. The first
  permission requests one route to the chosen final goal. Inspect it,
  then engage Auto manually in RViz only when ready. Avoid a second RViz
  goal or speed override. Enter again only when stopped and prompted at
  each stage. Early input is discarded. Use `q` then Enter to finish there.
- A missing prompt can mean wrong start, stale localization, nonzero
  selected speed, or mismatched launch and stage maps. Use the same checkout
  and map for all commands, including grading. On a fault take manual
  control and stop. The terminal only requests a speed limit.
- Stage 4 runs from 2385 into 2417. The request stays at 1 m/s over
  the bump, rises on 2410 and drops before the 2 km/h lanelet 2417.
  Monitor the measured peak and running average in D. The speed publisher
  caps requests. The car can still overshoot. Take manual control on a fault.

Keep recording at least one second after the final stop. Stop B first.
For a bag containing Stage 4, in the same B shell run the following.

```bash
ros2 bag info "$BAG"
lab3/track1.sh benchmark --map v3.1 "$BAG" --out "$BAG-stage4.json"
```

Read `full_avg_mps`, `average_margin_mps`, `met_target`, `peak_mps` and
`estimated_points_of_15`. Check `checks`, `stage4_peaks_mps` and `reason`
for failures. The bag carries the run's ceiling and target. Missing permission
or coverage fails grading. For v3.2 change every map argument and bag label.
The older v3.1/v3.2 filenames stayed the same but their map hashes changed.

**Known test limits.** The short v3.1 MPC test stayed on the road but
stopped 0.56 m short of its temporary goal and briefly reached 0.526 m/s
with a 0.50 m/s cap. The mission planner returned the expected routes
then crashed during shutdown. Check for old processes before relaunching.

## 5. Final challenge v2

| Challenge | What to verify |
|---|---|
| Parking | Decelerate, stop inside the marked bay, wait and continue. |
| U-turn | Stay within 4 × 4 m. Up to 50 s gives 20 points. Each additional 10 s costs 2 points down to zero at 150 s. The simulation counts a started interval conservatively. Time the actual marks on site. |
| Obstacle | Measure from the front of the car. The planner requests 0.65 m. Verify at least 0.50 m of actual clearance, then continued travel after removal. |
| Speed | At least 1 m/s average across Stage 4 is required. The peak alone counts for up to 10 points. Below 2.0 earns zero peak points, exactly 2.0 earns 6, 2.5 earns 8 and 3.0 earns 10. Slowing down earns up to 5 more. |

There is **no one-second peak hold**. With a 2.0 m/s ceiling, only a
measured peak of exactly 2.0 can earn peak points within that ceiling.
The rehearsal benchmark keeps the official 1 m/s minimum separate from
our 1.05 m/s target. It measures from crossing into 2385 until the first
measured stop near the inset goal in 2417. The approach-to-bump average
is diagnostic. Check the physical timing marks against the map.

**Allow for a narrow margin on the first run.** The [48 RC simulations](../lab3/track1/FIELD_REPORT.md#final-challenge-v2-rehearsal)
averaged 1.010–1.019 m/s with measured peaks of 1.981–1.993 m/s.
They cleared the official average but missed our 1.05 target and earned
zero peak points. Keep the 2.0 m/s ceiling for the first trial. Inspect the
bag's `average_margin_mps` and `peak_mps` before judging performance.
The benchmark reports a failed peak check even when the average qualifies.

## Other launch options

- To change cameras for one run, pass `--zed-serial NUMBER` to the launcher,
  monitor, check and stages commands. This overrides `ZED_SERIAL` and the YAML.
  To restore automatic selection set `car_c: null` under `zed_serial`, unset
  `ZED_SERIAL` and omit the flag. Verify the opened camera and mount manually.
  Both `record_map.sh` and `record_lap.sh` include diagnostics.
- Off the car, use `lab3/track1.sh ndt-test --map v3.1 --mode entry --replay`
  with `lab3/play_bag.sh "$BAG" --rate 0.5` in the shell holding the bag
  path. Initialize manually in RViz. Replay defaults to CPU NDT. Add
  `--cuda` to the launcher on compatible hardware. Omit the serial flag.
  For ordinary stack replay use `lab3/replay.sh --track1 --map v3.1`
  instead. Keep replay isolated from any live stack.
- The [timed NDT test](../lab3/README.md#timed-ndt-test) still offers
  `baseline`, `shadow` and `off` with `--after 10`. Entry uses the map
  instead of a timer. It accepts v3.1 and v3.2 only.
