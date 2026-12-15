# Track 1 execution guide · Saturday, 19 December 2026

Start with **Car C, v3.1, manual RC and continuous NDT**. Compare a second
manual pass with NDT corrections withheld through the first left turn. Keep
the same camera, start, speed and door positions for both passes. Save a
separate bag for each. If stationary heading spins, resolve the IMU or
mounting issue before testing the turn.

| Changes since `fcf5cd4` | What to select |
|---|---|
| v3.1 and v3.2 move the second parking stop 16 cm away from the wall and smooth the first left turn. | `--map v3.1` for the counterclockwise elevator loop or `--map v3.2` for clockwise. Bare `./launch.sh` still selects the draft. |
| ZED camera and its built-in IMU can be selected together. | `--zed-serial "$SN"` in the live launcher and monitor. Keep `car_c` even on computer B. |
| A new manual test withholds NDT only at the first turn. | `lab3/track1.sh ndt-test --mode entry --map v3.1`. Always spell out the mode. Omitting it requests timed NDT shutdown. |
| One route can cover multiple stages with Enter at each stop. | Pair `./launch.sh --staged` with one `lab3/track1.sh stages` terminal. Without `--staged` the field cap remains 0.50 m/s. |
| Recorders include diagnostics. The Track 1 recorder includes stage permissions and speed limits too. | Use `lab3/record_track1.sh` for these tests. Use `benchmark` for a recorded Stage 4 attempt. |

## 1. Prepare the car

From the updated AutoSDV checkout, run this in **each terminal**. Adjust
the first line if the car's clone is elsewhere. Source the workspace built
on that machine. The parent folder containing the bags has no setup script.

```bash
cd ~/lab4_final/AutoSDV
source install/setup.bash
git log -1 --oneline
```

For an existing build of `fcf5cd4` there are **no new submodule pins**.
The map, ZED selector and manual test run from the checkout. Check the
installed staged speed node once, before starting any launchers.

```bash
python3 -c 'from autosdv_speed_limit.speed_limit import staged_limit'
lab3/track1.sh ndt-test --help
```

If the import fails, build the updated package in the configured AutoSDV
build environment and source the result again in every terminal. A symlink
install passing the import already has the change. A fresh clone needs the
[normal workspace setup](../../README.md) first.

```bash
colcon build --packages-select autosdv_speed_limit --symlink-install
source install/setup.bash
python3 -c 'from autosdv_speed_limit.speed_limit import staged_limit'
```

Record the commit from `git log` with each bag. The new staged map keys
are `track1-4ce771a8569c45a8f626` for v3.1 and `track1-1d0500a546958475f62c`
for v3.2. These keys change if any of the four source map files change.

## 2. Baseline with the physical car under RC control

**One launcher at a time.** The manual test provides sensors, wheel speed,
localization and RViz. It has no actuator commands, planning, collision
avoidance or MRM. The RC operator is responsible for stopping. Never engage
Auto during either manual test.

**Terminal A** · With all stacks stopped, list the cameras. Match the
[serial number](https://support.stereolabs.com/articles/8431598864-how-can-i-get-the-serial-number-of-my-camera)
to its physical mount with the TA. Enter just its digits.

```bash
/usr/local/zed/tools/ZED_Explorer --all
read -rp 'ZED serial number > ' SN
lab3/track1.sh ndt-test --map v3.1 --mode baseline --zed-serial "$SN"
```

**Terminal B** · Record before setting the pose. Use a new name on each
attempt. Keep this terminal open so you can inspect the same bag afterward.

```bash
BAG="../bags/v31-baseline-$(date +%Y%m%d-%H%M%S)"
lab3/record_track1.sh "$BAG"
```

**Terminal C** · Enter the same serial again in this shell. The monitor
writes `samples.csv` and `events.jsonl` under the directory it prints.

```bash
read -rp 'Expected ZED serial number > ' SN
lab3/track1.sh live-log --hz 5 --zed-serial "$SN"
```

1. Verify the opened device in the monitor or the driver's `Serial Number ->`
   message. The flag selects the whole ZED. It does not recalibrate its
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
lab3/track1.sh ndt-test --map v3.1 --mode entry --zed-serial "$SN"
```

```bash
# B
BAG="../bags/v31-entry-$(date +%Y%m%d-%H%M%S)"
lab3/record_track1.sh "$BAG"
```

```bash
# C
lab3/track1.sh live-log --hz 5 --zed-serial "$SN"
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
as above. See the [measurements and simulation limits](../../lab3/track1/FIELD_REPORT.md#first-turn-localization-experiment).

## 4. Staged driving after normal localization is reliable

Close the manual test. Use normal NDT for this launch. If the baseline
still jumps, keep the session manual even if the entry experiment worked.
Keep a manual override available. Check the physical course and both turns.

```bash
# A
./launch.sh --map v3.1 --follow-line --staged --zed-serial "$SN"
```

```bash
# B
BAG="../bags/v31-staged-$(date +%Y%m%d-%H%M%S)"
lab3/record_track1.sh "$BAG"
```

```bash
# C
lab3/track1.sh live-log --hz 5 --zed-serial "$SN"
```

Initialize in RViz near the start on 2106, **(2.02, −0.32)** facing
decreasing X. Clear any previous route and leave Auto off. The launch holds
a zero speed request until permission. In **terminal D** run one command.

```bash
lab3/track1.sh stages --map v3.1 --from-stage 1 --through 4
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
- Stage 4 runs from 2385 into 2417. The rehearsal targets a 1 m/s average
  to the bump, steady speed over it, then 1.95–2.00 m/s for at least one
  second after the bump in 2410. The ceiling is **2 m/s**. The 3 m/s
  challenge and a new real-car PID tune are outside this rehearsal.

Keep recording at least one second after the final stop. Stop B first.
For a bag containing Stage 4, in the same B shell run the following.

```bash
ros2 bag info "$BAG"
lab3/track1.sh benchmark --map v3.1 "$BAG" --out "$BAG-stage4.json"
```

Read `passed`, `checks`, `stage4_peaks_mps` or `reason`. Missing permission
or coverage fails grading. For v3.2 change every map argument and bag label.
The older v3.1/v3.2 filenames stayed the same but their map hashes changed.

**Known test limits.** The short v3.1 MPC test stayed on the road but
stopped 0.56 m short of its temporary goal and briefly reached 0.526 m/s
with a 0.50 m/s cap. The mission planner returned the expected routes
then crashed during shutdown. Check for old processes before relaunching.

## Other launch options

- The environment variable `ZED_SERIAL` also selects the live camera.
  A flag overrides it. To restore automatic selection run `unset ZED_SERIAL`
  and omit the flag. A separate mapping session uses
  `lab3/mapping.sh --zed-serial "$SN"` and `lab3/record_map.sh` in another
  terminal. Both `record_map.sh` and `record_lap.sh` now include diagnostics.
- Off the car, use `lab3/track1.sh ndt-test --map v3.1 --mode entry --replay`
  with `lab3/play_bag.sh "$BAG" --rate 0.5` in the shell holding the bag
  path. Initialize manually in RViz. Replay defaults to CPU NDT. Add
  `--cuda` to the launcher on compatible hardware. Omit the serial flag.
  For ordinary stack replay use `lab3/replay.sh --track1 --map v3.1`
  instead. Keep replay isolated from any live stack.
- The [timed NDT test](../../lab3/README.md#timed-ndt-test) still offers
  `baseline`, `shadow` and `off` with `--after 10`. Entry uses the map
  instead of a timer. It accepts v3.1 and v3.2 only.
