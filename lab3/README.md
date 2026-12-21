# Lab 3 team scripts

For Saturday's Car C session use the [Track 1 execution guide](../exec_guide/README.md).
It covers changes since `fcf5cd4`, the manual first-turn test and staged runs.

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

## 室內實車 NDT 即時監看

使用含有 checker 的 checkout。在實車 ROS 環境的 Bash 終端，從 AutoSDV 根目錄執行：

```bash
source scripts/env.sh
colcon build --packages-select autosdv_lab3 --symlink-install
source scripts/env.sh
ros2 run autosdv_lab3 lab3_ndt_checker
```

每次上車都要啟動最後一行。保持這個終端開著，在另一個同 ROS domain 的終端依原本流程啟動實車、設定初始位置。尚未初始化會顯示 `waiting for localization initialization`。資料齊全後，正常訊息是 `NDT and independent motion consistent`。狀態改變時會印出原因，持續異常每 5 秒提醒一次。要看即時數值，可在另一個終端執行：

```bash
ros2 topic echo /lab3/ndt_health --once
```

| 狀態 | 現場怎麼讀 |
|---|---|
| OK | 原始 NDT 位姿、分數、迭代次數、matcher 診斷及輪速／陀螺儀都有更新，近期運動相符。仍需確認初始位置。 |
| WARN | 例如 NVTL 剛跌破 2.0、迭代達 30 次，或輪速／陀螺儀還缺一段時間對得上的資料。 |
| ERROR | 例如 NVTL 連續低於門檻達 0.5 秒、matcher 停用、輸入異常，或 NDT 位姿與車身運動不符。 |
| STALE | 尚未初始化、缺 topic，或資料已過期。位姿／分數／迭代／輪速的預設期限為 0.6 秒，matcher 診斷為 2 秒。看訊息指出哪個來源缺資料。 |

checker 以 NDT 位姿的時間戳為準，在最長 2 秒內積分帶正負號的車速及 yaw rate，與原始 NDT 的平面位置及朝向比較。位置差超過 0.35 m 或朝向差超過 20° 時鎖定 ERROR。NDT 中斷超過整個比較視窗後重新出現，也會鎖定 ERROR，因為此時無法核對中斷前後的位置。這兩種情況請人工停車、比對 RViz 的掃描與地圖，再從 Autoware 重新初始化定位。checker 觀察到離開再進入 INITIALIZED 後重新評估。它只發布告警，車輛控制仍由原系統負責。

NVTL 與迭代門檻對應此分支的室內 matcher 設定，其餘門檻為待實測的初值。相似走廊內，穩定但錯誤的初始位置可能保持高分且運動一致。打滑或輪速／IMU 的時間誤差也可能導致運動差異。用 `bash lab3/record_lap.sh` 可將原始輸入與告警錄進同一包，下次定位跑掉時可對照告警時間與現場觀察。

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

For the December 15 course, use the [stage permission instructions](#stage-permissions-and-speed-control).
First check localization under manual control. A spinning or drifting pose at
standstill rules out an autonomous test even when LiDAR messages are arriving.
See [selecting a ZED and checking its IMU](#selecting-a-zed-and-checking-its-imu)
when several cameras are connected.

The computer labelled B is on the C chassis. Edit the commented
[launch.yaml](../launch.yaml) before the session. Both `./launch.sh` and
`lab3/track1/run.sh` select `car_c`, CUDA NDT, v4.6 and RViz goal mode.
The default v4.6 trial caps Stage 2 at 0.28 m/s and every other stage at
0.35 m/s, including Stage 4. The physical chassis selects `car_b` or `car_c`.
They refuse a conflicting `FIELD_CAR`. Set `pose_source: ndt` for CPU or
`pose_source: cuda_ndt` for GPU. The mapping launcher always uses
`car_c` and `record_map.sh` records the active sensors. The marked draft
is for supervised evaluation. Read the [bag analysis and test results](track1/FIELD_REPORT.md)
before enabling drive. Localization at 2222 and live obstacle detection still
need validation.

For v4.6, [update and rebuild the pinned CUDA matcher and launch package](track1/V46.md). The scripts and maps run from the checkout. The launch
package is also changed. Source `install/setup.bash` in a fresh terminal and
confirm that the installed launch files point to this checkout. A normal
`just build` uses symlinks. For a copied install, rebuild `autosdv_launch` and `autosdv_speed_limit`
and source the workspace again. From `c9c76ce`, also refresh `autosdv_lab3`
and `autosdv_rc_sim` because the intervening commit changed those packages.
For a fresh checkout, run the following setup once and test in a simulator
isolated from the car.

```sh
git submodule update --init --recursive
just setup-autoware-data
just build
source install/setup.bash
lab3/track1.sh ros-sim --field --map lab3/maps/track1-marked-draft --out tmp/track1
```

The field simulation requests one route through both bays at the field cap.
It publishes a stationary test object and removes it only after a measured stop.
Inspect `metrics.json`, `trace.csv`, `trajectory.csv`, `control.csv` and `stack.log`
in the run directory. The kinematic bench below uses a separate scripted tracker.

Use the same map name in the simulator, replay or live launcher. Omitting
`--map` uses the selection from `launch.yaml`. Run `lab3/track1.sh check-planning`
with matching options after the stack starts to verify a staged or RViz profile.

| Name | Folder | Lanelets after bay 2 | Launch in manual mode |
|---|---|---|---|
| `draft` | `lab3/maps/track1-marked-draft` | 2177 → 2170 → 2222 | `./launch.sh --map draft` |
| `v2.1` | `lab3/maps/track1-v2.1` | 2427 → 2424 → 2438 | `./launch.sh --map v2.1` |
| `v2.1-trial` | `lab3/maps/track1-v2.1-trial` | Same diagonal, revised elevator loop | Offline trial below |
| `v2.2` | `lab3/maps/track1-v2.2` | 2579 → 2529 → 2543 | `./launch.sh --map v2.2` |
| `v3.0` | `lab3/maps/track1-v3.0` | v2.1-trial on the December 14 point cloud | `./launch.sh --map v3.0` |
| `v3.1` | `lab3/maps/track1-v3.1` | Moved 2157, circular counterclockwise loop | `./launch.sh --map v3.1` |
| `v3.2` | `lab3/maps/track1-v3.2` | Same parking, clockwise loop | `./launch.sh --map v3.2` |
| `v3.3` | `lab3/maps/track1-v3.3` | Wider clockwise loop, original scan | `./launch.sh --map v3.3` |
| `v3.4` | `lab3/maps/track1-v3.4` | Compact clockwise loop, original scan | `./launch.sh --map v3.4` |
| `v4.1` | `lab3/maps/track1-v4.1` | Wider clockwise loop, open door | `./launch.sh --map v4.1` |
| `v4.2` | `lab3/maps/track1-v4.2` | Wider counterclockwise loop, open door | `./launch.sh --map v4.2` |
| `v4.3` | `lab3/maps/track1-v4.3` | Compact clockwise loop | `./launch.sh --map v4.3` |
| `v4.4` | `lab3/maps/track1-v4.4` | Wider clockwise entry | `./launch.sh --map v4.4` |
| `v4.5` | `lab3/maps/track1-v4.5` | Left-offset clockwise entry | `./launch.sh --map v4.5` |
| `v4.6` | `lab3/maps/track1-v4.6` | 1.23 m clockwise arc with tapered boundaries | `bash lab3/track1/v46.sh manual-dr` |

See [Car C v4.6 U-turn trials](track1/V46.md) for the new route and comparison.
See [Car C v4.5 checks](track1/V45.md) for the low-speed steering trial and sensor diagnostics.

For example, run `lab3/track1.sh ros-sim --field --map v2.1 --out tmp/track1`
or `lab3/replay.sh --track1 --map v2.2`. The v2 proposals use a different
elevator direction and an inset test goal at (6.00, 25.35), yaw 0.006 rad.
Their original road ends near x = 6.82 m, leaving too little room for the
vehicle front at the draft goal. See the [clearance comparison](track1/FIELD_REPORT.md).
The proposals are for testing. None is cleared for autonomous use.

### Stage permissions and speed control

**Regular mode** uses your RViz pose, goal and manual Auto engagement without
Enter. Use [the field steps](../exec_guide/README.md#regular-rviz-run-without-enter)
and [the correct map poses](track1/OPEN_DOOR.md). Approach 2385 from
2396 and set the goal on 2417 for Stage 4. A short goal on 2410 or a
start beyond the bump keeps the ordinary cap. Stale wheel, odometry or NDT
data requests zero. The Stage 3 LiDAR stop hold and Stage 4 profile are
available on v3.1–v3.4 and v4.1–v4.6. Other maps retain a fixed cap.

**Optional staged mode** uses the same maps and still requires Enter. See the [map comparison and
test limits](track1/FIELD_REPORT.md#december-15-staged-runs). Use a built
workspace and run `source install/setup.bash` from the AutoSDV root in each
terminal. No submodule pins changed. Check the installed speed and launch packages
with `./launch.sh --dry-run --map v3.1 --staged --follow-line`.
If either package is stale, run
`colcon build --packages-select autosdv_speed_limit autosdv_launch --symlink-install`
and source the setup again. A symlink install passing the check needs no rebuild.
Use the same `--config FILE` for both terminals if using a copy of the settings.

1. Before running the planner, use `lab3/track1.sh ndt-test --map v3.1 --mode baseline`.
   Check a stationary pose and both turns manually. Close this test before launching the full stack.
2. Start recording in a separate terminal with `lab3/record_track1.sh ../bags/staged-v31-run1`.
   Use a new directory per attempt and keep recording through the final standstill.
3. Start `./launch.sh --map v3.1 --follow-line --staged`. Initialize the pose in RViz,
   clear old routes and leave Auto off. The staged default speed request starts at zero.
4. In another terminal run `lab3/track1.sh stages --map v3.1 --from-stage 1 --through 4`.
   Press Enter at the first stationary prompt to request **one route** to the selected
   final goal. Review the path and engage Auto in RViz when ready. Each subsequent
   permission releases a planned speed hold on the same route. The terminal never
   engages Auto, clears a route or sends actuator commands. Do not set another goal
   or override the speed in RViz during the run.
5. Stop the recorder after at least one second at the finish. Grade the bag with
   `lab3/track1.sh benchmark --map v3.1 ../bags/staged-v31-run1 --out /tmp/stage4.json`.

For clockwise travel use v3.2, v3.3 or v4.1 consistently in all terminals. Set `--through 2` to
end after the loop. For a Stage 4 attempt alone use `--from-stage 4 --through 4`
with the rear axle 0.4–2.4 m before 2385 on 2396, aligned with the route.
Stages 2 and 3 use the same start window relative to their gates. Stage 1 starts
near the v3.0 pose below. The terminal discards early input. It requires 0.75 s
at rest and a zero selected speed limit. Enter at each prompt to proceed or
type `q` then Enter to finish there.

| Stage | Entry | Goal if selected as last stage |
|---|---|---|
| 1 | Start pose on 2106 | 2427 after both parking stops |
| 2 | 2424 toward the elevator | 2512 on the return |
| 3 | 2255 outbound | 2396 before the speed section |
| 4 | Start of 2385 | Inside 2417 with room for the front of the car |

The earlier default 1.8 km/h cap explains why increasing the 2410 tag alone
could not raise speed. With `--staged`, the default-limit publisher requires
fresh requests from one matching terminal. Requests expire in 0.35 s. The
effective limit may be lower due to other Autoware constraints. If the terminal
exits, the watchdog requests zero while the speed node is running. These are
planner requests. Keep the manual override available. On a fault take control,
check the car is stopped, resolve the cause and reset the route before trying again.

Stage 4 targets **1.05 m/s over the full segment** and requests 1 m/s up to
and across the bump. Acceleration starts only after the bump window and entry
into 2410. The Track 1 ceiling is **2.5 m/s**. The governor reduces the
request near the peak to limit overshoot and brakes before the 2 km/h
lanelet 2417. Autoware handles the final stop.
Lanelet 2410 allows 9 km/h on v3.1–v3.4 and v4.1–v4.6. The Car C speed PID is unchanged. The speed request rises by at most 1.6 m/s per second and stays within 0.60 m/s above feedback during acceleration.

The v2 benchmark reports the first-section average, bump range, measured peak,
overall average, speed points and finish error. The scoring threshold is
1 m/s across Stage 4. Any peak below 2 m/s earns zero peak points.
See [v2 scoring](../exec_guide/README.md#5-final-challenge-v2). Compare the
request, default, selected and smoother limits, follower, command, wheel and odometry peaks in `stage4_peaks_mps`
to see where speed is being limited. It checks standstill at the finish,
lane limits, continuity and pose consistency. Staged mode also checks the
permission and initial stop. RViz mode checks the recorded fast phase and map key. Missing evidence or a
failed check gives a nonzero exit code. Record one attempt per bag. Earlier bags
lack the permission events. For a longitudinal simulation use
`lab3/track1.sh stage-bench --map v3.1 --variant all --out /tmp/plant.json`.
`marked-bench` estimates U-turn time and checks obstacle clearance with a
simulated box. The longitudinal plant models more of the speed response.

### December 14 map

Select `v3.0` to keep the v2.1-trial path, both stop signs and the elevator
turn on the new scan. Use the [alignment overlay](track1/figures/v3-alignment.png)
and [field report](track1/FIELD_REPORT.md#v30-map-alignment) to check both turns.
The scan has its own Local frame. In RViz, use the new start near
**(2.021, −0.317)** facing **177.25°** and the through goal near
**(6.766, 24.437)** facing **−2.41°**. Discard saved poses from the v2 frame.

For a manual localization check with continuous NDT fusion, run
`lab3/track1.sh ndt-test --map v3.0 --mode baseline` from a sourced workspace.
This command leaves planning, control and the vehicle interface off. Check
that the live scan follows both walls consistently before testing the planner.
The four map files can be used directly. No extra build or submodule step is
needed in an already built checkout of `6a3bfb3`.

### Follow the authored path

For a simulation with the through route, use
`lab3/track1.sh ros-sim --field --map v2.1-trial --follow-line --out tmp/track1`.
Compare against the same command without `--follow-line` and against `--map v2.1`.
The optional mode is also recognized by `launch.sh`. It does not engage the car.
The default launch enables this profile on v4.6 with RC obstacle avoidance overrides.

The mode accepts the v2 proposals, the elevator trial and all v3 and v4 maps. It requires a
single continuous chain of explicit centerlines, which the draft lacks on its last
straight. It checks the modeled steering angle and samples the vehicle footprint
against the local road. It writes a private copy of the map with lower limits
on tight curves, uses the [tracking profile](track1/follow_line.yaml), and
keeps stop signs, the obstacle planner, steering constraints and emergency
handling active. The speed requests are 0.35 m/s on tight bends and at most
0.50 m/s elsewhere outside the Stage 4 profile. Measured speed can overshoot. The extra simulator check
fails a follow-line run if emergency stops are observed.

To compare the geometry and lane speed limits without ROS, run this from the
repository root. The bicycle model uses a separate tracker and ideal map poses
with optional injected errors. It cannot validate the Autoware controller.

```sh
work=$(mktemp -d)
lab3/track1.sh prepare-line v2.1 "$work/original"
lab3/track1.sh prepare-line v2.1-trial "$work/trial"
lab3/track1.sh compare-turns --elevator --map v2.1 --map "$work/original" \
    --map v2.1-trial --map "$work/trial" --out "$work/elevator.csv"
```

Review the [elevator comparison and remaining limits](track1/FIELD_REPORT.md#elevator-trial)
before selecting a map. Measure the entrance, check the chassis and localize
manually before considering an autonomous test.

### Selecting a ZED and checking its IMU

The `car_c` preset uses the IMU inside the active ZED X Mini. Track 1 uses
LiDAR-only perception, but the ZED driver can still produce images. Selecting
a different serial switches the whole camera. It keeps the existing ROS
topics, chassis profile and calibration files. The driver supplies its own
camera-to-IMU transform. The Car C mount comes from `individual_params`.
The Track 1 launchers pass [zero fixed gyro offsets](../src/lab/autosdv_lab3/config/localization/imu_car_c.param.yaml)
directly from this checkout. Verify the selected mount with the TA and
follow the [live parameter and stationary checks](../exec_guide/README.md)
after every restart. Add `--drive` to the check with the driving stack.

1. Stop the other stack. List the connected cameras on the car with
   [ZED Explorer](https://support.stereolabs.com/articles/8431598864-how-can-i-get-the-serial-number-of-my-camera).
   Record each S/N and physical mount. Prefer the unit in the calibrated
   position. Start the [manual test](#timed-ndt-test) with NDT left on.

   ```bash
   source install/setup.bash
   /usr/local/zed/tools/ZED_Explorer --all
   read -rp 'ZED serial number: ' SN
   lab3/track1.sh ndt-test --map v3.1 --mode baseline --zed-serial "$SN"
   ```

2. In another sourced terminal enter the same number. The monitor reads
   the opened device's S/N from the driver's diagnostic hardware ID.
   The check fails for a missing, stale or mismatched ID when a serial is
   supplied. The monitor only warns. Neither controls the car. Check the driver's
   `Serial Number ->` startup message if diagnostics are unavailable.

   ```bash
   read -rp 'Expected ZED serial number: ' SN
   lab3/track1.sh imu-check --zed-serial "$SN" &&
     lab3/track1.sh live-log --zed-serial "$SN" --hz 5
   ```

3. Keep the vehicle still on level ground for 20 seconds. Compare the
   three-second mean gyro Z before and after correction, the corrected
   acceleration vector and the EKF heading. Expect near-zero rotation and
   approximately +9.8 m/s² on the upward axis. Gravity alone cannot tell
   you which way a camera faces. Verify the corrected gyro sign under
   supervised manual control, positive for a left turn and negative for
   a right turn. The CSV includes instantaneous readings and frame IDs.
   Stop and investigate if the serial, orientation, data freshness or
   stationary pose is wrong. Restart the driver between serials.
   See [the earlier bags](track1/FIELD_REPORT.md#zed-imu-comparison).

After checking calibration and localization, reuse the verified serial
for a field run or a mapping session. Run only one stack at a time.

```bash
./launch.sh --map v3.1 --staged --follow-line --zed-serial "$SN"
# For a separate mapping session
lab3/mapping.sh --zed-serial "$SN"
```

Car C defaults to the rear ZED X Mini and its IMU, serial **50838800** in
[launch.yaml](../launch.yaml). The serial selects the device. Verify the
mounting transform and yaw direction on the vehicle before enabling Auto.
The examples above override it for testing. The flag takes precedence over
`ZED_SERIAL`, which takes precedence over the file. To use automatic selection,
set `car_c: null` under `zed_serial`, unset the variable and omit the flag.
When overriding the serial, use the same number with the checker, monitor
and stages terminal. Bag replay ignores the environment and rejects a
live serial flag. The scripts prepare a private copy of the wrapper settings
for that launch. No rebuild or submodule change is needed on an existing
Track 1 installation. The mapping, lap and Track 1 recorders include
`/diagnostics` to preserve hardware IDs when the driver publishes them.

### Live log

Start this read-only monitor in another sourced terminal from the AutoSDV
root. It works with no route and can run alongside `lab3/record_track1.sh`.
There is no rebuild for the monitor. Ctrl+C closes its files.

```sh
source install/setup.bash
lab3/track1.sh live-log
```

The monitor prints the destination under `lab3/bags/live_*` and samples at
2 Hz. Use `--hz 5` for finer sampling, `--quiet` for file output only or
`--out /tmp/my-new-run` for a new directory. Add `--replay` when using a ROS
simulation or bag publishing `/clock`. Keep the bag recorder running if
you need the original message streams.

- `samples.csv` records ROS time, mode and route, position, heading, wheel
  speed, steering report, NDT input count, iteration count, likelihood
  and the time-aligned NDT/EKF gap. Rates are messages received in the last
  second of ROS time. A dash or blank means the sample is unavailable.
  API states can be latched. Check message ages when investigating a stop.
- The plan section shows the validated trajectory when available, or
  `scenario` for recordings with only the earlier planning output.
  Lateral error is positive on the left. The first zero-speed sample
  ahead can be the end of a plan. Check the stop and obstacle factors
  before attributing it to a collision risk. RSS is an AEB debug distance.
  The steering report is derived from commands on this car.
- `events.jsonl` records MRM, hazard, diagnostic and planning-factor changes
  between samples. For a minimal risk maneuver (MRM), inspect the request
  sender, single-point faults and diagnostic errors around the first
  `MRM_OPERATING` event. These are concurrent signals. They cannot always
  identify the initiating fault. The original bags lack those fault topics.
- The MPC line reports the published prediction's point count, XY arc length
  and time span. Compare the follower's command with the command gate's
  output. To inspect a turn in RViz, overlay the Autoware Trajectory displays
  for `/planning/trajectory` and
  `/control/trajectory_follower/lateral/predicted_trajectory` in the map frame.
  See the [controller preview measurements](track1/FIELD_REPORT.md#mpc-preview).

### Timed NDT test

For a position-based test at 6145, follow the
[manual entry procedure](../exec_guide/README.md#3-repeat-with-the-first-turn-ndt-test).
It keeps the matcher running and checks fixes near inbound 31024 before resuming fusion.

Use the RC transmitter in manual mode on a clear course. Stop the normal
stack first and run only one stack in the ROS domain. This launcher starts
the C chassis description, wheel reader, sensors, map, localization and RViz
adaptors. It has **no actuator, controller, planning, collision avoidance
or MRM**. Keep the car under direct manual control. Use a fresh terminal
with `source install/setup.bash`. No rebuild is needed on a car running
`09c288b`. Use the actual map name for that run.

```sh
lab3/track1.sh ndt-test --map v2.1 --after 10
```

In separate sourced terminals, start `lab3/record_track1.sh` and
`lab3/track1.sh live-log --hz 5` before setting the initial pose.

1. Park at a known mark just before the first turn. In RViz use **2D Pose
   Estimate**. Check the direction of the car and how well the scan fits
   the walls. Wait at rest. The timer starts after successful initialization
   and fresh NDT, EKF and wheel/gyro twist messages. A gap over one second
   during warmup restarts the timer. The timer checks message freshness.
   You still need to verify the initial alignment visually.
2. Wait for **OFF** from the test monitor. This is the default mode. It
   closes the EKF correction input and requests matcher deactivation. OFF
   requires a successful reply. The scan stream and EKF keep running.
   Missing-pose warnings after cutoff are expected. Stop if the wheel,
   IMU or EKF data become stale.
3. Drive forward manually through one turn. Record the physical heading
   and position at a marked exit or take synchronized video. Avoid reverse
   and handling during a measurement because wheel speed is unsigned.
   Reinitialize while stationary near 2476 for a separate short run.
   A new initialization restarts NDT and the timer. Ctrl+C stops the test.

Repeat at the same marks with the two comparison modes, one at a time.

```sh
lab3/track1.sh ndt-test --map v2.1 --mode shadow
lab3/track1.sh ndt-test --map v2.1 --mode baseline
```

**SHADOW** blocks NDT corrections after the same interval while keeping
the matcher running. The live log shows the gyro odometer yaw rate and
the signed NDT minus EKF yaw in degrees at the scan timestamp. Check these
alongside the XY gap, NDT height and point count. The raw pose remains on
`/localization/pose_estimator/pose_with_covariance`. The recorder also
captures `/track1/ndt_test/correction` (poses actually sent to the EKF)
and `/track1/ndt_test/status`. **BASELINE** leaves corrections enabled.
All three modes use the same relay. The normal field launcher is unchanged.

To try a fresh one-direction map immediately after `lab3/to_pcd.sh`, use
the single-cloud option. It leaves the existing map folders alone and
loads no lanelets. Set the pose in the **new** cloud's frame.

```sh
lab3/track1.sh ndt-test --pcd lab3/map/pointcloud_map.pcd --mode shadow
```

Add `--replay` to any test for sensor-only bag playback via
`lab3/play_bag.sh BAG` in another terminal. This uses the bag clock,
no hardware drivers and CPU NDT. Add `--cuda` to replay on the car's GPU.
Live tests read `pose_source` from `launch.yaml`. Override with
`--pose-source ndt` or `--pose-source cuda_ndt` on `ndt-test` or `./launch.sh`.
Avoid replaying the recorded localization outputs
into a running localizer. See the [paired replays](track1/FIELD_REPORT.md#timed-ndt-comparison).

### Manual checks

Keep v2.1 fixed for the localization baseline. Use a clear supervised test
area, stay in manual control and leave the route unset. Initialize the pose
at a verified mark. Run `lab3/track1.sh watch-localization` in a sourced
terminal alongside the recorder. Start with a standstill, then drive forward
only and stop at a second measured mark. Keep the LiDAR view clear. If the
vehicle must be moved by hand or reversed, record when and reinitialize
before the next forward run. See the [manual-drive findings](track1/FIELD_REPORT.md#manual-drive-localization).

For the next lab session, keep the vehicle in manual mode during these checks.

1. Run `./launch.sh`. To select another reviewed map use `./launch.sh --map DIR`.
   The directory needs `lanelet2_map.osm`, `pointcloud_map.pcd`,
   `map_projector_info.yaml` and `track.yaml` in the same frame.
2. Run `lab3/record_track1.sh` in a second sourced terminal before initializing
   or requesting routes. Record the actual wheel motion on video with a shared
   time cue. Use **2D Pose Estimate** at the measured pose, check wall alignment
   and run `just tool preflight` to diagnose unavailable modes.
3. Preview a single **2D Goal Pose** beyond both bays, aligned with the reference.
   Signs on 2113 and 2157 request a 3.5 s stop on each traversal. They resume
   automatically. Inspect both stops, the elevator and the obstacle approach
   separately before considering a through run. Verify physical stop position,
   dwell and obstacle detection with a spotter and an independent stop available.
4. Stop the recorder with Ctrl-C before shutting down the stack. The default
   destination is under `lab3/bags/`. Check disk bandwidth and free space first.

The [marked course](maps/track1-marked-draft/track.yaml) needs a physical survey.
Keep authored centerlines, stop lines and lane bounds aligned when editing it.
[Track 1 tuning](track1/cornering.yaml) applies to the simulator and field launch.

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
| Obstacle | Stop at least 0.50 m before the 0.30 m test box. Remove it after 2 s at rest, then verify passage. In the persistent-box control, success means the car stays stopped through the observation window. |
| Speed | Cap segments 1–3 at 1 m/s. In segment 4 cross the bump steadily, accelerate and slow down. Report the whole-segment average and peak. The synthetic practice map uses the 3 m/s challenge ceiling. |

Internal tolerances are in `track1/bench.py`. The v2 scoring calculations
are in `track1/challenge.py`. Earlier stored results used the v1 rules.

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
