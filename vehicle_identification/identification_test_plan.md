# Test Plan — Vehicle Model Identification (Arcus / RoboRacer)

> **Goal**: obtain a single, validated and traceable parameter set for the model shared by the three controllers (MAP, MPC, MPPI) and the simulator.
> **Related document**: [shared_model_architecture.md](shared_model_architecture.md) (where and how these parameters are used).
> **Reference material**: what each parameter means is in [Appendix A](#appendix-a--parameter-reference), what each script does in [Appendix B](#appendix-b--processing-scripts-to-write), and articles and videos to learn the models in [Appendix C](#appendix-c--learning-resources).

---

## Current state of Arcus (surveyed December 2, 2026)

Compared against the `arcus` repository (branch `global_localization`) and `arcus-simulation` (branch `improve_map_cleaner`). `arcus-vesc` (branch `main`) was reviewed for topic names, frames and the current VESC parameters: `speed_to_erpm_gain` 4514, `steering_angle_to_servo_gain` −0.75, `steering_angle_to_servo_offset` 0.545, `wheelbase` 0.325 (in `vesc_ackermann/launch/*.launch.xml`). These are the starting values that T05–T07 replace.

| Topic | What exists | Consequence for this plan |
|---|---|---|
| Recordings | `arcus/resources/`: `/scan`, `/tf`, `/tf_static`, `/odometry/filtered` (+ `/map`) | **Unusable for identification**: no commands (`/drive`), no IMU, no VESC data. A dedicated recording profile is needed (§1.3). |
| Manual control | `drive_controller`: gamepad → `/controller/drive` (speed = trigger × 3 m/s), publishes `/deadman_active` | The dead-man switch already exists; reuse it for the commander. |
| Multiplexer | `arcus_master`: priorities gamepad > safety > Pure Pursuit > disparity, output `/drive` | The `sysid_commander` plugs in as a new source (§1.2). |
| Localization | Particle filter → `/pf/pose/odom`; EKF (`robot_localization`) → `/odometry/filtered` (odometry + IMU) | v_x and r available from the EKF; v_y is not estimated anywhere (and if the EKF fuses VESC odometry with v_y = 0, its v_y is pinned near zero). `base_link` is on the **rear axle**, so any velocity read from these topics is the rear-axle velocity, not the CG velocity. T13a needs a usable v_y at 50 Hz: it is computed offline by `estimate_vy.py` (particle filter pose differentiation, as ForzaETH does) and checked in T00 step 7. |
| Vehicle parameters | Only in `pure_pursuit_params.yaml`: `wheelbase_m: 0.325`, `a_lat_max: 2.4`, `a_accel_max: 9.0`, `a_brake_max: 7.5` | No measured, documented values. `a_lat_max = 2.4 m/s²` is very conservative (≈ 0.25 g): probably compensating for unmodeled understeer. T13a–T13b will show how much there is to gain. |
| Simulator | `f1tenth_gym` vendored in the repository, **default parameters** (m = 3.74 kg, I_z = 0.047, l_f + l_r = 0.330 m, μ = 1.05, linear tires, steering delay of 2 steps of 10 ms) | The simulator is not the car: its wheelbase (0.330 m) already differs from Pure Pursuit's (0.325 m). |
| Calibration tools | `offline_sensor_calibration.py` (LiDAR beam model for the particle filter) | Reuse its rosbag and TF reading code for the identification scripts. |

---

## 0. Overview

| ID | Test | Parameters obtained | Speed | Duration | Depends on | Blocks |
|---|---|---|---|---|---|---|
| T00 | Preparation and checks | — | — | 1 h | — | everything |
| T01 | Geometry | L, track width, r_wheel, mechanical δ_max | static | 30 min | — | T05, T13a |
| T02 | Mass and weight distribution | m, l_f, l_r | static | 30 min | T01 | T03, T13a |
| T03 | Center of gravity height | h | static | 1 h | T02 | T14 (load transfer, optional) |
| T04 | Yaw inertia (bifilar pendulum) | I_z | static | 1 h | T02 | T13a, T14 |
| T05 | Steering offset | `steering_angle_to_servo_offset` | ≤ 1 m/s | 30 min | T00 | T06 |
| T06 | Steering gain and table | `steering_angle_to_servo_gain`, table δ(cmd) | ≤ 1 m/s | 2 h | T05 | T08, T13a |
| T07 | Speed gain | `speed_to_erpm_gain/offset` | 1–6 m/s | 1 h | T00 | T09, T10 |
| T08 | Servo dynamics | τ_δ, δ̇_max | ≤ 1.5 m/s | 1 h | T06 | T12, T14 |
| T09 | VESC speed loop | τ_v | 1–6 m/s | 1 h | T07 | T12, T14 |
| T10 | Max acceleration and braking | a_max(v), a_min(v) | 0–max | 1 h | T07 | speed profile |
| T11 | Coast-down (optional) | c₀, c₁, c₂ | 0–6 m/s | 30 min | T07 | — |
| T12 | Total delay | τ_delay | 1–3 m/s | 1 h | T08, T09 | T13a, T14, controllers |
| T13a | On-track tire identification (ForzaETH) | Pacejka (B, C, D, E) front/rear, MAP table | race | ½ day | T00 (v_y), T02, T04, T06, T12 | T13b, T14, dynamic MAP |
| T13b | Reduced steady-state circles (validation) | μ (D at the peak), understeer gradient, measured MAP table | 1–max | ½ day | T13a | T14 |
| T14 | Dynamic maneuvers + multi-step fit | Refined Pacejka, verified I_z | 2–max | 1–2 days | T13a, T13b | dynamic MPC/MPPI |
| T15 | Cross-validation | — (acceptance) | race | ½ day | T14 | parameter release |
| T16 | Quick procedure at competition | Pacejka on a new surface (T13a method) | race | 15 min | T13a, T14 | — |
| T17 | Per-sector grip | μ(s) per sector (raceline `mu` column) | race | ½ day, then each session | T13a, T13b (T15 for stage C) | speed profile, MPC, MPPI |

**Controller unlock phases**:
- **After T00–T07** → all three controllers in kinematic form (MAP ≈ Pure Pursuit, LTV-MPC, MPPI `kinematic_ST`).
- **After T08–T12** → δ̇/a inputs and delay compensation in MPC and MPPI.
- **After T13a–T13b** → dynamic MAP table.
- **After T14–T15** → NMPC and MPPI `dynamic_ST`, updated simulator.
- **After T17** → per-sector μ in the speed profile and in the controllers (runtime μ parameter).

---

## 1. Common rules

### 1.1 Equipment

- Kitchen scale with 1 g resolution (×2 ideally, for T02/T03), tape measure, caliper, protractor or inclinometer (phone).
- 2 thin non-elastic strings of 1.5–2 m (braided fishing line), a solid anchor point (T04), stopwatch.
- Chalk or floor-marking tape, cones.
- Phone filming at 240 fps (optional, T08).
- Protection: foam or bumpers around the test area for T10, T13b, T14.
- Charged batteries (≥ 2), voltmeter.

### 1.2 Software setup required before any driving test

| Item | Requirement |
|---|---|
| **Scripted command node** (`sysid_commander`) | Plays predefined open-loop command profiles (steps, ramps, chirps, constant steering) from a YAML file. Essential for reproducibility. **In Arcus**: publishes on `/sysid/drive`, added as a source in `arcus_master` with a priority **lower** than the gamepad and `safety_node`, and a new `SYSID` value in `arcus_msgs/ErrorCode` for the heartbeat (the master cuts off a source that is silent for more than 70 ms). |
| **Dead-man switch** | The gamepad button must be held for commands to go through; releasing = stop (speed 0). **In Arcus**: the commander only publishes while `/deadman_active` is true (published by `drive_controller`). Test before every session. |
| **Limits** | Max speed and max steering configurable per test, enforced downstream of the commander. |
| **Clock** | All nodes on the same machine or synchronized (chrony). Check that message timestamps are acquisition times, not publication times. |
| **Recording** | `ros2 bag record` with the topic list below, MCAP format. **In Arcus**: automatic in `sysid_commander`; `sysid_record` for runs without it (see [arcus_sysid](../code-and-simulation/arcus-repo/arcus_sysid.md), §4.5). |

**Running a profile.** Tests that have a profile in `arcus_sysid/profiles/` give the exact commands under **Run**: the first line checks the profile (segments, duration, distance driven) before going on track, the second plays it and records the bag. Replace `<surface>` with the surface label of the day (e.g. `polished-concrete`). Before launching, start the car stack **without Pure Pursuit or disparity**; after launching, release and press the dead-man button to start, and again after each pause. Full workflow: [arcus_sysid](../code-and-simulation/arcus-repo/arcus_sysid.md), §3.

### 1.3 Topics to record (Arcus names)

Names checked against `arcus-vesc` (`vesc_driver`, `vesc_ackermann`, `arcus_bringup`) and `arcus` (particle filter). Nodes run without a namespace, so these are the names on the car.

| Topic | Content | Used by |
|---|---|---|
| `/drive` | Output of `arcus_master` (δ_cmd, v_cmd actually sent) | all |
| `/sysid/drive` | Commander setpoint, before the master | arbitration check |
| `/deadman_active` | Dead-man switch state | segmentation (discard released segments) |
| `/sensors/core` | VESC: ERPM, voltage, motor current, duty cycle | T07, T09, T10, T11 |
| `/sensors/servo_position_command` | Raw servo command | T05, T06, T08 |
| `/imu/raw` | IMU of the VESC (`sensor_msgs/Imu`, frame `ego_racecar/imu`): gyro (r), accelerometer (a_x, a_y). The EKF's `imu0` | T08, T12, T13a, T13b, T14 |
| `/scan` | LiDAR | offline localization |
| `/pf/pose/odom` | Particle filter pose (`map` → `ego_racecar/base_link`, with its own stamps) — source of v_y | T05–T14 |
| `/odometry/filtered` | EKF output (filtered v_x, r), expressed at `base_link` (rear axle). Its v_y is **not** used (see T00 step 7) | T09, T13a (v_x) |
| `/odom` | Raw VESC odometry from `vesc_to_odom` (EKF input). Its yaw rate is computed from the servo command (`use_servo_cmd_to_calc_angular_velocity: true`), not measured, and its v_y is always 0 | T07, comparison |
| `/tf`, `/tf_static` | Frames | all |
| `/sysid/marker` | Segment start/end markers published by the commander | automated processing |

In Arcus, `arcus_sysid` records this list automatically for commander runs, and `ros2 run arcus_sysid sysid_record --test <ID>` records it for anything else (T13a laps, manual driving). Both use the naming of §1.4 and write a `sysid_run.yaml` describing the run next to the bag data, so the problem with the current recordings is not repeated.

**Reference point.** `base_link` is on the **rear axle**. In the TF tree the frame is named **`ego_racecar/base_link`**; this document writes `base_link` for short when it means the point, and the full name wherever a frame is looked up or stamped. Every velocity read from `/odometry/filtered`, `/pf/pose/odom` or the TF tree is therefore the velocity of the rear axle center. The model state is at the CG: v_x is the same at both points, but

  **v_y,CG = v_y,base_link + l_r · r**

Convert exactly once, in the processing script that needs CG quantities, and write in each report which point a v_y refers to. Exception: ForzaETH's code already applies this conversion itself (see T13a), so it must receive the raw `base_link` value.

### 1.4 Naming and session log

- Recording names: `YYYYMMDD_<surface>_<testID>_<variant>_<run#>` — e.g. `20261210_polished-concrete_T13b_d+0.20_03`.
- **Session log** (one per day, in `sysid/sessions/YYYYMMDD.md`):
  - surface and location, ambient temperature;
  - tires (model, wear, cleaned yes/no);
  - mass on the day, configuration (sensors, battery);
  - battery voltage at the start and end of each test;
  - VESC firmware and configuration file used (git hash);
  - anomalies (wheel spin, impacts, unexpected sliding).

### 1.5 Deliverables per test

Each test produces:
1. the raw recordings (never modified);
2. a versioned processing script (`sysid/scripts/…`);
3. a short report (`sysid/reports/<testID>_<date>.md`): values, uncertainties, plots, acceptance criterion met or not;
4. an update of the parameter file with the **provenance** of each value (see the architecture document, §3).

### 1.6 Safety

- Clear area of at least 8 × 8 m for T13b, with protection. For T13a, the usual track with its barriers.
- Nobody in the path; the operator holds the dead-man switch.
- Increase speed **in steps**; never start a test at the top step.
- Stop as soon as unexpected behavior appears (oscillation, vibration, loss of localization).

---

## T00 — Preparation and checks

**Objective**: make sure the data from the following tests is usable.

**Procedure**
1. Check the mechanics: steering play (move the wheel by hand, note the play in degrees), wheel nuts, tire condition, no rubbing.
2. **Lock the suspension** if possible for T02–T04 (zip ties), release it afterwards. Note the configuration.
3. Gyro bias: car stationary for 60 s, record `/imu/raw`. Bias = mean of r; noise = standard deviation. From the same recording, note the accelerometer bias on a_x and a_y, and measure the IMU position (d_x, d_y) relative to `base_link` to ±5 mm; check it against the static TF (`ego_racecar/base_link` → `ego_racecar/imu`, from `arcus_bringup/launch/ego_racecar.xacro`, which currently says x = 0.15 m, y = 0). The IMU is the one inside the VESC, so measure to the VESC's IMU chip. Both are only needed if `estimate_vy.py` has to fall back to its IMU method.
4. Synchronization: give the car one sharp shake at the start of each recording (a common IMU / VESC / pose spike) to check alignment offline.
5. Check localization: drive a slow lap of the area, check that the pose does not jump.
6. Check the commander: play a profile with the wheels off the ground and compare sent and received commands (`/sysid/drive`, `/drive`, `/sensors/core`, `/sensors/servo_position_command`).

   **Run** — profile `T00_commander_check` (steering left/right/center, speed 1 then 2 m/s, a short steering chirp; 12 s), car on a stand:
   ```bash
   ros2 run arcus_sysid sysid_profile T00_commander_check
   ros2 launch arcus_sysid commander.launch.py profile:=T00_commander_check surface:=stand variant:=wheels-up
   ```
7. **v_y check (required by T13a)**. v_y is computed offline by `estimate_vy.py` (Appendix B), using ForzaETH's method: differentiate the particle filter pose (`map` → `ego_racecar/base_link`) and rotate it into the car frame. Because `base_link` is on the rear axle, the result is directly v_y,base_link. Then drive:
   - a straight line at 2 m/s: v_y,base_link must average ≈ 0;
   - constant-steering circles at 1 m/s (δ = ±0.2): the rear axle barely slips at this speed, so v_y,base_link must also average ≈ 0 (this is why the rear axle is a convenient reference: any non-zero mean is estimator bias, not physics);
   - the same circles at 3–4 m/s: v_y,base_link must become clearly non-zero, **pointing to the outside of the turn** (the rear slides out to create its slip angle), with the same magnitude left and right.

   ⚠️ Do not use the EKF's v_y. Our EKF (`arcus_bringup/config/ekf.yaml`) fuses `/odom` from `vesc_to_odom`, which hard-codes v_y = 0 (`vesc_to_odom.cpp`, as in ForzaETH's), so its v_y is pinned near zero. ForzaETH also ignores it and overwrites it with the pose derivative.

   If the noise criterion below fails (particle filter too jittery), switch `estimate_vy.py` to its IMU method and repeat the check.

**Acceptance criteria**
- Stable gyro bias (variation < 0.005 rad/s over 60 s).
- Apparent time offset between IMU and VESC on the sync spike < 10 ms.
- Steering play recorded (if above ~2°, fix it before T05).
- v_y,base_link: |mean| < 0.02 m/s on the straight line and on the 1 m/s circles; at 3–4 m/s, sign toward the outside of the turn and left/right magnitudes within ±20 %; noise standard deviation < 0.05 m/s after a 5 Hz low-pass filter. Record the `estimate_vy.py` method used (pose derivative or IMU fallback) in the session log.

---

## T01 — Geometry

**Parameters**: L (wheelbase), front/rear track width, wheel radius r_wheel, mechanical δ_max.

**Procedure**
1. **L**: distance between front and rear hub centers, on both sides; average. Repeat 3 times.
2. **Track width**: distance between tread centers, front and rear.
3. **r_wheel**: diameter with the caliper, car on the ground (loaded tire) and car lifted. Use the loaded radius.
4. **Mechanical δ_max**: steer to the stop, measure the inner wheel angle with the protractor (rough; the effective value comes from T06).

**Criteria**: spread of L < 2 mm.

---

## T02 — Mass and weight distribution

**Parameters**: m, l_f, l_r.

**Procedure**
1. Car **in race configuration** (battery, LiDAR, body shell).
2. Total mass on one scale: 3 measurements.
3. One scale under both front wheels (on a small board), spacers of the same height under the rear: F_front. Then the reverse: F_rear.
4. Check F_front + F_rear ≈ m·g (difference < 1 %).

**Processing**
- l_f = L · F_rear / (F_front + F_rear)
- l_r = L − l_f

**Criteria**: sum/mass difference < 1 %. Redo T02 after every configuration change (new battery, added sensor).

---

## T03 — Center of gravity height

**Parameter**: h (above the ground).

**Procedure (tilt method)**
1. Suspension locked (otherwise the measurement is wrong).
2. Rear on the scale, rear wheels chocked so they don't roll.
3. Lift the front by a known height H (spacers), measure the new rear load F_rear'.
4. Use 3 heights (e.g. 5, 8, 11 cm).

**Processing**
- θ = asin(H / L)
- ΔF_r = F_rear' − F_rear
- **h = r_wheel + (L · ΔF_r) / (m · g · tan θ)**
- Average over the 3 heights.

**Criteria**: spread < 10 %. If the measurement is too noisy (scale not precise enough), keep an estimate (height of the middle of the battery) and mark it as such in the provenance.

**Priority**: low. T13a ignores load transfer, so h is not needed for the tires. It is only used if the MPC or the simulator models load transfer (T14 onward).

---

## T04 — Yaw inertia (bifilar pendulum)

**Parameter**: I_z.

**Procedure**
1. Hang the car **level** from two parallel vertical strings of length ℓ (1.5–2 m), attached symmetrically on either side of the center of gravity (l_f/l_r from T02), a distance D apart.
2. Check that the car is horizontal and the strings are vertical.
3. Give a small yaw rotation (< 10°) **without lateral swinging**.
4. Time 20 periods; repeat 5 times. (Or film and count frames.)
5. **Validation**: redo with an object of known inertia (homogeneous rectangular bar or plate of similar mass) to check the setup.

**Processing**
- T = duration / 20
- **I_z = m · g · D² · T² / (16 · π² · ℓ)**
- If the hanging fixture adds mass, subtract its inertia (computed the same way, empty).

**Criteria**: spread between runs < 3 %; reference object recovered within ±5 %.

**Further reading**: bifilar pendulum references in Appendix C (Jardin & Mueller; NASA/TM-2012-216017).

---

## T05 — Steering offset

**Parameter**: `steering_angle_to_servo_offset`.

**Procedure**
1. Marked 6 m straight line. Car aligned with the line.
2. Command δ = 0, v = 1 m/s for 5 m (commander, open loop).
3. Measure the lateral deviation at the end (particle filter or floor marks).
4. Adjust the offset, repeat. Drive the line **in both directions**.

**Run** — profile `T05_steering_offset` (4 passes of 5 m at 1 m/s, δ = 0; turn the car around during each pause so the line is driven twice in each direction):
```bash
ros2 run arcus_sysid sysid_profile T05_steering_offset
ros2 launch arcus_sysid commander.launch.py profile:=T05_steering_offset surface:=<surface> variant:=offset-<value>
```
Put the offset under test in `variant` (e.g. `variant:=offset-0.545`), so each adjustment gets its own bag.

**Processing**: fit a line to the pose; residual curvature κ → angle offset ≈ atan(L·κ). Correct the offset accordingly (through the current gain).

**Criteria**: lateral deviation < 5 cm over 5 m, in both directions.

---

## T06 — Steering gain and table

**Parameters**: `steering_angle_to_servo_gain`, table δ_actual = f(δ_cmd), effective δ_max.

**Procedure**
1. Commands: 9 values left and 9 right, from ~10 % to 100 % of full lock, plus 0.
2. For each: v = 0.6 m/s (slow enough to avoid sliding), drive **1.75 laps** of the circle (the first quarter lap is discarded).
3. Check the speed is low enough: a_y = v²/R must stay < 0.5 m/s². At full lock (0.36 rad, R ≈ 0.86 m) 0.6 m/s gives 0.42 m/s²; 0.8 m/s would give 0.74 m/s².

**Run** — profile `T06_steering_table` (±0.04 to ±0.36 rad in 0.04 rad steps, 0.6 m/s, 1.75 laps each, a pause after every circle; about 15 min and 514 m):
```bash
ros2 run arcus_sysid sysid_profile T06_steering_table
ros2 launch arcus_sysid commander.launch.py profile:=T06_steering_table surface:=<surface>
```
Small angles need a lot of room (0.04 rad is a 16 m diameter circle): remove from the profile the values the area cannot fit. Lap durations use the profile's `vehicle.wheelbase`; update it after T01.

**Processing**
1. Keep the settled part (skip the first quarter lap).
2. **Circle fit** on the positions (Kåsa method, then geometric refinement) → R and residual.
3. The particle filter gives the `base_link` position. Convert R to the **center of the rear axle**.
4. δ_actual = atan(L / R_rear).
5. Plot δ_actual against δ_cmd, left and right separately.
6. Fit a single gain **and** a table (piecewise linear interpolation). Keep the table if it differs from the single gain by more than 0.01 rad.

**Criteria**
- RMS residual of the circle fit < 2 cm.
- After correction, error δ_actual − δ_cmd < 0.01 rad over the whole range.

**Deliverable**: `steering_table` (cmd → δ) and its inverse (δ → cmd), used by the VESC interface.

**Further reading**: kinematic bicycle model (Kong et al.; Algorithms for Automated Driving) and circle fitting (Chernov & Lesort) in Appendix C.

---

## T07 — Speed gain

**Parameters**: `speed_to_erpm_gain`, `speed_to_erpm_offset`.

**Procedure**
1. Straight line with at least 10 m of usable length (+ acceleration and braking zones).
2. Setpoint steps: 1, 2, 3, 4, 5, 6 m/s (space permitting). 3 passes per step.
3. Measure the actual speed: slope of the particle filter position over the usable zone (or time between two marks).

**Run** — profile `T07_speed_gain` (1 to 6 m/s, 3 passes of 10 m each, accelerating at 2 m/s² and braking at 3 m/s²; reposition the car during each pause):
```bash
ros2 run arcus_sysid sysid_profile T07_speed_gain --max-speed 6.0
ros2 launch arcus_sysid commander.launch.py profile:=T07_speed_gain max_speed:=6.0 surface:=<surface>
```
`max_speed:=6.0` is required: the default limit is 3 m/s. 6 m/s needs about 25 m of straight (9 + 10 + 6 m); remove the speeds that do not fit.

**Processing**: linear regression of measured ERPM against actual speed → gain and offset. Check consistency with r_wheel and the gear ratio.

**Criteria**: residual error < 2 % over the whole range. Non-linearity at high speed indicates wheel spin or a drivetrain problem.

---

## T08 — Servo dynamics

**Parameters**: τ_δ (time constant), δ̇_max (max steering rate).

**Method A (while driving, recommended)**
1. Constant v = 1–1.5 m/s.
2. Steering steps: 0 → ±0.05, 0 → ±0.15, 0 → ±0.30 rad, and direct reversals −0.3 → +0.3. Hold each for 1 s.
3. 5 repetitions of each.

**Run** — profile `T08_servo_steps` (steps of ±0.05, ±0.15, ±0.30 rad held 1 s, 5 repetitions each, then 5 reversals −0.3 → +0.3, at 1.2 m/s; a pause after each block to reposition, about 25 m per block):
```bash
ros2 run arcus_sysid sysid_profile T08_servo_steps
ros2 launch arcus_sysid commander.launch.py profile:=T08_servo_steps surface:=<surface>
```

**Processing A**
- At low speed without sliding, δ(t) ≈ atan(L · r(t) / v(t)) → reconstruct the angle from the gyro.
- Fit the model δ̇ = clip((δ_cmd − δ)/τ_δ, ±δ̇_max) **with a pure delay** τ_d (from T12 if available, otherwise free) by least squares over all responses.
- Small steps give τ_δ; large ones give δ̇_max (the servo saturates in rate).

**Method B (on the bench, as a complement)**: car lifted, film the wheel at 240 fps with a protractor in the background, same steps. Note: without load, the servo is faster than when driving.

**Criteria**: R² > 0.95 overall; parameters consistent across amplitudes.

---

## T09 — VESC speed loop

**Parameter**: τ_v (and check of the effective a_max in speed mode).

**Procedure**
1. Straight line. Profiles: 1 → 3, 3 → 5, 5 → 2, 2 → 4 m/s; 1.5 s steps.
2. Battery fully charged **and** half charged (2 series).

**Run** — profile `T09_speed_loop` (two passes, 1 → 3 → 5 and 5 → 2 → 4 m/s with 1.5 s steps, about 18 m and 22 m; reposition during the pause):
```bash
ros2 run arcus_sysid sysid_profile T09_speed_loop --max-speed 5.0
ros2 launch arcus_sysid commander.launch.py profile:=T09_speed_loop max_speed:=5.0 surface:=<surface> variant:=full-battery
```
`max_speed:=5.0` is required. Run it a second time with `variant:=half-battery`.

**Processing**
- Actual speed: ERPM / gain (T07), cross-checked with the particle filter.
- Fit v̇ = clip((v_cmd − v)/τ_v, a_min, a_max) with delay.
- Compare the two battery levels.

**Criteria**: R² > 0.95. If τ_v or a_max change by more than 15 % with the battery, add voltage as a model input, or set a minimum voltage threshold for racing.

---

## T10 — Maximum acceleration and braking

**Parameters**: a_max(v), a_min(v) — the longitudinal envelope for the speed profile.

**Procedure**
1. Standing start, max speed setpoint (or max current) in a straight line; 5 runs.
2. At steady 2, 4, 6 m/s: max braking (setpoint 0 or max braking current); 3 runs per speed.
3. Watch for wheel spin (compare ERPM and particle filter).

**Processing**: acceleration = filtered derivative (zero-phase filter) of the particle filter speed; envelope a_max(v) and a_min(v).

**Criteria**: envelopes repeatable within ±10 %. Note the speed above which acceleration is limited by the motor rather than by grip.

---

## T11 — Coast-down (optional)

**Parameters**: c₀ (rolling), c₁, c₂ (drag).

**Procedure**: accelerate to 6 m/s, then switch to **current mode at 0 A** (not speed mode: the VESC would brake). Let the car slow down to a stop. 5 runs, in both directions.

**Processing**: fit a(v) = −c₀ − c₁·v − c₂·v².

**Criteria**: consistency between the two directions (floor slope).

---

## T12 — Total delay

**Parameter**: τ_delay (command → response measured by localization and the IMU).

**Procedure**
1. Constant v = 2 m/s.
2. **Steering chirp**: sine of amplitude 0.1 rad, frequency 0.5 → 4 Hz over 15 s. 3 repetitions.
3. Speed steps (reuse the T09 recordings).
4. Separately measure the **localization delay**: scan timestamp vs published pose timestamp, on a normal recording.

**Run** — profile `T12_steering_chirp` (chirp 0.1 rad, 0.5 → 4 Hz over 15 s at 2 m/s, 3 repetitions of about 35 m; reposition during the pauses):
```bash
ros2 run arcus_sysid sysid_profile T12_steering_chirp
ros2 launch arcus_sysid commander.launch.py profile:=T12_steering_chirp surface:=<surface>
```

**Processing**
- Cross-correlation between δ_cmd(t) and δ reconstructed from r(t) → actuator + sensor delay.
- Full loop delay = actuator delay + localization latency + controller compute time (measured separately for each controller).

**Criteria**: delays stable within ±5 ms between repetitions.

**Deliverable**: τ_delay_actuation and τ_delay_localization kept separate (the controllers do not all have the same compute latency). τ_delay_actuation also sets the steering shift used by T13a (ForzaETH hard-codes 5 samples, i.e. 100 ms at 50 Hz).

---

## T13a — On-track tire identification (ForzaETH method)

**Parameters**: Magic Formula coefficients B, C, D, E for the front and rear axles; the **MAP table** δ(a_lat, v) generated from the fitted model.

**Method** (Dikici et al., see Appendix C): a nominal dynamic single-track model, lateral only (states v_y, r; inputs v_x, δ), is corrected by a small neural network trained on the one-step prediction error of normal driving data. The corrected model is then driven virtually through a slow steering ramp at constant speed (0 → 0.4 rad over 10 s). That gives steady-state data, from which the axle forces are computed and a Pacejka curve is fitted per axle. The fitted tires replace the nominal ones and the loop repeats (6 iterations by default). m, I_z, l_f, l_r and L are **fixed inputs**, not identified. Load transfer and longitudinal dynamics are ignored.

### Prerequisites
- **T00 step 7 passed**: v_y from `estimate_vy.py` meets the bias, sign and noise criteria.
- **T01, T02, T04**: L, m, l_f, l_r, I_z. Errors in these go straight into the tire coefficients.
- **T05, T06**: the method uses the *commanded* steering angle, so the commanded angle must equal the real one.
- **T12**: τ_delay_act sets the steering shift (see Processing, step 4).

### Procedure
1. Usual track with its barriers. Tires cleaned, 2 warm-up laps.
2. Drive laps with **Pure Pursuit** and the current speed profile, through `arcus_master` as in a race (no commander needed). Record with `ros2 run arcus_sysid sysid_record --test T13a --surface <surface> --variant <80pct|100pct>`.
3. **Run 1**: speed profile at 80 %, at least 30 s of driving above 1 m/s (≈ 3 laps). **Run 2**: 100 %.
4. **Iterate**: fit → generate the MAP table → drive with MAP (or Pure Pursuit with a raised `a_lat_max`) at a higher speed → fit again. The method only knows the slip angles it has seen, so each iteration widens the valid range. Stop when the largest slip angle reached stops increasing, or at the safe speed limit.
5. Repeat the final run **3 times** for repeatability.

Lap data contains transients; that is expected. The steady-state assumption is only applied to the virtual data generated by the corrected model.

### Processing (`forzaeth_adapter.py`, offline)
1. `bag_to_parquet` → `estimate_vy.py` → resample to **50 Hz** (their fixed time step, 0.02 s): v_x (EKF), v_y,base_link (`estimate_vy.py`), r (gyro, bias removed), δ = `steering_angle` of `/drive` (output of `arcus_master`, i.e. what the servo actually received). Their code then applies its own zero-phase low-pass filter (Butterworth, order 3, cutoff ≈ 2.5 Hz) to all four signals.
2. **v_y is passed as the raw `base_link` (rear axle) value.** ForzaETH's training code adds l_r · r to v_y whenever `racecar_version` is not `"SIM"`, because their state estimate is also at the rear axle. That is exactly our conversion (§1.3). Run it with a non-`"SIM"` version name and **do not convert in the adapter**, or the correction is applied twice.
3. Keep samples with v_x > 1 m/s; write a CSV with the header `v_x,v_y,omega,delta`.
4. **Steering shift**: their code shifts δ by a hard-coded 5 samples (100 ms). Replace it with round(τ_delay_act / 0.02) from T12.
5. Run their training (vendored copy of `src/helpers` from ForzaETH/On-Track-SysID, MIT license, with the ROS 1 / `rospkg` path lookups removed) with their defaults from `params/nn_params.yaml`: `num_of_iterations: 6`, `num_of_epochs: 100`, `lr: 0.0005`.
6. Convert their output (`C_Pf`, `C_Pr`, four numbers each) into our parameter file, after the checks below.
7. **Slip angle coverage**, from the measured data. With the reference at the rear axle, the slip angles need no CG conversion:
   - α_r = −atan(v_y,base_link / v_x)
   - α_f = δ − atan((v_y,base_link + L · r) / v_x)

   Report the 95th percentile of |α_f| and |α_r|: this is the **valid range** of the fit. The paper only found its fits reliable up to about 0.15 rad (front) and 0.13 rad (rear).
8. Generate the MAP table from the fitted model (architecture, §6.1). Mark the cells whose slip angles fall outside the valid range as extrapolated.

### Before the first use
- **Coefficient order**: check in their `pacejka_formula.py` and `solve_pacejka.py` that each four-number vector is [B, C, D, E].
- **Normalization of D**: our convention is F_y = F_z · D · sin(C · atan(B·α − E·(B·α − atan(B·α)))), with D ≈ μ. Their shipped values (D ≈ 0.38) are far from their reference values (D ≈ 0.69), which suggests a different normalization. Find it and convert.
- **Data duration**: their README says 50 s, `nn_params.yaml` says 30 s. The code uses the YAML.
- **Simulation recovery test**: once the simulator uses the shared Pacejka model (architecture, §11), run the whole T13a chain on simulated laps with known tires. B, C and D must come back within ±10 % inside the covered slip range.

### Criteria
- Simulation recovery test passed (once, before the first real run).
- 3 final runs consistent: D within ±5 %, B and C within ±15 %. E is too weakly constrained to be a criterion.
- Valid slip range reported in the parameter file next to the coefficients.
- **T13b agrees** (see below).

### Pitfalls
- **v_y pinned near zero** (EKF v_y used by mistake instead of `estimate_vy.py`): the rear axle appears never to slip, and the fit returns an absurdly stiff rear tire (very large B_r). T00 step 7 exists to catch this.
- **v_y lagging v_x and r**: a trailing average (ForzaETH's on-board version lags by ≈ 50 ms) shifts v_y relative to the other signals. `estimate_vy.py` uses a centered difference, which has no lag.
- **v_y converted twice** (adapter and their code): the rear slip angles are shifted by l_r · r / v_x, and the understeer balance is wrong.
- **Commanded ≠ real steering**: bad T06 calibration, or the servo saturating in rate (δ̇_max, T08) during fast direction changes.
- **Peak not reached**: laps rarely drive the tires to their limit, so D (≈ μ) is poorly determined. T13b measures it directly.
- **No left/right information**: their code mirrors the data (v_y, r, δ → −v_y, −r, −δ) to double it, so it cannot see an asymmetry. T13b checks symmetry.

---

## T13b — Reduced steady-state circles (validation)

**Parameters**: μ (D at the peak), understeer gradient, **measured MAP table**; validation of T13a.

### Procedure
1. Area of at least 8 × 8 m, with protection.
2. **Constant steering, increasing speed**:
   - δ ∈ {±0.15; ±0.25} rad,
   - speed steps of 0.5 m/s, each **held ≥ 3 s** (≥ 1 lap if possible),
   - from 1 m/s up to loss of grip (or the speed the space allows).
3. Commands from the `sysid_commander` (open loop), which publishes step markers.
4. Tires cleaned, 2 warm-up laps before the series.

### Processing
For each step, over the settled part (after 1 s):
1. Means of r (IMU, bias removed), v_x and v_y,base_link (from `estimate_vy.py`).
2. Convert to the CG: v_y,CG = v_y,base_link + l_r · r. Then a_y = v_x · r and β = atan(v_y,CG / v_x).
3. Lateral force per axle (steady-state equilibrium):
   - F_yf = m · a_y · l_r / (L · cos δ)
   - F_yr = m · a_y · l_f / L
4. Loads: F_zf = m · g · l_r / L, F_zr = m · g · l_f / L (correct for longitudinal transfer if a_x ≠ 0, normally ≈ 0).
5. Slip angles, directly from the rear-axle velocity (equivalent to the CG formulas):
   - α_r = −atan(v_y,base_link / v_x)
   - α_f = δ − atan((v_y,base_link + L · r) / v_x)
6. Plot F_y/F_z against α for each axle, **on top of the T13a curves**.
7. Max a_y per series → effective μ.
8. **Measured MAP table**: interpolate δ as a function of (a_lat, v) on a regular grid.
9. Understeer gradient: slope of δ − L/R against a_y in the linear region.

### Criteria
- Inside the T13a valid slip range, the T13b points lie within ±10 % of the T13a curves.
- Measured MAP table and the T13a table differ by less than 0.02 rad over the region both cover.
- μ from T13b vs D from T13a: if they differ by more than 10 %, the T13a runs did not reach the peak. Use the T13b value for D (front and rear scaled by the same factor) and note it in the provenance.
- Left/right symmetry within ±10 % (otherwise: revisit geometry setup or steering offset).

### Pitfalls
- v_y is noisy (it is a pose derivative): average over long steps, and discard steps where localization jumped.
- If the car does not hold a stable circle (growing drift), the step is not in steady state: discard it.
- At very low speed, α is small and dominated by noise: use it mainly for the slope.

**Further reading**: Dikici et al. and their code (the T13a method), the MAP paper (which describes the T13b steady-state identification), and tire models (Pacejka's book, MathWorks Magic Formula page), in Appendix C.

---

## T14 — Dynamic maneuvers and multi-step fit

**Parameters**: refined Pacejka (B, C, D, E front/rear), verification of I_z, τ_δ and τ_v under load.

### Procedure (maneuvers, all from the commander)
1. **Steering steps at constant speed**: v ∈ {3, 4, 5, 6} m/s; δ from 0 → ±0.1, ±0.2; hold 1 s.
2. **Sinusoidal slalom**: v ∈ {3, 5} m/s; amplitude 0.15 rad; 1 Hz and 2 Hz; 8 s.
3. **Steering chirp**: v = 4 m/s; 0.15 rad; 0.5 → 5 Hz; 15 s.
4. **Braking in a turn**: entry at 5 m/s with δ = 0.15, braking mid-turn (excites longitudinal/lateral coupling).
5. **Track laps** with a safe controller (Pure Pursuit or kinematic MAP), at 60, 80 and 100 % of the speed profile.

### Processing (multi-step prediction error)
1. Split all recordings into segments of **0.5 s and 1.0 s** (controller horizons), with 50 % overlap.
2. Initial state of each segment: pose, v_x, v_y (converted from `base_link` to the CG, §1.3), r, δ (reconstructed), v (VESC).
3. Simulate the **reference model** (shared library, JAX backend) with the recorded commands.
4. Cost: weighted sum of errors (x, y, ψ, v_x, r) over the segment, normalized by the standard deviation of each quantity.
5. Free parameters: B, C, D, E front/rear; optionally I_z, τ_δ, τ_v (with a regularization term toward the values from T04/T08/T09).
6. Initialization: results from T13a (with D corrected by T13b if needed). Optimizer: `scipy.optimize.least_squares` or Adam/L-BFGS with JAX gradients.
7. **Split** training (70 %) and validation (30 %, by whole maneuver, not by segment).

### Criteria (initial targets, to revisit after the first campaign)
| Horizon | Position | Heading ψ | Yaw rate r | v_x |
|---|---|---|---|---|
| 0.5 s | RMS < 5 cm | < 2° | < 0.3 rad/s | < 0.15 m/s |
| 1.0 s | RMS < 15 cm | < 4° | < 0.4 rad/s | < 0.25 m/s |

- The dynamic model must **beat the kinematic model** on validation above 4 m/s. Otherwise, revisit the tire identification.
- Fitted I_z (if freed) within ±10 % of T04; otherwise, suspect another parameter.

**Further reading**: dynamic bicycle model (Kong et al.; CommonRoad documentation), system identification (Brunton's lectures) and ForzaETH's on-track identification in Appendix C.

---

## T15 — Cross-validation

**Objective**: accept the parameter set before release.

**Procedure**
1. **New session**, another day (same surface): replay a subset of T14 (steps, slalom, 3 laps).
2. Evaluate the prediction error with **frozen** parameters.
3. Replay the same maneuvers in the **simulator** with the same commands: compare real and simulated trajectories.
4. Run all three controllers in dynamic form at reduced speed (70 %): no abnormal behavior.

**Criteria**: errors ≤ 1.3 × those obtained in T14. Otherwise, overfitting: broaden the T14 data.

**Deliverable**: parameter file marked `validated: true` with the hash of the validation report (see architecture, §3).

---

## T16 — Quick procedure at competition (new surface)

**Objective**: re-identify grip in under 15 minutes of track time, on an unknown surface.

**Assumption**: geometry, mass, inertia, actuators and delay do not change; only the tires and μ change.

**Procedure**
1. Check T05 (2 straight-line passes).
2. **T13a on the new surface**: laps with Pure Pursuit at 80 %, then 100 % of a conservative speed profile, at least 30 s each (≈ 3 min). Fit after each run; the training itself takes seconds.
3. If the T13a valid slip range is small (the car never got near the limit), add a **mini-T13b**: δ = ±0.20, 1 m/s steps up to loss of grip (≈ 3 min), to fix D.
4. Fallback if the adapter fails: fit only D front/rear (and a common factor on B) on the mini-T13b data, starting from the reference values.
5. Regenerate the MAP table and speed profile; reload the controllers.
6. On a new track, start with a uniform μ; per-sector values (T17) do not transfer. Run T17 stage A during practice if time allows.

**To prepare before the competition**: a single script that chains processing → fitting → file generation → report in one command, tested on at least two known surfaces.

**Criterion**: the full procedure, from the first recording to reloaded controllers, fits within 30 minutes.

**Further reading**: Dikici et al., "Learning-Based On-Track System Identification for Scaled Autonomous Racing in Under a Minute", and its code (ForzaETH/On-Track-SysID), in Appendix C.

---

## T17 — Per-sector grip (friction along the track)

**Parameter**: μ(s), one value per track sector, written into the `mu` column of the raceline CSV (architecture, §5.2).

**Objective**: grip is rarely uniform around a track (dust, painted lines, floor joints, mats, cleaner racing line). A single μ is either too optimistic in the worst sector or too conservative everywhere else.

**What other teams do**:
- **ForzaETH** cut the raceline into sectors and tune a speed scale per sector by hand during practice (`sector_tuner` package of their race stack). They do not identify μ.
- **TUM** (full-scale) plan with a friction map in their trajectory optimizer (`frictionmap` module of `global_racetrajectory_optimization`).
- We found no RoboRacer team publishing a per-sector μ *identification*. Stage A below is the common practice; stages B and C are our additions.

**Speed scale and μ are the same knob**: corner speed is v = √(μ·g/κ), so scaling a sector's speed by k is equivalent to **μ = k² · μ₀**. A scale of 0.9 means μ ≈ 0.81 · μ₀.

**Prerequisites**:
- μ₀ and the tire curves from T13a / T13b; a validated parameter set (T15) for stage C.
- The speed profile generator reads `mu` **per point**, including in its backward (braking) pass, so a slippery sector also moves the braking point before it.
- `estimate_vy.py` (slip detection).

### Procedure
1. **Define sectors**: cut the raceline by s into 6–12 sectors, with boundaries on straights rather than mid-corner. Note visible surface changes (tape, joints, dust) and put boundaries there. Store them in `sectors.yaml` next to the map (name, s_start, s_end).
2. **Stage A — manual scaling (always)**: start with every sector at μ₀ and a global limit of 80 %. During practice, raise one sector at a time by 0.05 in speed scale, at least 3 laps per change, until the car slides in that sector (operator observation or a slip flag, below); then back off by 0.05. The tool writes μ = k² · μ₀ into the `mu` column and regenerates the speed profile. Every change goes in the session log.
3. **Stage B — grip used per sector (automatic)**: after every session, run `sector_grip.py analyze` on all recorded laps, whatever the controller. It suggests a value per sector (Processing, below); the operator accepts or rejects it.
4. **Stage C — model-based fit (optional)**: once the parameter set is validated (T15), fit one grip factor per sector on race laps (Processing, below).
5. **Each new session** (and at competitions after T16): sector values are not transferable to another track. On the same track, check them with 3 laps at the start of the session, since dust and cleaning change the surface during a day.

### Processing
**Stage B** (`sector_grip.py analyze`):
1. Per sample: s (pose projected onto the raceline), a_x, a_y (IMU, bias removed; or a_y = v_x · r), combined acceleration a = √(a_x² + a_y²).
2. **Slip flags**:
   - rear slip angle α_r = −atan(v_y,base_link / v_x) beyond the T13a valid range;
   - yaw rate error |r − r_model| > 0.3 rad/s, with r_model from the shared model run on the recorded commands;
   - wheel spin: VESC speed − particle filter speed > 0.3 m/s.
3. Per sector:
   - **lower bound** μ_low = 95th percentile of a/g over samples without slip flags (the grip certainly available);
   - **upper bound** μ_high = median of a/g at the onset of slip events, if there are any.
4. **Suggestion**: with slip events, μ = 0.95 · μ_high; without, μ = max(μ_current, μ_low), flagged "limit not reached" (there is no evidence to go higher). Never more than 10 % above the T13b μ without operator confirmation.

**Stage C** (`sector_grip.py fit`, using `multistep_fit.py`):
- Multiply D (front and rear) by a factor λ_k in sector k; freeze everything else; minimize the multi-step prediction error of T14 over race laps, with a regularization term pulling λ_k toward 1.
- Only fit sectors where the tires are used above about 60 % of μ₀ · g. Below that the tires work in their linear region, where the force depends on the cornering stiffness, not on μ: λ_k is unobservable there and stays at 1.

### Criteria
- Sector values from two sessions agree within ±10 %. Otherwise the surface is changing (dust): keep the lower value.
- With per-sector μ, the lap time is no worse than with uniform μ, with no more slip events.
- Every sector value carries its provenance: method (manual / grip used / fit), date, sessions used (architecture, §3).

### Pitfalls
- **μ is only visible near the limit**: a sector driven gently says nothing about its grip. Stage B can only confirm a lower bound there.
- **Braking zones**: a sector that starts with hard braking mostly tests longitudinal grip. Use the combined acceleration, not a_y alone.
- **Sector boundary inside a corner**: the braking point then depends on the previous sector's μ. Move the boundary to the straight.
- **Surface drift during the day**: dust builds up or gets cleaned off by the cars. Compare with the 3 check laps of step 5 before trusting old values.

**Further reading**: ForzaETH `sector_tuner`, TUM friction maps, and Rosolia & Borrelli's Learning MPC (learning from previous laps), in Appendix C.

---

## Appendix A — Parameter reference

### A.1 Summary

| Parameter | Symbol | Unit | Typical 1/10 value | Test | Used by |
|---|---|---|---|---|---|
| Wheelbase | L | m | 0.32–0.34 | T01 | all |
| Track width | — | m | 0.24–0.30 | T01 | load transfer (optional), collision footprint |
| Wheel radius | r_wheel | m | 0.045–0.055 | T01 | T03, T07 |
| Mass | m | kg | 3–4.5 | T02 | dynamic |
| CG to front / rear axle | l_f, l_r | m | ≈ L/2 each | T02 | dynamic, KS (β) |
| CG height | h | m | 0.05–0.08 | T03 | load transfer (not used by T13a) |
| Yaw inertia | I_z | kg·m² | 0.04–0.08 | T04, T14 | dynamic |
| Steering offset | — | servo units | — | T05 | VESC interface |
| Steering gain / table | — | servo units/rad | — | T06 | VESC interface |
| Effective max steering | δ_max | rad | 0.34–0.42 | T06 | all |
| ERPM gain / offset | — | ERPM/(m/s) | several thousand | T07 | VESC interface |
| Servo time constant | τ_δ | s | 0.02–0.06 | T08 | MPC, MPPI, sim |
| Max steering rate | δ̇_max | rad/s | 2–6 | T08 | MPC, MPPI, sim |
| Speed loop time constant | τ_v | s | 0.05–0.15 | T09 | MPC, MPPI, sim |
| Longitudinal envelope | a_max(v), a_min(v) | m/s² | ±5–9 | T10 | speed profile, MPC, MPPI |
| Rolling / drag resistance | c₀, c₁, c₂ | m/s², 1/s, 1/m | small | T11 | sim (optional) |
| Delays | τ_delay_act, τ_delay_loc | s | 0.02–0.05 each | T12 | all, T13a steering shift |
| Friction coefficient | μ | — | 0.6–1.2 (surface-dependent) | T13b (D from T13a) | speed profile, MPPI |
| Linear cornering stiffness | C_α | 1/rad (normalized) | — | B·C·D from T13a | linear tire model, sim |
| Tire coefficients front / rear | B, C, D, E | —, —, —, — | B 5–15, C 1.1–1.8, D ≈ μ, E ≤ 1 | T13a, T14 | dynamic |
| Per-sector friction | μ(s) | — | μ₀ ± 20 % | T17 | speed profile, MPC, MPPI |
| Valid slip range front / rear | α_f,max, α_r,max | rad | 0.10–0.20 | T13a | MAP table (extrapolation flag) |
| Understeer gradient | K_us | rad/(m/s²) | small, positive | T13b | diagnostics, MAP sanity check |
| MAP table | δ(a_lat, v) | rad | — | T13a (model), T13b (measured) | MAP |

The typical values are orders of magnitude for a 1/10 car to spot gross errors, not targets.

### A.2 Descriptions

**Wheelbase (L)** — Distance between the front and rear axles. It is the single most important geometric parameter: it sets the turning radius for a given steering angle (R = L / tan δ in the kinematic model) and appears in every controller. An error of 5 mm (as between the current 0.325 and 0.330 m values) shifts the curvature by about 1.5 %, which Pure Pursuit turns directly into a lateral offset in long turns.

**Track width** — Lateral distance between the left and right wheels. Not used by the single-track (bicycle) models, which merge both wheels of an axle into one. Useful for the collision footprint and, later, for roll and lateral load transfer if a four-wheel model is ever needed.

**Wheel radius (r_wheel)** — Loaded rolling radius. Links motor speed to car speed (with the gear ratio), so it is a sanity check for the ERPM gain (T07), and it appears in the CG height formula (T03).

**Mass (m)** — Total mass in race configuration. Scales every force-to-acceleration relation in the dynamic model: lateral forces from the tires divided by m give lateral acceleration. Measure it again whenever hardware changes.

**CG position (l_f, l_r)** — Distances from the center of gravity to the front and rear axles (l_f + l_r = L). They decide how the load, and therefore the available grip, is split between the axles, and they set the car's natural balance: more weight at the rear (l_f > l_r) tends toward oversteer, more at the front toward understeer. Also needed for the slip angle β of the kinematic model referenced at the CG.

**CG height (h)** — Height of the center of gravity above the ground. Under braking, acceleration or cornering, load moves between axles in proportion to h. With a low 1/10 car the effect is small, which is why many teams ignore it (the T13a method does too); it matters mostly for hard braking into turns.

**Yaw inertia (I_z)** — Resistance of the car to changes in yaw rate. Together with the tire stiffnesses it sets how quickly the car responds to a steering input (the transient). Too low in the model and the controller expects a faster response than the car gives; too high and it over-corrects.

**Steering offset and gain / table** — Conversion between the steering angle the controller asks for (rad) and the servo command sent by the VESC. The offset makes "zero" go straight; the gain (or a table if the linkage is non-linear or asymmetric) makes "0.2 rad" actually give 0.2 rad. Every controller assumes this conversion is correct, so errors here look like model errors everywhere else.

**Effective max steering (δ_max)** — The largest steering angle the wheels actually reach, measured from driving circles (not the mechanical stop). Bounds the controllers' steering command.

**ERPM gain / offset** — Conversion between commanded speed (m/s) and electrical motor RPM in the VESC. If it is wrong, the car drives at a different speed than the controller believes, which corrupts the speed profile and every speed-dependent model term.

**Servo time constant (τ_δ)** — How fast the steering reaches a new commanded angle, modeled as a first-order lag. MPC and MPPI need it to predict that the wheels do not turn instantly; ignoring it makes predictive controllers oscillate at high gains.

**Max steering rate (δ̇_max)** — The fastest the servo can turn the wheels. For large steering changes, the servo hits this rate limit rather than following the first-order lag. A hard constraint in MPC, a bound on sampled inputs in MPPI.

**Speed loop time constant (τ_v)** — How fast the VESC's internal speed controller reaches a new speed setpoint. Same role as τ_δ, for the longitudinal direction.

**Longitudinal envelope (a_max(v), a_min(v))** — Maximum acceleration and braking as functions of speed. At low speed, acceleration is limited by grip (wheel spin); at high speed, by motor power. Used by the speed profile (how late can we brake, how fast can we exit a turn) and as bounds in MPC and MPPI.

**Rolling and drag resistance (c₀, c₁, c₂)** — Deceleration when coasting: constant rolling resistance, a term proportional to speed, and aerodynamic drag proportional to speed squared. Small on a 1/10 car; only useful for an accurate simulator.

**Delays (τ_delay_act, τ_delay_loc)** — Pure time delays: from a command being sent to the actuator starting to respond, and from a LiDAR scan to the published pose. Delay is invisible to a controller unless modeled, and is one of the main causes of oscillation at high speed. Each controller compensates by predicting the state forward over the total delay plus its own compute time.

**Friction coefficient (μ)** — Ratio of maximum tire force to normal load: the maximum lateral acceleration is roughly μ·g. Depends heavily on the surface and tire condition, which is why the parameter file is per surface. Drives the speed profile (corner speed ≈ √(μ·g / κ)).

**Per-sector friction (μ(s))** — The friction coefficient of each track sector, stored per point in the `mu` column of the raceline. It lets the speed profile go faster where grip is good and slower where it is poor, instead of using the worst case everywhere. Only measurable where the car has driven near its limit; elsewhere it stays at the uniform μ₀.

**Linear cornering stiffness (C_α)** — Slope of tire lateral force against slip angle at small angles, normalized by the vertical load. Fully describes the tire in the linear region (the `f1tenth_gym` default model uses only this). Valid only well below the grip limit.

**Tire coefficients (B, C, D, E)** — Parameters of the Pacejka Magic Formula F_y = F_z·D·sin(C·atan(B·α − E·(B·α − atan(B·α)))). D is the peak force ratio (≈ μ), C shapes the curve (how sharply it peaks), B·C·D is the initial slope (≈ C_α), and E adjusts the curvature near the peak (E = 0 gives the simplified formula). One set for the front axle and one for the rear: the difference between them decides understeer versus oversteer at the limit. T13a identifies all four; E is weakly determined and mostly matters near the peak.

**Valid slip range (α_f,max, α_r,max)** — The largest slip angles actually present in the T13a data (95th percentile). The fitted curves are only trustworthy below them; beyond, they are extrapolation. Stored next to the coefficients so the MAP table generator and the controllers can tell measured from extrapolated behavior.

**Understeer gradient (K_us)** — How much extra steering is needed per unit of lateral acceleration compared with the kinematic value. Positive = understeer (normal for a stable car). A quick diagnostic: it explains why Pure Pursuit drifts wide in fast turns and why MAP compensates.

**MAP table (δ(a_lat, v))** — For each speed, the steering angle that produces a given lateral acceleration in steady state. It is the only model MAP uses on board. It can be generated from the tire model (T13a) or measured directly (T13b); the two must agree.

## Appendix B — Processing scripts to write

All scripts live in `sysid/scripts/`, read the Parquet files produced by `bag_to_parquet.py`, and write their results to `sysid/reports/` plus the parameter file. Each one can run standalone from the command line and also as a library function, so `quick_reid.py` can chain them.

| Script | Tests | One-line summary |
|---|---|---|
| `bag_to_parquet.py` | all | Convert rosbags to synchronized, time-aligned tables |
| `estimate_vy.py` | T00, T13a, T13b, T14, T16 | Offline lateral velocity at `base_link` from the particle filter pose (IMU fallback) |
| `segment_by_marker.py` | T05–T16 | Cut recordings into labeled segments |
| `fit_circle.py` | T05, T06 | Fit circles/lines to trajectories, derive steering angle |
| `fit_first_order.py` | T08, T09 | Fit first-order actuator models with rate limit and delay |
| `xcorr_delay.py` | T12 | Estimate pure delays by cross-correlation |
| `forzaeth_adapter.py` | T13a, T16 | Run ForzaETH's on-track identification on our recordings and import the result |
| `steady_state_tires.py` | T13b | Tire forces and slip angles from circles, μ, measured MAP table |
| `multistep_fit.py` | T14, T15 | Fit model parameters on multi-step prediction error |
| `quick_reid.py` | T16 | Full re-identification pipeline for competitions |
| `sector_grip.py` | T17 | Define sectors, apply manual scaling, suggest and fit per-sector μ |
| `report.py` | all | Generate reports and update the parameter file |

### `bag_to_parquet.py`

- **Purpose**: turn a rosbag2 recording into analysis-ready tables, once, so that no other script deals with ROS messages.
- **Input**: a rosbag2 folder (MCAP or SQLite), the topic list from §1.3.
- **Output**: one Parquet file per topic (`drive.parquet`, `imu.parquet`, `pose.parquet`, `vesc.parquet`, …), plus a `merged.parquet` resampled on a common time base (e.g. 100 Hz), with columns in SI units and in the car frame where relevant.
- **Method**: read messages with `rosbag2_py`, use header timestamps (acquisition time), apply the static and dynamic transforms (reuse `TFStore` from `particle_filter/offline_sensor_calibration.py`), remove the gyro bias measured in T00, convert ERPM to speed with the current gain, interpolate onto the common time base.
- **Notes**: also checks timing (gaps, out-of-order stamps, the T00 sync spike) and refuses to produce output if the required topics are missing.

### `estimate_vy.py`

- **Purpose**: provide the lateral velocity v_y at `base_link` (rear axle), which no Arcus node estimates and which T13a, T13b and T14 need.
- **Input**: `merged.parquet` plus the raw `/pf/pose/odom` messages with their own stamps; for the fallback, the IMU (`a_y`, r), v_x, the accelerometer bias and the IMU offset (d_x, d_y) from T00.
- **Output**: a `vy_base_link` column added to `merged.parquet`, plus a `vy_method` tag; plots of v_y against time and against a_y for the T00 check.
- **Method (default, as ForzaETH)**: ForzaETH's `carstate_node.py` differentiates the localization pose of `base_link` in the map frame, rotates the velocity into the car frame, and averages it over the last 0.1 s; On-Track-SysID then low-pass filters it. Offline we do the same, but better: a **centered** difference over ±0.05 s using the real pose stamps (no lag, unlike their trailing average), rotation by the heading at the center sample, then resampling onto the common time base. Poses flagged as jumps (displacement inconsistent with v_x) are dropped and interpolated.
- **Method (fallback, if T00's noise criterion fails)**: a Kalman (RTS) smoother over the whole run, at the IMU point. States: v_y,IMU and the accelerometer bias b_ay. Prediction: v̇_y = a_y,meas − r · v_x − b_ay. Corrections: the pose-derivative v_y moved to the IMU point (low weight), and v_y,rear = 0 pseudo-measurements only on straight, constant-speed stretches (|r| and |a_y| near zero, **never in corners**). Output converted back with v_y,base_link = v_y,IMU − r · d_x.
- **Notes**: integrating a_y alone is not an option: a 0.05 m/s² bias or 1° of body roll drifts by 0.5–1.7 m/s in 10 s, while the signal is 0.05–0.3 m/s. The output is always the **raw `base_link` value**: the CG conversion is done by the consumer (§1.3).

### `segment_by_marker.py`

- **Purpose**: split a recording into the individual steps of a test (one circle, one speed step, one steering step).
- **Input**: `merged.parquet` + the `/sysid/marker` and `/deadman_active` topics.
- **Output**: a segment index (`segments.csv`: start, end, test ID, profile name, setpoint values) and optionally one file per segment.
- **Method**: the commander publishes a marker at the start and end of each step with its parameters; segments where the dead-man switch was released are dropped; an optional "settling time" trims the start of each segment (e.g. 1 s for T13b).

### `fit_circle.py`

- **Purpose**: measure the actual turning radius driven for each steering command (T06), or the residual curvature of a straight line (T05).
- **Input**: pose segments from the particle filter, L. `base_link` is on the rear axle, so the fitted radius is directly R_rear.
- **Output**: radius R and RMS residual per segment; δ_actual = atan(L / R_rear); the fitted gain and the steering table (cmd → δ and its inverse); plots of δ_actual vs δ_cmd for left and right.
- **Method**: Kåsa algebraic fit (linear least squares, fast, good initial guess) followed by a geometric fit (minimizes true distance to the circle, iterative). For T05, a line fit; any remaining curvature becomes an angle offset.
- **Notes**: Kåsa is biased toward small circles when only part of an arc is available, hence the requirement of 1.5 laps and the geometric refinement.

### `fit_first_order.py`

- **Purpose**: identify actuator dynamics (servo in T08, VESC speed loop in T09).
- **Input**: segments with the command (δ_cmd or v_cmd) and the measured response (δ reconstructed from yaw rate, or speed from ERPM / particle filter).
- **Output**: time constant τ, rate limit (δ̇_max or a_max / a_min), pure delay, R² per segment and overall; overlay plots of measured vs simulated responses.
- **Method**: simulate the model x' = clip((u(t − τ_d) − x)/τ, lower, upper) for candidate parameters and minimize the squared error over all segments together (`scipy.optimize.least_squares`). Small steps mostly inform τ, large steps the rate limit.
- **Notes**: for T08, δ(t) is reconstructed as atan(L · r / v), only valid at low speed without sliding.

### `xcorr_delay.py`

- **Purpose**: estimate pure delays (T12).
- **Input**: a command signal and a response signal on the common time base (δ_cmd and δ reconstructed from r for the actuation delay; scan and pose timestamps for the localization delay).
- **Output**: delay estimate with its spread across repetitions; the cross-correlation curve.
- **Method**: detrend and normalize both signals, compute the cross-correlation, take the lag of the peak, refine with parabolic interpolation for sub-sample resolution. The chirp input (several frequencies) makes the peak sharp and unambiguous.

### `forzaeth_adapter.py`

- **Purpose**: run ForzaETH's on-track tire identification (T13a, T16) on Arcus recordings without porting their ROS 1 node.
- **Input**: `merged.parquet` of the T13a runs, with `vy_base_link` from `estimate_vy.py`; L, m, l_f, l_r, I_z from the parameter file; τ_delay_act (T12); a vendored copy of their `src/helpers` (MIT license) with the `rospkg` path lookups removed.
- **Output**: Pacejka B, C, D, E front/rear written to the parameter file (with provenance and the valid slip range); the CSV given to their code; their fit plots; slip angle histograms per axle.
- **Method**: resample to 50 Hz; take v_x, v_y (raw `base_link` value, **not** converted: their code adds l_r · r itself when `racecar_version` is not `"SIM"`), r and the `/drive` steering angle; keep v_x > 1 m/s; write `v_x,v_y,omega,delta`; set the steering shift to round(τ_delay_act / 0.02) samples; call their `nn_train` with the vehicle file built from our parameters; convert their `C_Pf` / `C_Pr` vectors to our convention (order and D normalization checked once against `pacejka_formula.py`, see T13a); compute the valid slip range from the measured data.
- **Notes**: a regression test runs the adapter on simulated laps with known tires (T13a, "Before the first use") and fails if B, C or D are off by more than 10 %.

### `steady_state_tires.py`

- **Purpose**: tire identification from the circle tests (T13b), used to validate T13a and to measure μ and the MAP table directly.
- **Input**: T13b segments (one per steering/speed step), m, l_f, l_r, L, δ table from T06, the T13a curves for comparison.
- **Output**: per step: v_x, v_y (at `base_link` and at the CG), r, a_y, β, α_f, α_r, F_yf, F_yr; μ, understeer gradient; the measured MAP table δ(a_lat, v); plots of F_y/F_z vs α with the T13a curves overlaid; pass/fail of the T13b criteria.
- **Method**: average each settled step; compute axle forces from steady-state equilibrium and slip angles from the rear-axle velocity (formulas in T13b); interpolate the steps onto a regular (a_lat, v) grid for the MAP table. Can also fit its own Pacejka curve as a fallback (T16, step 4).
- **Notes**: discards steps where the localization jumped or the yaw rate was not steady (standard deviation above a threshold).

### `multistep_fit.py`

- **Purpose**: refine the dynamic model so that it predicts well over the horizons the controllers actually use (T14), and evaluate frozen parameters (T15).
- **Input**: T14 (or T15) segments; the current parameter file; the shared model (`arcus_vehicle_model`, JAX backend); the list of free parameters.
- **Output**: fitted parameters with uncertainty estimates; prediction errors at 0.5 s and 1.0 s for training and validation sets, for the dynamic and kinematic models; per-maneuver error plots.
- **Method**: for each segment, initialize the model from the measured state, simulate it with the recorded commands, and compare to the measured trajectory; minimize the normalized error summed over all segments with gradients from JAX (L-BFGS or Adam), with a regularization term that keeps parameters measured directly (I_z, τ) close to their measured values.
- **Notes**: splits training/validation by whole maneuver to avoid leakage between overlapping segments.

### `quick_reid.py`

- **Purpose**: re-identify grip on a new surface at a competition, in one command (T16).
- **Input**: the reference parameter file, the T16 recordings.
- **Output**: a new parameter file for the surface, a regenerated MAP table and speed profile, a one-page report comparing new and reference values.
- **Method**: chains `bag_to_parquet` → `estimate_vy` → `forzaeth_adapter` on the laps → (if a mini-T13b was driven) `steady_state_tires` to check or correct D → `gen_map_lut` and `gen_speed_profile` → `report`. Falls back to a reduced `steady_state_tires` fit (only D front/rear and a common B factor) if the adapter fails.
- **Notes**: must run on a laptop in a few minutes; tested beforehand on at least two known surfaces.

### `sector_grip.py`

- **Purpose**: manage the per-sector grip of T17, from manual tuning to automatic suggestions.
- **Input**: the raceline CSV, `sectors.yaml`, the parameter file (μ₀, tire curves, valid slip range); for `analyze` and `fit`, `merged.parquet` of race laps with `vy_base_link`.
- **Output**: an updated `mu` column in the raceline CSV, the regenerated speed profile, and a per-sector report (μ_low, μ_high, slip events, suggestion, provenance).
- **Method**: four subcommands:
  - `define`: cut the raceline into sectors by s (from a list of boundaries or by clicking on a plot of the map), write `sectors.yaml`;
  - `scale`: set a sector's speed scale k, write μ = k² · μ₀ for its points, call `gen_speed_profile`;
  - `analyze`: stage B of T17 (slip flags, grip used per sector, suggestions);
  - `fit`: stage C of T17, a call to `multistep_fit.py` with one D factor per sector and every other parameter frozen.
- **Notes**: never writes a suggestion into the raceline without operator confirmation; keeps a history of every μ change with its method and date.

### `report.py`

- **Purpose**: make every identification result traceable.
- **Input**: the outputs of any of the scripts above, the session log.
- **Output**: `sysid/reports/<testID>_<date>.md` (values, uncertainties, plots, pass/fail against the test's criteria) and an updated parameter file where each changed value gets its `source`, `date` and `std`.
- **Method**: templates per test; computes the new parameter hash and records it in the report.

## Appendix C — Learning resources

Organized by topic, with the tests each one helps with. Links were checked on December 2, 2026; the MathWorks and Class Central pages block automated checks, so they could only be confirmed through search results.

### Vehicle models (kinematic and dynamic bicycle)

- **Kong, Pfeiffer, Schildbach, Borrelli — "Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design" (IEEE IV 2015)**. The reference comparison of the two bicycle models, and why the kinematic one works well for MPC at moderate speed. [DOI](https://doi.org/10.1109/IVS.2015.7225830) · [PDF mirror](https://nuhuo08.github.io/control/IV_KinematicMPC_jason.pdf) — T06, T14, architecture §4.
- **CommonRoad vehicle models** (TU Munich). Documentation of the kinematic single-track, dynamic single-track and multi-body models that `f1tenth_gym` is based on, with equations and parameter sets. [PyPI page with links](https://pypi.org/project/commonroad-vehicle-models/) — note: the kinematic model uses the rear axle as reference point, the dynamic models the CG ([forum thread](https://commonroad.in.tum.de/forum/t/error-in-kinematic-model-description/100)).
- **Kinematic bicycle model — Algorithms for Automated Driving** (online book chapter). Gentle introduction with derivations and code. [Link](https://thomasfermi.github.io/Algorithms-for-Automated-Driving/Control/BicycleModel.html)
- **Vehicle models lecture slides** (UniBw Munich, CPM Lab). Compact slides from kinematic to dynamic models. [PDF](https://cpm.lrt.unibw.de/wp-content/uploads/2024/05/02_Vehicle-Models_2024.pdf)
- **"Vehicle Dynamics & Control" video lecture series** (24 lectures: coordinate systems, rigid-body kinematics, kinematic bicycle model, lateral dynamics). [YouTube playlist](https://www.youtube.com/playlist?list=PLW3FM5Kyc2_4PGkumkAHNXzWtgHhaYe1d) — found through an aggregator; check the lecturer on the channel.
- **F1TENTH course kit** — lectures on vehicle states and dynamics, MPC, with slides and videos. [Course kit](https://f1tenth-coursekit.readthedocs.io/en/stable/)

### Tire models (Pacejka, cornering stiffness)

- **Hans B. Pacejka — *Tire and Vehicle Dynamics*** (3rd ed., Elsevier). The primary reference for the Magic Formula; chapter 4 covers the formula and the meaning of B, C, D, E. [Publisher page](https://shop.elsevier.com/books/tire-and-vehicle-dynamics/pacejka/978-0-08-097016-5) — T13a, T13b, T14.
- **MathWorks — Tire (Magic Formula) block documentation**. Short, practical explanation of the four coefficients and typical values. [Link](https://www.mathworks.com/help/sdl/ref/tiremagicformula.html)
- **Hans B. Pacejka — Wikipedia**. Background on the Magic Formula family of models. [Link](https://en.wikipedia.org/wiki/Hans_B._Pacejka)

### System identification for scaled racing cars

- **Dikici et al. (ForzaETH) — "Learning-Based On-Track System Identification for Scaled Autonomous Racing in Under a Minute"** (RA-L 2025). The main tire identification method (T13a, T16): residual neural network on a nominal model, then a Pacejka refit; needs about half a minute of driving. [arXiv 2411.17508](https://arxiv.org/abs/2411.17508) · [Code: ForzaETH/On-Track-SysID](https://github.com/ForzaETH/On-Track-SysID) — T13a, T16. Their code is ROS 1; we only reuse its training part offline (`forzaeth_adapter.py`).
- **Becker et al. (ETH PBL) — "Model- and Acceleration-based Pursuit Controller"** (MAP). Explains the steady-state steering table MAP needs and how it was identified. [arXiv 2209.04346](https://arxiv.org/abs/2209.04346) — T13b, architecture §6.1.
- **ForzaETH Race Stack** — full open-source stack including their identification tools. [arXiv 2403.11784](https://arxiv.org/abs/2403.11784) · [Code](https://github.com/ForzaETH/race_stack). How they get v_y for On-Track-SysID: [`carstate_node.py`](https://github.com/ForzaETH/f1tenth_system/blob/noetic/racecar/racecar/scripts/carstate_node.py) (pose differentiation) and [`SE_launch.launch`](https://github.com/ForzaETH/f1tenth_system/blob/noetic/racecar/racecar/launch/SE_launch.launch) (EKF fusing VESC odometry, whose v_y is hard-coded to 0 in [`vesc_to_odom.cpp`](https://github.com/ForzaETH/vesc/blob/main/vesc_ackermann/src/vesc_to_odom.cpp)) — T00, `estimate_vy.py`.
- **ForzaETH `sector_tuner`** — their tool for cutting the raceline into sectors and scaling the speed of each one live (the common practice behind T17, stage A). [Code](https://github.com/ForzaETH/race_stack/tree/ros-noetic/f110_utils/nodes/sector_tuner) — T17.
- **TUM — friction maps in `global_racetrajectory_optimization`** — minimum-time trajectory optimization with friction that varies over the track (`frictionmap` module, example maps in `inputs/frictionmaps`). Full-scale, but the same idea as the `mu` column. [Code](https://github.com/TUMFTM/global_racetrajectory_optimization) — T17.
- **Rosolia & Borrelli — Learning MPC** — a controller that improves lap after lap from stored data, tested on 1/10 cars; local grip is learned implicitly. "Learning Model Predictive Control for Iterative Tasks" [arXiv 1609.01387](https://arxiv.org/abs/1609.01387) · "Learning How to Autonomously Race a Car: a Predictive Control Approach" [arXiv 1901.08184](https://arxiv.org/abs/1901.08184) — T17 (background).
- **Steve Brunton — "Data-Driven Control" lecture series** (YouTube channel "eigensteve"). Intuitive introduction to system identification, from linear models to sparse non-linear models (SINDy). [Linear system identification lecture](https://classcentral.com/course/youtube-data-driven-control-linear-system-identification-177930) · [Full series](https://classcentral.com/course/youtube-data-driven-control-with-machine-learning-80326) — background for T14.

### Measurement techniques

- **Bifilar pendulum** — Jardin & Mueller, "Optimized Measurements of UAV Mass Moment of Inertia with a Bifilar Pendulum" (Journal of Aircraft, 2009), with a MATLAB implementation. [MathWorks File Exchange](https://mathworks.com/matlabcentral/fileexchange/15854-measuring-mass-moment-of-inertia-with-a-bifilar-pendulum) · NASA comparison of pendulum methods: [NASA/TM-2012-216017](https://ntrs.nasa.gov/api/citations/20120016865/downloads/20120016865.pdf) — T04.
- **Circle fitting** — Chernov & Lesort, "Least Squares Fitting of Circles and Lines" (Kåsa, geometric and other fits, and their pitfalls). [arXiv cs/0301001](https://arxiv.org/abs/cs/0301001) — T06.

### Controllers that will consume the model

- **MPCC** — Liniger, Domahidi, Morari, "Optimization-Based Autonomous Racing of 1:43 Scale RC Cars". [arXiv 1711.07300](https://arxiv.org/abs/1711.07300)
- **MPPI** — Williams et al., "Model Predictive Path Integral Control using Covariance Variable Importance Sampling" [arXiv 1509.01149](https://arxiv.org/abs/1509.01149) and "Information Theoretic MPC: Theory and Applications to Autonomous Driving" [arXiv 1707.02342](https://arxiv.org/abs/1707.02342). On F1TENTH: LP-MPPI [arXiv 2503.11717](https://arxiv.org/abs/2503.11717) and the UPenn ICRA 2026 stack [cedrichld/opp_aware_mppi_f1tenth](https://github.com/cedrichld/opp_aware_mppi_f1tenth).
- **F1TENTH survey** — Evans et al., "Unifying F1TENTH Autonomous Racing: Survey, Methods and Benchmarks". [arXiv 2402.18558](https://arxiv.org/abs/2402.18558)

### Tools

- **acados** (fast MPC solvers, used for the MPC): [docs.acados.org](https://docs.acados.org/)
- **CasADi** (symbolic modeling, root finding for the MAP table): [web.casadi.org](https://web.casadi.org/)
- **JAX** (MPPI rollouts, gradients for `multistep_fit.py`): [docs.jax.dev](https://docs.jax.dev/)
