# Test Plan — Vehicle Model Identification (Arcus / RoboRacer)

> **Goal**: obtain a single, validated and traceable parameter set for the model shared by the three controllers (MAP, MPC, MPPI) and the simulator.
> **Related document**: [shared_model_architecture.md](shared_model_architecture.md) (where and how these parameters are used).
> **Reference material**: what each parameter means is in [Appendix A](#appendix-a--parameter-reference), what each script does in [Appendix B](#appendix-b--processing-scripts-to-write), and articles and videos to learn the models in [Appendix C](#appendix-c--learning-resources).

---

## Current state of Arcus (surveyed December 2, 2026)

Compared against the `arcus` repository (branch `global_localization`) and `arcus-simulation` (branch `improve_map_cleaner`). The `arcus-vesc` repository was not reviewed: the VESC configuration (ERPM and servo gains) is not verified.

| Topic | What exists | Consequence for this plan |
|---|---|---|
| Recordings | `arcus/resources/`: `/scan`, `/tf`, `/tf_static`, `/odometry/filtered` (+ `/map`) | **Unusable for identification**: no commands (`/drive`), no IMU, no VESC data. A dedicated recording profile is needed (§1.3). |
| Manual control | `drive_controller`: gamepad → `/controller/drive` (speed = trigger × 3 m/s), publishes `/deadman_active` | The dead-man switch already exists; reuse it for the commander. |
| Multiplexer | `arcus_master`: priorities gamepad > safety > Pure Pursuit > disparity, output `/drive` | The `sysid_commander` plugs in as a new source (§1.2). |
| Localization | Particle filter → `/pf/pose/odom`; EKF (`robot_localization`) → `/odometry/filtered` (odometry + IMU) | v_x and r available from the EKF; v_y is not estimated anywhere. |
| Vehicle parameters | Only in `pure_pursuit_params.yaml`: `wheelbase_m: 0.325`, `a_lat_max: 2.4`, `a_accel_max: 9.0`, `a_brake_max: 7.5` | No measured, documented values. `a_lat_max = 2.4 m/s²` is very conservative (≈ 0.25 g): probably compensating for unmodeled understeer. T13 will show how much there is to gain. |
| Simulator | `f1tenth_gym` vendored in the repository, **default parameters** (m = 3.74 kg, I_z = 0.047, l_f + l_r = 0.330 m, μ = 1.05, linear tires, steering delay of 2 steps of 10 ms) | The simulator is not the car: its wheelbase (0.330 m) already differs from Pure Pursuit's (0.325 m). |
| Calibration tools | `offline_sensor_calibration.py` (LiDAR beam model for the particle filter) | Reuse its rosbag and TF reading code for the identification scripts. |

---

## 0. Overview

| ID | Test | Parameters obtained | Speed | Duration | Depends on | Blocks |
|---|---|---|---|---|---|---|
| T00 | Preparation and checks | — | — | 1 h | — | everything |
| T01 | Geometry | L, track width, r_wheel, mechanical δ_max | static | 30 min | — | T05 |
| T02 | Mass and weight distribution | m, l_f, l_r | static | 30 min | T01 | T03, T13 |
| T03 | Center of gravity height | h | static | 1 h | T02 | T13 (load transfer) |
| T04 | Yaw inertia (bifilar pendulum) | I_z | static | 1 h | T02 | T14 |
| T05 | Steering offset | `steering_angle_to_servo_offset` | ≤ 1 m/s | 30 min | T00 | T06 |
| T06 | Steering gain and table | `steering_angle_to_servo_gain`, table δ(cmd) | ≤ 1 m/s | 2 h | T05 | T08, T13 |
| T07 | Speed gain | `speed_to_erpm_gain/offset` | 1–6 m/s | 1 h | T00 | T09, T10 |
| T08 | Servo dynamics | τ_δ, δ̇_max | ≤ 1.5 m/s | 1 h | T06 | T12, T14 |
| T09 | VESC speed loop | τ_v | 1–6 m/s | 1 h | T07 | T12, T14 |
| T10 | Max acceleration and braking | a_max(v), a_min(v) | 0–max | 1 h | T07 | speed profile |
| T11 | Coast-down (optional) | c₀, c₁, c₂ | 0–6 m/s | 30 min | T07 | — |
| T12 | Total delay | τ_delay | 1–3 m/s | 1 h | T08, T09 | T14, controllers |
| T13 | Steady-state circles | μ, Pacejka (B, C, D) front/rear, MAP table | 1–max | 1 day | T02, T06, T07 | T14, dynamic MAP |
| T14 | Dynamic maneuvers + multi-step fit | Refined Pacejka, verified I_z | 2–max | 1–2 days | T13 | dynamic MPC/MPPI |
| T15 | Cross-validation | — (acceptance) | race | ½ day | T14 | parameter release |
| T16 | Quick procedure at competition | μ and Pacejka on a new surface | race | 15 min | T14 | — |

**Controller unlock phases**:
- **After T00–T07** → all three controllers in kinematic form (MAP ≈ Pure Pursuit, LTV-MPC, MPPI `kinematic_ST`).
- **After T08–T12** → δ̇/a inputs and delay compensation in MPC and MPPI.
- **After T13** → dynamic MAP table.
- **After T14–T15** → NMPC and MPPI `dynamic_ST`, updated simulator.

---

## 1. Common rules

### 1.1 Equipment

- Kitchen scale with 1 g resolution (×2 ideally, for T02/T03), tape measure, caliper, protractor or inclinometer (phone).
- 2 thin non-elastic strings of 1.5–2 m (braided fishing line), a solid anchor point (T04), stopwatch.
- Chalk or floor-marking tape, cones.
- Phone filming at 240 fps (optional, T08).
- Protection: foam or bumpers around the test area for T10, T13, T14.
- Charged batteries (≥ 2), voltmeter.

### 1.2 Software setup required before any driving test

| Item | Requirement |
|---|---|
| **Scripted command node** (`sysid_commander`) | Plays predefined open-loop command profiles (steps, ramps, chirps, constant steering) from a YAML file. Essential for reproducibility. **In Arcus**: publishes on `/sysid/drive`, added as a source in `arcus_master` with a priority **lower** than the gamepad and `safety_node`, and a new `SYSID` value in `arcus_msgs/ErrorCode` for the heartbeat (the master cuts off a source that is silent for more than 70 ms). |
| **Dead-man switch** | The gamepad button must be held for commands to go through; releasing = stop (speed 0). **In Arcus**: the commander only publishes while `/deadman_active` is true (published by `drive_controller`). Test before every session. |
| **Limits** | Max speed and max steering configurable per test, enforced downstream of the commander. |
| **Clock** | All nodes on the same machine or synchronized (chrony). Check that message timestamps are acquisition times, not publication times. |
| **Recording** | `ros2 bag record` with the topic list below, MCAP format. |

### 1.3 Topics to record (Arcus names)

Names marked ⚠️ come from the standard VESC driver or the simulator and **must be confirmed on the car** (`ros2 topic list`), since the `arcus-vesc` repository was not reviewed.

| Topic | Content | Used by |
|---|---|---|
| `/drive` | Output of `arcus_master` (δ_cmd, v_cmd actually sent) | all |
| `/sysid/drive` | Commander setpoint, before the master | arbitration check |
| `/deadman_active` | Dead-man switch state | segmentation (discard released segments) |
| `/sensors/core` ⚠️ | VESC: ERPM, voltage, motor current, duty cycle | T07, T09, T10, T11 |
| `/sensors/servo_position_command` ⚠️ | Raw servo command | T05, T06, T08 |
| `/imu/data` ⚠️ | Gyro (r), accelerometer (a_x, a_y) — name used by the EKF in simulation | T08, T12, T13, T14 |
| `/scan` | LiDAR | offline localization |
| `/pf/pose/odom` | Particle filter pose | T05–T14 |
| `/odometry/filtered` | EKF output (filtered v_x, r) | comparison, T09 |
| `/odom` ⚠️ | Raw VESC odometry (EKF input) | T07, comparison |
| `/tf`, `/tf_static` | Frames | all |
| `/sysid/marker` | Segment start/end markers published by the commander | automated processing |

To add: a `sysid_record.launch.py` launcher that records exactly this list, so the problem with the current recordings is not repeated.

### 1.4 Naming and session log

- Recording names: `YYYYMMDD_<surface>_<testID>_<variant>_<run#>` — e.g. `20261210_polished-concrete_T13_d+0.20_03`.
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

- Clear area of at least 8 × 8 m for T13, with protection.
- Nobody in the path; the operator holds the dead-man switch.
- Increase speed **in steps**; never start a test at the top step.
- Stop as soon as unexpected behavior appears (oscillation, vibration, loss of localization).

---

## T00 — Preparation and checks

**Objective**: make sure the data from the following tests is usable.

**Procedure**
1. Check the mechanics: steering play (move the wheel by hand, note the play in degrees), wheel nuts, tire condition, no rubbing.
2. **Lock the suspension** if possible for T02–T04 (zip ties), release it afterwards. Note the configuration.
3. Gyro bias: car stationary for 60 s, record `/imu`. Bias = mean of r; noise = standard deviation.
4. Synchronization: give the car one sharp shake at the start of each recording (a common IMU / VESC / pose spike) to check alignment offline.
5. Check localization: drive a slow lap of the area, check that the pose does not jump.
6. Check the commander: play a profile with the wheels off the ground and compare sent and received commands.

**Acceptance criteria**
- Stable gyro bias (variation < 0.005 rad/s over 60 s).
- Apparent time offset between IMU and VESC on the sync spike < 10 ms.
- Steering play recorded (if above ~2°, fix it before T05).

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

**Processing**: fit a line to the pose; residual curvature κ → angle offset ≈ atan(L·κ). Correct the offset accordingly (through the current gain).

**Criteria**: lateral deviation < 5 cm over 5 m, in both directions.

---

## T06 — Steering gain and table

**Parameters**: `steering_angle_to_servo_gain`, table δ_actual = f(δ_cmd), effective δ_max.

**Procedure**
1. Commands: 9 values left and 9 right, from ~10 % to 100 % of full lock, plus 0.
2. For each: v = 0.8 m/s (slow enough to avoid sliding), drive **at least 1.5 laps** of the circle.
3. Check the speed is low enough: a_y = v²/R must stay < 0.5 m/s².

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

**Processing**: linear regression of measured ERPM against actual speed → gain and offset. Check consistency with r_wheel and the gear ratio.

**Criteria**: residual error < 2 % over the whole range. Non-linearity at high speed indicates wheel spin or a drivetrain problem.

---

## T08 — Servo dynamics

**Parameters**: τ_δ (time constant), δ̇_max (max steering rate).

**Method A (while driving, recommended)**
1. Constant v = 1–1.5 m/s.
2. Steering steps: 0 → ±0.05, 0 → ±0.15, 0 → ±0.30 rad, and direct reversals −0.3 → +0.3. Hold each for 1 s.
3. 5 repetitions of each.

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
3. Speed steps (reuse T09).
4. Separately measure the **localization delay**: scan timestamp vs published pose timestamp, on a normal recording.

**Processing**
- Cross-correlation between δ_cmd(t) and δ reconstructed from r(t) → actuator + sensor delay.
- Full loop delay = actuator delay + localization latency + controller compute time (measured separately for each controller).

**Criteria**: delays stable within ±5 ms between repetitions.

**Deliverable**: τ_delay_actuation and τ_delay_localization kept separate (the controllers do not all have the same compute latency).

---

## T13 — Steady-state circles (tires)

**Parameters**: μ, cornering stiffnesses, simplified Pacejka (B, C, D) front and rear, understeer gradient, **MAP table** δ(a_lat, v).

### Procedure
1. Area of at least 8 × 8 m, with protection.
2. **Constant steering, increasing speed**:
   - δ ∈ {±0.10; ±0.15; ±0.20; ±0.25; ±0.30; ±0.35} rad (depending on available space),
   - speed steps of 0.5 m/s, each **held ≥ 3 s** (≥ 1 lap if possible),
   - from 1 m/s up to loss of grip (or the speed the space allows).
3. Commands from the `sysid_commander` (open loop), which publishes step markers.
4. Tires cleaned, 2 warm-up laps before the series.
5. Repeat the full series a second time (repeatability).

### Processing
For each step, over the settled part (after 1 s):
1. Means of r (IMU, bias removed), v_x and v_y (particle filter velocity **projected into the car frame**, then averaged).
2. a_y = v_x · r; β = atan(v_y / v_x).
3. Lateral force per axle (steady-state equilibrium):
   - F_yf = m · a_y · l_r / (L · cos δ)
   - F_yr = m · a_y · l_f / L
4. Loads: F_zf = m · g · l_r / L, F_zr = m · g · l_f / L (correct for longitudinal transfer if a_x ≠ 0, normally ≈ 0).
5. Slip angles:
   - α_f = δ − atan((v_y + l_f · r) / v_x)
   - α_r = −atan((v_y − l_r · r) / v_x)
6. Scatter of F_y/F_z against α for each axle → fit:
   - **linear** over |α| < 0.05 rad → normalized stiffness C_α,
   - **simplified Pacejka** F_y = F_z · D · sin(C · atan(B · α)) over the whole scatter.
7. Max a_y per series → effective μ.
8. **MAP table**: from the steps, interpolate δ as a function of (a_lat, v) on a regular grid.
9. Understeer gradient: slope of δ − L/R against a_y in the linear region.

### Criteria
- Series 1 and 2 consistent: D (≈ μ) within ±5 %, B and C within ±15 %.
- Left/right symmetry within ±10 % (otherwise: revisit geometry setup or steering offset).
- RMS residual of the Pacejka fit < 10 % of D.
- **Cross-check**: the measured MAP table and the table generated from the fitted Pacejka model (see architecture, §6.1) differ by less than 0.02 rad over the covered region.

### Pitfalls
- v_y from the particle filter is noisy: average over long steps, and discard steps where localization jumped.
- If the car does not hold a stable circle (growing drift), the step is not in steady state: discard it.
- At very low speed, α is small and dominated by noise: use it mainly for the slope.

**Further reading**: tire models (Pacejka's book, MathWorks Magic Formula page) and the MAP paper, which describes this same steady-state identification, in Appendix C.

---

## T14 — Dynamic maneuvers and multi-step fit

**Parameters**: refined Pacejka (B, C, D front/rear), verification of I_z, τ_δ and τ_v under load.

### Procedure (maneuvers, all from the commander)
1. **Steering steps at constant speed**: v ∈ {3, 4, 5, 6} m/s; δ from 0 → ±0.1, ±0.2; hold 1 s.
2. **Sinusoidal slalom**: v ∈ {3, 5} m/s; amplitude 0.15 rad; 1 Hz and 2 Hz; 8 s.
3. **Steering chirp**: v = 4 m/s; 0.15 rad; 0.5 → 5 Hz; 15 s.
4. **Braking in a turn**: entry at 5 m/s with δ = 0.15, braking mid-turn (excites longitudinal/lateral coupling).
5. **Track laps** with a safe controller (Pure Pursuit or kinematic MAP), at 60, 80 and 100 % of the speed profile.

### Processing (multi-step prediction error)
1. Split all recordings into segments of **0.5 s and 1.0 s** (controller horizons), with 50 % overlap.
2. Initial state of each segment: pose, v_x, v_y, r, δ (reconstructed), v (VESC).
3. Simulate the **reference model** (shared library, JAX backend) with the recorded commands.
4. Cost: weighted sum of errors (x, y, ψ, v_x, r) over the segment, normalized by the standard deviation of each quantity.
5. Free parameters: B, C, D front/rear; optionally I_z, τ_δ, τ_v (with a regularization term toward the values from T04/T08/T09).
6. Initialization: results from T13. Optimizer: `scipy.optimize.least_squares` or Adam/L-BFGS with JAX gradients.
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
2. Mini-T13: 2 values of δ (±0.20), 1 m/s steps up to loss of grip (≈ 3 min).
3. 3 track laps with the safe controller at 70 % (≈ 2 min).
4. Fit: only D front/rear (and a common factor on B), initialized at the reference values; or a ForzaETH-style method (residual network → virtual steady-state data → Pacejka refit).
5. Regenerate the MAP table and speed profile; reload the controllers.

**To prepare before the competition**: a single script that chains processing → fitting → file generation → report in one command, tested on at least two known surfaces.

**Criterion**: the full procedure, from the first recording to reloaded controllers, fits within 30 minutes.

**Further reading**: Dikici et al., "Learning-Based On-Track System Identification for Scaled Autonomous Racing in Under a Minute", and its code (ForzaETH/On-Track-SysID), in Appendix C.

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
| CG height | h | m | 0.05–0.08 | T03 | load transfer |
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
| Delays | τ_delay_act, τ_delay_loc | s | 0.02–0.05 each | T12 | all |
| Friction coefficient | μ | — | 0.6–1.2 (surface-dependent) | T13 | speed profile, MPPI |
| Linear cornering stiffness | C_α | 1/rad (normalized) | — | T13 | linear tire model, sim |
| Tire coefficients front / rear | B, C, D | —, —, — | B 5–15, C 1.1–1.8, D ≈ μ | T13, T14 | dynamic |
| Understeer gradient | K_us | rad/(m/s²) | small, positive | T13 | diagnostics, MAP sanity check |
| MAP table | δ(a_lat, v) | rad | — | T13 + model | MAP |

The typical values are orders of magnitude for a 1/10 car to spot gross errors, not targets.

### A.2 Descriptions

**Wheelbase (L)** — Distance between the front and rear axles. It is the single most important geometric parameter: it sets the turning radius for a given steering angle (R = L / tan δ in the kinematic model) and appears in every controller. An error of 5 mm (as between the current 0.325 and 0.330 m values) shifts the curvature by about 1.5 %, which Pure Pursuit turns directly into a lateral offset in long turns.

**Track width** — Lateral distance between the left and right wheels. Not used by the single-track (bicycle) models, which merge both wheels of an axle into one. Useful for the collision footprint and, later, for roll and lateral load transfer if a four-wheel model is ever needed.

**Wheel radius (r_wheel)** — Loaded rolling radius. Links motor speed to car speed (with the gear ratio), so it is a sanity check for the ERPM gain (T07), and it appears in the CG height formula (T03).

**Mass (m)** — Total mass in race configuration. Scales every force-to-acceleration relation in the dynamic model: lateral forces from the tires divided by m give lateral acceleration. Measure it again whenever hardware changes.

**CG position (l_f, l_r)** — Distances from the center of gravity to the front and rear axles (l_f + l_r = L). They decide how the load, and therefore the available grip, is split between the axles, and they set the car's natural balance: more weight at the rear (l_f > l_r) tends toward oversteer, more at the front toward understeer. Also needed for the slip angle β of the kinematic model referenced at the CG.

**CG height (h)** — Height of the center of gravity above the ground. Under braking, acceleration or cornering, load moves between axles in proportion to h. With a low 1/10 car the effect is small, which is why many teams ignore it; it matters mostly for hard braking into turns.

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

**Linear cornering stiffness (C_α)** — Slope of tire lateral force against slip angle at small angles, normalized by the vertical load. Fully describes the tire in the linear region (the `f1tenth_gym` default model uses only this). Valid only well below the grip limit.

**Tire coefficients (B, C, D)** — Parameters of the simplified Pacejka Magic Formula F_y = F_z·D·sin(C·atan(B·α)). D is the peak force ratio (≈ μ), C shapes the curve (how sharply it peaks), B·C·D is the initial slope (≈ C_α). One set for the front axle and one for the rear: the difference between them decides understeer versus oversteer at the limit.

**Understeer gradient (K_us)** — How much extra steering is needed per unit of lateral acceleration compared with the kinematic value. Positive = understeer (normal for a stable car). A quick diagnostic: it explains why Pure Pursuit drifts wide in fast turns and why MAP compensates.

**MAP table (δ(a_lat, v))** — For each speed, the steering angle that produces a given lateral acceleration in steady state. It is the only model MAP uses on board. It can be measured directly (T13) or generated from the tire model; the two must agree.

## Appendix B — Processing scripts to write

All scripts live in `sysid/scripts/`, read the Parquet files produced by `bag_to_parquet.py`, and write their results to `sysid/reports/` plus the parameter file. Each one can run standalone from the command line and also as a library function, so `quick_reid.py` can chain them.

| Script | Tests | One-line summary |
|---|---|---|
| `bag_to_parquet.py` | all | Convert rosbags to synchronized, time-aligned tables |
| `segment_by_marker.py` | T05–T16 | Cut recordings into labeled segments |
| `fit_circle.py` | T05, T06 | Fit circles/lines to trajectories, derive steering angle |
| `fit_first_order.py` | T08, T09 | Fit first-order actuator models with rate limit and delay |
| `xcorr_delay.py` | T12 | Estimate pure delays by cross-correlation |
| `steady_state_tires.py` | T13 | Tire forces and slip angles, Pacejka fit, measured MAP table |
| `multistep_fit.py` | T14, T15 | Fit model parameters on multi-step prediction error |
| `quick_reid.py` | T16 | Full re-identification pipeline for competitions |
| `report.py` | all | Generate reports and update the parameter file |

### `bag_to_parquet.py`

- **Purpose**: turn a rosbag2 recording into analysis-ready tables, once, so that no other script deals with ROS messages.
- **Input**: a rosbag2 folder (MCAP or SQLite), the topic list from §1.3.
- **Output**: one Parquet file per topic (`drive.parquet`, `imu.parquet`, `pose.parquet`, `vesc.parquet`, …), plus a `merged.parquet` resampled on a common time base (e.g. 100 Hz), with columns in SI units and in the car frame where relevant.
- **Method**: read messages with `rosbag2_py`, use header timestamps (acquisition time), apply the static and dynamic transforms (reuse `TFStore` from `particle_filter/offline_sensor_calibration.py`), remove the gyro bias measured in T00, convert ERPM to speed with the current gain, interpolate onto the common time base.
- **Notes**: also checks timing (gaps, out-of-order stamps, the T00 sync spike) and refuses to produce output if the required topics are missing.

### `segment_by_marker.py`

- **Purpose**: split a recording into the individual steps of a test (one circle, one speed step, one steering step).
- **Input**: `merged.parquet` + the `/sysid/marker` and `/deadman_active` topics.
- **Output**: a segment index (`segments.csv`: start, end, test ID, profile name, setpoint values) and optionally one file per segment.
- **Method**: the commander publishes a marker at the start and end of each step with its parameters; segments where the dead-man switch was released are dropped; an optional "settling time" trims the start of each segment (e.g. 1 s for T13).

### `fit_circle.py`

- **Purpose**: measure the actual turning radius driven for each steering command (T06), or the residual curvature of a straight line (T05).
- **Input**: pose segments from the particle filter, L, the `base_link` → rear axle offset.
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

### `steady_state_tires.py`

- **Purpose**: the core tire identification from the circle tests (T13).
- **Input**: T13 segments (one per steering/speed step), m, l_f, l_r, L, δ table from T06.
- **Output**: per step: v_x, v_y, r, a_y, β, α_f, α_r, F_yf, F_yr; fitted C_α (front/rear), Pacejka B, C, D (front/rear), μ, understeer gradient; the measured MAP table δ(a_lat, v); plots of F_y/F_z vs α with the fitted curves.
- **Method**: average each settled step; compute axle forces from steady-state equilibrium and slip angles from kinematics (formulas in T13); fit a straight line at small slip angles, then the Pacejka curve over the whole range by non-linear least squares; interpolate the steps onto a regular (a_lat, v) grid for the MAP table.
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
- **Method**: chains `bag_to_parquet` → `segment_by_marker` → a reduced `steady_state_tires` (only D front/rear and a common B factor) → optional short `multistep_fit` on the laps → `gen_map_lut` and `gen_speed_profile` → `report`.
- **Notes**: must run on a laptop in a few minutes; tested beforehand on at least two known surfaces.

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

- **Hans B. Pacejka — *Tire and Vehicle Dynamics*** (3rd ed., Elsevier). The primary reference for the Magic Formula; chapter 4 covers the formula and the meaning of B, C, D, E. [Publisher page](https://shop.elsevier.com/books/tire-and-vehicle-dynamics/pacejka/978-0-08-097016-5) — T13, T14.
- **MathWorks — Tire (Magic Formula) block documentation**. Short, practical explanation of the four coefficients and typical values. [Link](https://www.mathworks.com/help/sdl/ref/tiremagicformula.html)
- **Hans B. Pacejka — Wikipedia**. Background on the Magic Formula family of models. [Link](https://en.wikipedia.org/wiki/Hans_B._Pacejka)

### System identification for scaled racing cars

- **Dikici et al. (ForzaETH) — "Learning-Based On-Track System Identification for Scaled Autonomous Racing in Under a Minute"** (RA-L 2025). The method suggested for T16: residual neural network on a nominal model, then a Pacejka refit; needs about half a minute of driving. [arXiv 2411.17508](https://arxiv.org/abs/2411.17508) · [Code: ForzaETH/On-Track-SysID](https://github.com/ForzaETH/On-Track-SysID) — T13, T14, T16.
- **Becker et al. (ETH PBL) — "Model- and Acceleration-based Pursuit Controller"** (MAP). Explains the steady-state steering table MAP needs and how it was identified. [arXiv 2209.04346](https://arxiv.org/abs/2209.04346) — T13, architecture §6.1.
- **ForzaETH Race Stack** — full open-source stack including their identification tools. [arXiv 2403.11784](https://arxiv.org/abs/2403.11784) · [Code](https://github.com/ForzaETH/race_stack)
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
