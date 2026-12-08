# arcus_sysid

See the [system overview](overview.md) for how the Arcus nodes fit together, [arcus_master](arcus_master.md) for the arbitration, and the [identification test plan](../../vehicle_identification/identification_test_plan.md) for the tests this package runs.

`arcus_sysid` drives the car **open loop** through scripted command profiles (steps, ramps, sines, chirps, constant-steering circles) so that the vehicle model can be identified. It is the `sysid_commander` of the test plan (§1.2) and covers tests **T00 and T05–T12**.

> **Status (December 2026)**: minimal version. The profile library, the run logic and the recorder pass their unit tests (35 tests; the recorder is tested with a stand-in for `ros2 bag record`). The ROS node, the `arcus_master` changes and the new message have **not been built or run yet**: check them in the simulator, then with `T00_commander_check` on a stand, before any test on the ground.

---

## 1. What was added

| Where | Change |
|---|---|
| `arcus_msgs/msg/ErrorCode.msg` | New source value `SYSID = 10` |
| `arcus_msgs/msg/SysidMarker.msg` | New message: segment markers on `/sysid/marker` (§7) |
| `arcus_msgs/CMakeLists.txt` | `SysidMarker.msg` added to the generated messages |
| `arcus_master/src/master_node.hpp`, `.cpp` | New `SYSID` source on `/sysid/drive`, its place in the arbitration (§5), and an immediate publish when the dead-man state changes |
| `arcus_master/config/master_node.yaml` | `sysid_drive_topic: /sysid/drive` |
| `arcus_sysid/` | New package (below) |

```
arcus_sysid/
├── arcus_sysid/
│   ├── profiles.py        profile format, expansion, checks, sysid_profile CLI (no ROS)
│   ├── runner.py          run state machine (no ROS)
│   ├── recorder.py        automatic ros2 bag recording, sysid_record CLI (no rclpy)
│   └── commander_node.py  the ROS node (sysid_commander)
├── profiles/              one YAML profile per test (T00–T12)
├── config/commander.yaml  node parameters
├── launch/commander.launch.py
├── test/                  test_profiles.py, test_runner.py, test_recorder.py
└── README.md, package.xml, setup.py, setup.cfg, resource/arcus_sysid
```

`profiles.py`, `runner.py` and `recorder.py` do not import rclpy. This keeps the logic testable with plain `pytest`, and lets the offline processing scripts import the profiles on a laptop without ROS.

---

## 2. Build

The three packages must be built together, since the master and the commander both depend on the new messages:

```bash
cd ~/arcus
colcon build --packages-select arcus_msgs arcus_master arcus_sysid
source install/setup.bash
```

After editing only profiles or Python code, rebuilding `arcus_sysid` is enough (or build once with `--symlink-install` to skip rebuilding for Python and YAML changes):

```bash
colcon build --packages-select arcus_sysid --symlink-install
```

---

## 3. Session workflow

1. **Prepare** (before going on track): check the profile, its duration and the distance it drives.
   ```bash
   ros2 run arcus_sysid sysid_profile T08_servo_steps
   ```
2. **Start the car stack without autonomous controllers**: VESC driver, sensors, localization, `arcus_master`, `drive_controller` (gamepad), `safety_node`. **Do not start Pure Pursuit or disparity** (see §5.3).
3. **Launch the profile**, with the surface and variant used in the bag name:
   ```bash
   ros2 launch arcus_sysid commander.launch.py profile:=T08_servo_steps surface:=polished-concrete variant:=full-battery
   ```
   The node checks the required topics, starts recording (§4.5), and logs `Recording to ...` then `Release and press the dead-man button to start.` About 3 s.
4. **Release and press the dead-man button** to start. Hold it for the whole run.
   - At each pause (the log says `Paused. Next: ...`): reposition the car, then release and press again.
   - To abort a segment: release the button. The next press retries it.
   - To take over: move a gamepad stick or trigger.
   - To stop the whole run: `ros2 service call /sysid/stop std_srvs/srv/Trigger` or Ctrl-C.
5. The node exits by itself at the end of the profile, closes the bag and logs `Bag saved: ...`.

---

## 4. Command reference

### 4.1 `sysid_profile` — check and inspect profiles

Works with or without ROS. With ROS, it finds the installed profiles; without, it uses the source tree's `profiles/` folder.

```bash
ros2 run arcus_sysid sysid_profile [profile] [--profiles-dir DIR] [--max-speed V] [--max-steering D] [--csv FILE]
# without a ROS installation, from the arcus_sysid folder:
python3 -m arcus_sysid.profiles [same arguments]
```

| Argument | Default | Description |
|---|---|---|
| `profile` | — | Profile name (looked up in the profiles folder, with or without `.yaml`) or path to a YAML file. **Omit it to list the available profiles.** |
| `--profiles-dir DIR` | installed `share/arcus_sysid/profiles`, otherwise the source tree's `profiles/` | Folder to look profiles up in |
| `--max-speed V` | none | Also check the profile against this hard speed limit (m/s), e.g. the value you will launch with |
| `--max-steering D` | none | Also check against this hard steering limit (rad) |
| `--csv FILE` | none | Write the commanded time series (`t_s, steering_rad, speed_mps, segment_index`, at the profile rate) to `FILE` |
| `-h`, `--help` | | Show the usage |

Output: name, test, hash, rate, description, number of segments, total duration, **estimated distance driven**, then one line per segment (index, name, duration, steering, speed, pause). Exit code 0 if the profile is valid, 1 otherwise, with every problem listed.

Examples:

```bash
ros2 run arcus_sysid sysid_profile                                      # list profiles
ros2 run arcus_sysid sysid_profile T07_speed_gain --max-speed 6.0       # check against the launch limit
ros2 run arcus_sysid sysid_profile ~/my_profiles/test.yaml              # a profile outside the package
ros2 run arcus_sysid sysid_profile T12_steering_chirp --csv /tmp/t12.csv
```

### 4.2 `ros2 launch arcus_sysid commander.launch.py` — run a profile

Loads the parameters from `config/commander.yaml`, then overrides them with the arguments below.

```bash
ros2 launch arcus_sysid commander.launch.py profile:=<name or path> [max_speed:=<m/s>] [surface:=<label>]
    [variant:=<label>] [note:=<text>] [record:=true|false] [storage:=mcap|sqlite3]
```

| Argument | Default | Description |
|---|---|---|
| `profile` | required | Profile name or path |
| `max_speed` | `3.0` | Hard speed limit (m/s). The node refuses a profile that goes faster. Raise it only for T07 (`6.0`) and T09 (`5.0`). |
| `surface` | `unknown-surface` | Surface label in the bag name, e.g. `polished-concrete` |
| `variant` | `default` | Variant label in the bag name, e.g. `full-battery`, `half-battery` |
| `note` | `""` | Free text stored in `sysid_run.yaml` |
| `record` | `true` | Record a bag of the run (§4.5). `false` for tests in the simulator or on a stand |
| `storage` | `mcap` | rosbag2 storage plugin; `sqlite3` if the MCAP plugin is not installed |

```bash
ros2 launch arcus_sysid commander.launch.py profile:=T05_steering_offset surface:=polished-concrete
ros2 launch arcus_sysid commander.launch.py profile:=T07_speed_gain max_speed:=6.0 surface:=polished-concrete
ros2 launch arcus_sysid commander.launch.py profile:=T09_speed_loop max_speed:=5.0 variant:=half-battery note:="11.1 V at start"
ros2 launch arcus_sysid commander.launch.py profile:=T00_commander_check record:=false
ros2 launch arcus_sysid commander.launch.py --show-args        # list the launch arguments
```

### 4.3 `ros2 run arcus_sysid sysid_commander` — run with any parameter

To set parameters the launch file does not expose (or use your own parameter file):

```bash
ros2 run arcus_sysid sysid_commander --ros-args -p profile:=T08_servo_steps -p on_release:=skip
ros2 run arcus_sysid sysid_commander --ros-args --params-file my_params.yaml -p profile:=T12_steering_chirp
ros2 run arcus_sysid sysid_commander --ros-args -p use_sim_time:=true -p profile:=T00_commander_check   # simulator
```

`ros2 run` does not load `config/commander.yaml`; it uses the defaults below (identical to that file).

| Parameter | Type | Default | Description |
|---|---|---|---|
| `profile` | string | required | Profile name or path |
| `profiles_dir` | string | `""` (installed folder) | Folder to look profile names up in |
| `max_speed` | float | `3.0` | Hard speed limit (m/s) |
| `max_steering` | float | `0.40` | Hard steering limit (rad) |
| `on_release` | string | `retry` | After a segment is aborted by releasing the dead-man button: `retry` it on the next press, or `skip` to the next segment |
| `deadman_timeout_s` | float | `0.3` | A dead-man state older than this counts as released (see §6) |
| `stop_hold_s` | float | `0.5` | Zero command held after the run ends, before the node exits |
| `heartbeat_period_s` | float | `0.05` | Heartbeat period on `/node_error_code` |
| `drive_topic` | string | `/sysid/drive` | Command output (must match the master's `sysid_drive_topic`) |
| `marker_topic` | string | `/sysid/marker` | Marker output |
| `deadman_topic` | string | `/deadman_active` | Dead-man input |
| `node_error_topic` | string | `/node_error_code` | Heartbeat output |
| `record` | bool | `true` | Record a bag of the run |
| `record_dir` | string | `~/sysid_bags` | Folder for the bags |
| `surface` | string | `unknown-surface` | Surface label in the bag name |
| `variant` | string | `default` | Variant label in the bag name |
| `note` | string | `""` | Free text stored in `sysid_run.yaml` |
| `storage` | string | `mcap` | rosbag2 storage plugin (`mcap` or `sqlite3`) |
| `record_topics` | string array | the 15 topics of §4.5 | Topics recorded |
| `required_topics` | string array | `[/drive, /deadman_active, /tf]` | The run is refused if one of these is not published |
| `discovery_wait_s` | float | `1.0` | Wait for topic discovery before checking the topics |
| `record_warmup_s` | float | `2.0` | Wait after starting the recorder before allowing the run |
| `git_repo` | string | `~/arcus` | Repository whose commit is stored in `sysid_run.yaml` |
| `use_sim_time` | bool | `false` | Standard ROS parameter: use the simulator clock |

Array parameters on the command line use YAML list syntax: `-p "record_topics:=[/drive, /imu/raw, /tf]"`.

### 4.4 Control and monitoring during a run

```bash
ros2 service call /sysid/stop std_srvs/srv/Trigger     # abort the run (markers SEGMENT_ABORT and RUN_END)
ros2 topic echo /sysid/marker                           # segment events
ros2 topic echo /drive                                  # what the master actually sends to the VESC
ros2 topic hz /sysid/drive                              # should be the profile rate (100 Hz)
ros2 topic echo /master_error_code                      # master errors
```

Ctrl-C in the launch terminal also stops the run and closes the bag, but the abort and end markers are best effort (ROS may already be shutting down). Prefer `/sysid/stop`: the markers are then guaranteed, and `sysid_run.yaml` records the reason.

### 4.5 Recording

**The commander records each run automatically** (unless `record:=false`). It:

1. waits `discovery_wait_s` (1 s) for topic discovery;
2. **refuses the run** if a required topic (`/drive`, `/deadman_active`, `/tf`) is not published, since the recording could not be processed. Other missing topics only produce a warning: they are still recorded if they appear later;
3. starts `ros2 bag record` in a separate process, and holds the car stopped for `record_warmup_s` (2 s) while it comes up. If the recorder exits during that time (for example, MCAP plugin missing), the run is refused with the recorder's output;
4. only then allows the run to start;
5. during the run, stops the run if the recorder dies;
6. at the end (or on `/sysid/stop`, an error or Ctrl-C), waits 0.3 s so the last markers are recorded, then stops the recorder with SIGINT so that rosbag2 writes its metadata.

**Bag name** (test plan §1.4): `~/sysid_bags/YYYYMMDD_<surface>_<testID>_<variant>_<NN>`. The labels are sanitized (lowercase, spaces and underscores become `-`; the test ID keeps its case), and `NN` is the next free number for that prefix, starting at `01`. Example: `20261210_polished-concrete_T08_full-battery_03`.

**Bag folder content**:

| File | Content |
|---|---|
| `metadata.yaml`, `*.mcap` (or `*.db3`) | The rosbag2 recording |
| `profile.yaml` | Copy of the profile file that ran (its hash is in the markers and in `sysid_run.yaml`) |
| `sysid_run.yaml` | What produced the recording (below) |
| `recorder.log` | Output of `ros2 bag record` |

`sysid_run.yaml` is written when the run is ready, then updated when it ends:

```yaml
kind: sysid_commander
run_id: 20261210-143205
test_id: T08
profile: {name: T08_servo_steps, hash: b1bc85ee01ef, source: ..., description: ..., segments: 83, duration_s: 84.6}
surface: polished-concrete
variant: full-battery
note: ''
git_commit: 46ff38a1b2c3-dirty      # "-dirty": uncommitted changes in ~/arcus at recording time
parameters: {max_speed: 3.0, max_steering: 0.4, on_release: retry, deadman_timeout_s: 0.3}
storage: mcap
topics: [...]
missing_topics_at_start: [/sensors/servo_position_command]
start_time: '2026-12-10T14:32:05'
end_time: '2026-12-10T14:34:12'
outcome: {status: completed, reason: end of profile, segments_completed: 83, segments_aborted: 2}
recorder_exit_code: 0
```

`outcome.status` is `completed` (end of profile), `stopped` (`/sysid/stop`), `interrupted` (Ctrl-C or shutdown) or `failed` (with the error as `reason`).

**Recorded topics** (test plan §1.3):

```
/drive /sysid/drive /sysid/marker /deadman_active /node_error_code /master_error_code
/sensors/core /sensors/servo_position_command /imu/raw
/scan /pf/pose/odom /odometry/filtered /odom /tf /tf_static
```

- The VESC and IMU names are checked against `arcus-vesc`: `vesc_driver` publishes `/sensors/core`, `/sensors/servo_position_command` and the IMU of the VESC as `/imu/raw` (`sensor_msgs/Imu`, frame `ego_racecar/imu`); `vesc_to_odom` publishes `/odom`. If a topic is renamed, change `record_topics` in `config/commander.yaml`.
- MCAP storage needs its plugin: `sudo apt install ros-humble-rosbag2-storage-mcap` (it is also declared in `package.xml`, so `rosdep install` installs it). Otherwise use `storage:=sqlite3`.
- For identification, use `/drive` (the master's output) as the command signal, timed by its header stamp: the master stamps every `/drive` message with `now()` when it publishes it, in the frame `drive_frame_id` (`ego_racecar/base_link`).

#### `sysid_record` — record without the commander

For tests driven by something else (T13a laps with Pure Pursuit, T13b by hand, a session log of normal driving), `sysid_record` records with the same naming, topics and `sysid_run.yaml`. It does not need the commander. Stop it with Ctrl-C.

```bash
ros2 run arcus_sysid sysid_record --test TEST [--surface S] [--variant V] [--dir DIR] [--storage mcap|sqlite3]
    [--topics T ...] [--extra-topics T ...] [--note TEXT] [--git-repo DIR] [--dry-run]
# without ROS's Python environment for the package, from the arcus_sysid folder:
python3 -m arcus_sysid.recorder [same arguments]
```

| Argument | Default | Description |
|---|---|---|
| `--test TEST` | required | Test ID in the bag name, e.g. `T13a` |
| `--surface S` | `unknown-surface` | Surface label |
| `--variant V` | `default` | Variant label, e.g. `80pct` |
| `--dir DIR` | `~/sysid_bags` | Folder for the bags |
| `--storage` | `mcap` | rosbag2 storage plugin |
| `--topics T ...` | the 15 topics above | Replace the topic list |
| `--extra-topics T ...` | none | Add topics to the list |
| `--note TEXT` | `""` | Free text stored in `sysid_run.yaml` |
| `--git-repo DIR` | `~/arcus` | Repository whose commit is stored |
| `--dry-run` | | Print the bag path and the topics, record nothing |
| `-h`, `--help` | | Show the usage |

```bash
ros2 run arcus_sysid sysid_record --test T13a --surface polished-concrete --variant 80pct
ros2 run arcus_sysid sysid_record --test T13a --surface polished-concrete --variant 100pct --extra-topics /pure_pursuit/drive
ros2 run arcus_sysid sysid_record --test T13b --surface polished-concrete --dry-run
```

Its `sysid_run.yaml` has `kind: manual_recording`, the labels, note, topics, git commit, start and end times and the recorder's exit code. It exits with code 1 if `ros2 bag record` stops by itself.

### 4.6 Tests

```bash
cd ~/arcus/arcus_sysid
python3 -m pytest test          # 35 tests: profiles, run state machine, recorder, every shipped profile
python3 -m pytest test/test_runner.py                    # only the state machine tests
colcon test --packages-select arcus_sysid && colcon test-result --verbose    # through colcon
```

### 4.7 Offline use in Python

```python
from arcus_sysid.profiles import load_profile, resolve_profile_path

profile = load_profile(resolve_profile_path("T08_servo_steps"))
profile.validate(max_speed=3.0, max_steering=0.40)   # raises ProfileError if invalid
data = profile.sample()          # dict of lists: t, steering, speed, segment_index (profile rate)
seg = profile.segments[2]
seg.command(0.5)                 # (steering, speed) 0.5 s into segment 2
profile.total_duration, profile.distance(), profile.hash
```

---

## 5. How the commander drives the car

### 5.1 Topics

| Topic | Direction | Type | Content |
|---|---|---|---|
| `/sysid/drive` | out | `ackermann_msgs/AckermannDriveStamped` | Command at the profile rate (100 Hz), stamped at publication, `frame_id: ego_racecar/base_link`. Published in every state, including zeros while waiting. |
| `/node_error_code` | out | `arcus_msgs/ErrorCode` | Heartbeat: source `SYSID`, code `OK`, every 50 ms |
| `/sysid/marker` | out | `arcus_msgs/SysidMarker` | Run and segment events (§7) |
| `/deadman_active` | in | `std_msgs/Bool` | Dead-man button from `drive_controller` |
| `/sysid/stop` | service | `std_srvs/Trigger` | Abort the run |

### 5.2 Arbitration in `arcus_master`

The master treats the commander as a source like the others: a drive message (or a heartbeat) marks it online, and it goes offline when nothing arrives for `node_online_timeout_ms` (70 ms in the configuration). **While the commander is online, it has the car**, with this precedence:

| Situation | Who drives |
|---|---|
| Dead-man released | The master's emergency command (unchanged) |
| Safety node's time-to-collision brake engaged | Emergency brake |
| A gamepad stick or trigger is moved | Gamepad (manual override) |
| Otherwise | **SYSID** |

Two differences with the other sources, both deliberate:

- **SYSID ignores the autonomous-driving logic**: Pure Pursuit recovery, forced algorithms from `track_zone_manager`, the trajectory-risk and localization-loss checks. Those were designed for racing and could hand the car to Pure Pursuit in the middle of an open-loop maneuver.
- **A zero command counts.** For the other sources, speed 0 with steering 0 means "nothing to say" and the master moves on to the next source. For SYSID it is a real command: steering steps from standstill, and holding the car still during pauses.

The master forwards each command as soon as it arrives (it does not resample). It now also publishes as soon as the dead-man state changes, instead of waiting for the next message from another source.

### 5.3 Handing the car back

When the commander exits, the master considers it offline 70 ms later and resumes its normal logic. **If Pure Pursuit or disparity is running and the dead-man button is still held, the car drives off with them.** Do not run them during a sysid session.

---

## 6. Run logic (`runner.py`)

| State | Command | Leaves when |
|---|---|---|
| `ARMED` (at start) | 0, 0 | The dead-man button is pressed **after having been released** → `RUN_START`, `SEGMENT_START` of the first segment |
| `RUNNING` | The segment's command | The segment ends → `SEGMENT_END`, then the next segment, a pause (`pause_after`) or the end of the run (`RUN_END`). The button is released → `SEGMENT_ABORT`, then `WAITING` |
| `WAITING` | 0, 0 | The button is pressed after a release → `SEGMENT_START` of the next segment (or of the aborted one, with `on_release: retry`) |
| `DONE` | 0, 0 | — (the node holds zero for `stop_hold_s`, then exits) |

- **Fresh press**: a button already held at launch, or held through a planned pause, does not start anything. Release it, then press. After an abort, the button is already released, so the next press resumes immediately.
- **Retry or skip**: an aborted segment's data is unusable, so by default it is replayed from its start.
- **No drift**: each segment starts at the previous one's start plus its planned duration, not at the tick time. A late tick ends every segment it skipped over, in order, and still stops at pauses.
- **Stale dead-man**: `drive_controller` only publishes `/deadman_active` with gamepad messages. A value older than `deadman_timeout_s` (0.3 s) counts as released, so a disconnected gamepad stops the run. If your joy node does not repeat messages while a button is held, check this value on the car.

---

## 7. Markers (`arcus_msgs/SysidMarker`)

| Field | Content |
|---|---|
| `header` | Publication time |
| `event` | `RUN_START` (0), `SEGMENT_START` (1), `SEGMENT_END` (2), `SEGMENT_ABORT` (3), `RUN_END` (4) |
| `test_id` | e.g. `T08` |
| `profile_name` | File name without `.yaml` |
| `profile_hash` | First 12 hex characters of the profile file's SHA-256: identifies exactly which version ran |
| `run_id` | Launch time, e.g. `20261210-143205` |
| `segment_index` | Position in the expanded profile; −1 for run events |
| `segment_name` | e.g. `left_0.2_circle` (names can repeat; the index cannot) |
| `segment_duration` | Planned duration (s) |
| `params_json` | The expanded segment: both signals with every parameter, `pause_after`, loop variables |

A segment is usable when it has a `SEGMENT_START` and a `SEGMENT_END` with no `SEGMENT_ABORT` in between. `params_json` makes the marker self-contained: the processing does not need the YAML file.

---

## 8. Profile format

One YAML file per test in `arcus_sysid/profiles/`.

```yaml
test_id: T08                         # required
description: free text
rate_hz: 100                         # publication rate, 10 to 1000 (default 100)
vehicle: {wheelbase: 0.325}          # only needed for durations in laps
limits: {max_speed: 1.5, max_steering: 0.30}   # optional; checked together with the node's hard limits
segments:
  - name: accelerate
    duration: {accel: 1.0}
    speed: {type: ramp, start: 0.0, end: 1.2}
    steering: 0.0
  - for: {name: a, values: [0.05, 0.15]}
    pause_after_each: true
    segments:
      - repeat: 5
        segments:
          - {name: "plus_$a", duration: 1.0, steering: "$a"}     # speed omitted: holds 1.2
          - {name: "minus_$a", duration: 1.0, steering: "-$a"}
      - {name: "stop_$a", duration: {accel: 1.0}, speed: {type: ramp, start: 1.2, end: 0.0}}
```

### 8.1 Segment fields

| Field | Required | Description |
|---|---|---|
| `name` | no | Free text; `$var` is replaced by the loop variable's value. Default `segment_<n>` |
| `duration` | yes | Seconds, or a derived duration (§8.3) |
| `steering` | no | Signal in rad (§8.2); omitted = holds the previous value |
| `speed` | no | Signal in m/s; omitted = holds the previous value |
| `pause_after` | no | `true`: stop and wait for a release-and-press after this segment |

### 8.2 Signals

| Form | Meaning |
|---|---|
| `0.2`, `"$a"`, `"-$a"` | Constant (variables come from enclosing `for` / `repeat` blocks) |
| `hold`, or field omitted | The previous segment's final value (0 for the first segment) |
| `{type: const, value}` | Constant |
| `{type: ramp, start, end}` | Linear from `start` to `end` over the segment |
| `{type: sine, amplitude, freq_hz, offset: 0, phase_deg: 0}` | offset + amplitude · sin(2π·f·t + phase) |
| `{type: chirp, amplitude, f0_hz, f1_hz, offset: 0, method: linear}` | Frequency sweep from `f0_hz` to `f1_hz`, starting at zero phase. `linear`: frequency rises linearly. `log`: frequency rises geometrically (equal time per octave). |

Every numeric field can also be `"$var"` or `"-$var"`. Unknown or missing fields are errors, so a typo cannot silently fall back to a default.

### 8.3 Derived durations

| Form | Duration | Requires |
|---|---|---|
| `2.5` | 2.5 s | — |
| `{accel: a}` | \|speed change\| / a | A speed ramp |
| `{distance: d}` | d / mean speed | A constant or ramp speed above 0 |
| `{laps: n}` | n · 2πR / speed, with R = wheelbase / tan\|δ\| (kinematic radius at the rear axle) | Constant non-zero steering, constant speed, `vehicle.wheelbase` |

### 8.4 Blocks

| Block | Effect |
|---|---|
| `repeat: n` + `segments` | Plays its segments n times; `$rep` = 1, 2, … n |
| `for: {name: x, values: [...]}` + `segments` | Plays its segments once per value, with `$x` set |
| `pause_after_each: true` (on either block) | Pause after the last segment of each iteration |

Blocks can be nested.

### 8.5 Checks (the node refuses the profile, and `sysid_profile` exits with code 1)

- a negative speed (reverse is not supported);
- a speed or steering beyond the tighter of the profile's `limits` and the node's `max_speed` / `max_steering` (bounds are computed exactly, including sine and chirp peaks);
- **a `pause_after` segment, or the last segment, that does not end at speed 0**: at a pause or at the end the node commands zero, and without a ramp-down the VESC would brake hard;
- malformed YAML, unknown keys, missing fields, undefined variables, non-positive durations or frequencies.

The hash covers the whole file, comments included: any edit changes it.

---

## 9. Shipped profiles

Run `sysid_profile <name>` for the full list of segments. Check the distance against the test area and remove the steps that do not fit (each file's header says which).

| Profile | Test | Content | Duration / distance | Launch with |
|---|---|---|---|---|
| `T00_commander_check` | T00 step 6 | **On a stand, wheels off the ground**: steering ±0.2, speed 1 and 2 m/s, 5 s chirp, spin down. Compare `/sysid/drive`, `/drive` and the VESC topics. | 12 s | default |
| `T05_steering_offset` | T05 | 4 passes: 1 m/s, 5 m straight, zero steering. Turn the car around during the pauses (2 passes per direction). | 28 s / 24 m | default |
| `T06_steering_table` | T06 | δ = 0.36 → 0.04 rad, left and right: 1.75-lap circles at 0.6 m/s (keeps a_y < 0.5 m/s² at full lock). Uses `wheelbase: 0.325`: update it after T01. 0.04 rad is a 16 m circle. | 15 min / 514 m | default |
| `T07_speed_gain` | T07 | 1 → 6 m/s, 3 passes each: accelerate at 2 m/s², 10 m measured, brake at 3 m/s². 6 m/s needs about 25 m of straight. | 2 min / 294 m | `max_speed:=6.0` |
| `T08_servo_steps` | T08 | At 1.2 m/s: 5 cycles of +a, 0, −a, 0 (1 s each) for a = 0.05, 0.15, 0.30 rad, then 5 reversals −0.3 ↔ +0.3. One pause per block. | 85 s / 96 m | default |
| `T09_speed_loop` | T09 | Pass 1: 1 → 3 → 5 m/s; pass 2: 5 → 2 → 4 m/s; 1.5 s per step. Run at full and at half battery. | 14 s / 40 m | `max_speed:=5.0` |
| `T12_steering_chirp` | T12 | 3 times: 2 m/s, linear chirp 0.1 rad from 0.5 to 4 Hz over 15 s. Speed steps: reuse T09. | 55 s / 103 m | default |

---

## 10. Not in this version

Planned next:

- a ROS 2 action to start runs and follow their progress (today: one launch per profile; stop with the service or Ctrl-C);
- automatic aborts: geofence on the particle filter pose, slip, localization score. **T10, T13b and T14 should wait for these**;
- heading hold on straight-line tests;
- a step-by-step gamepad mode (today: `pause_after` with release-and-press).
