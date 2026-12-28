# arcus-3D

Code shared by the real Arcus 3D car (*arcus-onboard*) and the simulation (*arcus-simulation*). Both run the same packages, so what works in the sim runs on the car unchanged. To set it up and run it in the sim, see [Transition to 3D](../setup_up.md#3-transition-to-3d).

| Package | What it does |
| --- | --- |
| `arcus_description` | Robot model (URDF) of the car and its `robot_state_publisher` launch. |
| `arcus_localization` | EKF (`odom -> base_link`) and RTAB-Map on the ZED X (`map -> odom`). |
| `arcus_master` | Chooses which `/drive` source reaches the car (priority, deadman, heartbeat). |
| `drive_controller` | Joystick driving (`/controller/drive`, deadman). |
| `pure_pursuit` | Waypoint following (`/pure_pursuit/drive`). |
| `arcus_msgs` | Messages and services. |

## Robot model (`arcus_description`)

One robot model for the car and the sim: both load it through `launch/description.launch.py`, so they publish the same frames.

```
base_link            rear axle centre, at wheel-centre height (x forward, z up)
├── chassis          steering, suspension and wheel links (urdf/car.urdf, generated from the sim)
├── imu_link         VESC IMU
├── zed_camera_link  ZED X (zed_description); its camera frames hang below it
└── ext_imu_link     optional external IMU (external_imu:=true)
```

Everything is fixed except the wheels, steering and suspension, which follow `/joint_states` (published by the sim bridge in the sim, and by `arcus_onboard_bringup`'s `joint_state_estimator` on the car).

Not in the model, because the sensor drivers publish them:
- `zed_left_camera_frame -> zed_imu_link`: the ZED's factory calibration.
- `base_link -> laser`: in the sim only.
- `odom -> base_link` and `map -> odom`: they come from localization (see below).

### Sensor mounts

The mounts in `arcus.urdf.xacro` come from the sites of the sim's car model (`roboracer_sim` `models/vehicle.xml`). **Measure them on the real car, change them in the xacro, then in `vehicle.xml`**, so the sim follows.

The ZED X needs care: `zed_camera_link` is the 1/4" mounting thread under the housing, not the lens midpoint. The sim's `zed` camera is the lens midpoint, which is `optical_offset_x` (0.0122 m) ahead of the thread and half the housing height (0.016 m) above it (values from `zed_macro.urdf.xacro`). The xacro subtracts these offsets.

The external IMU's pose is a placeholder: pass the measured mount with `external_imu_xyz` / `external_imu_rpy`.

```bash
ros2 launch arcus_description description.launch.py
ros2 launch arcus_description description.launch.py external_imu:=true external_imu_xyz:="0.1 0 0.06"
```

### `ignore_timestamp`

`robot_state_publisher` throttles the joint TFs to `publish_frequency` (20 Hz by default; even at 500 Hz it still drops about a third of them). When `/joint_states` and `odom -> base_link` come faster (50 Hz in the sim), RViz draws the wheels from an older `base_link` pose and they trail the car. With `ignore_timestamp:=true`, it publishes on every `/joint_states` message. The sim passes `true`; the car keeps the default.

### Regenerating the car URDF

`urdf/car.urdf` and `meshes/car/` are generated from the sim's MuJoCo car (`vehicle.xml`). After the car model changes in arcus-simulation, run (it runs the exporter in the sim's Docker image):

```bash
./arcus_description/scripts/regenerate_car_urdf.sh [path/to/arcus-simulation]
```

## Localization (`arcus_localization`)

The same launch runs on the car (included by `arcus_onboard_bringup`) and in the sim (included by `roboracer_bridge`'s `rtabmap_sim.launch.py`).

| Node | Inputs | Publishes |
| --- | --- | --- |
| EKF (`robot_localization`) | wheel odom + car IMU + ZED orientation | `odom -> base_link`, `/odometry/filtered` |
| RTAB-Map (ZED RGB-D) | `/odometry/filtered` + RGB-D + ZED IMU | `map -> odom`, `/rtabmap/*` |

**Frame ownership**: each transform has exactly one publisher, and both stacks must respect it.

| Transform | Owner | Turned off elsewhere |
| --- | --- | --- |
| `map -> odom` | RTAB-Map | ZED wrapper / sim bridge: `pos_tracking.publish_map_tf false` |
| `odom -> base_link` | the EKF | ZED: `publish_tf false`; `vesc_to_odom` / sim bridge: TF off |
| `base_link -> ...` | `robot_state_publisher` with `arcus_description` | |

```bash
ros2 launch arcus_localization localization.launch.py
ros2 launch arcus_localization localization.launch.py localization:=true   # reuse the saved map
ros2 launch arcus_localization localization.launch.py slam:=false          # EKF only, no map frame
```

Topics are in `config/ekf.yaml`; a launch argument (`wheel_odom_topic`, `imu_topic`, `zed_prefix`) replaces one only when given. `use_sim_time`, `database_path` and the localization switches (`Mem/IncrementalMemory`, `Mem/InitWMWithAllNodes`) are set by the launch file because they follow launch arguments. When mapping, RTAB-Map starts with `-d`, which deletes the database, so every mapping run starts a new map.

### RTAB-Map parameters (`config/rtabmap.yaml`)

`/**` applies to both nodes: `rtabmap` and `rtabmap_viz` must agree on frames and topics. There are two kinds of parameters:
- ROS wrapper parameters (lowercase, typed): what to subscribe to, frames, syncing.
- RTAB-Map library parameters (`Group/Name`): **always strings**, even numbers and booleans. Full list with defaults: `ros2 run rtabmap_slam rtabmap --params`.

The input topics are remappings, not parameters, so they are in the launch file: `odom` -> `/odometry/filtered`, `rgb/image` -> `/zed/zed_node/rgb/color/rect/image`, `rgb/camera_info` -> `.../rgb/color/rect/camera_info`, `depth/image` -> `/zed/zed_node/depth/depth_registered`, `imu` -> `/zed/zed_node/imu/data`.

| Parameter | Value | Meaning |
| --- | --- | --- |
| `approx_sync` | `true` | Odom, image and depth stamps differ slightly: match the closest. |
| `sync_queue_size` | 30 | Messages kept per topic while looking for a match. |
| `topic_queue_size` | 10 | Subscriber queue per topic. |
| `wait_for_transform` | 0.2 s | Wait for TF (`base_link` <-> camera) before dropping a frame. |
| `RGBD/OptimizeMaxError` | 3.0 | Rejects a loop closure if it makes some link's error exceed this many standard deviations after optimization (a wrong match would bend the whole graph). |
| `Optimizer/GravitySigma` | 0.3 rad | Uses the IMU's gravity direction as a constraint on roll and pitch. Smaller = trust the IMU more, 0 disables it. Needs an orientation in the IMU message. |
| `Reg/Strategy` | 0 | Loop closure registration: 0 = visual (features), 1 = ICP (geometry, needs a scan or cloud), 2 = visual then ICP. |
| `Vis/MinInliers` | 15 | Minimum feature matches surviving RANSAC for a loop closure. Lower = more closures, but more wrong ones; the rendered sim tracks have little texture. |
| `RGBD/LinearUpdate`, `RGBD/AngularUpdate` | 0.1 m, 0.1 rad | A node is added to the map only after moving or turning this much. Smaller = denser map and more loop-closure candidates, but more CPU and memory. |

## `arcus_master`

The lowest `priority` value wins; it is set per source in `config/master_node.yaml` (controller 0, pure pursuit 1). A source is used only while its heartbeat (`/node_error_code`) is fresh and its command is non-zero. With `deadman_required` (default `true`), nothing is forwarded unless the deadman is held; with no source active, the master publishes a zero command on `/drive` at 50 Hz.

## Sim waypoints

`scripts/export_sim_waypoints.py` exports a roboracer_sim track's reference line as an `x,y,z` CSV in the sim world frame. Run it with the sim's Python, in the sim container:

```bash
cd /sim_ws/src/roboracer_sim && .venv/bin/python /sim_ws/src/arcus/scripts/export_sim_waypoints.py red_bull_ring /sim_ws/red_bull_ring.csv
```
