# roboracer_bridge: design notes

How the ROS 2 bridge for RoboRacer Sim works inside, and why. For launch arguments, topics and how to use it, see `sim_ws/src/roboracer_bridge/README.md` in arcus-simulation and [Transition to 3D](../setup_up.md#3-transition-to-3d).

## Two processes

```mermaid
flowchart LR
    SIM["sim_worker.py<br/>(uv, Python 3.13)<br/>roboracer_sim + MuJoCo + viewer"] -- "frames (TCP)" --> NODE["bridge_node.py<br/>(ROS, Python 3.12)<br/>rclpy"]
    NODE -- "commands (TCP)" --> SIM
```

RoboRacer Sim needs Python 3.13 (its uv environment), and ROS Jazzy's rclpy runs on the system Python 3.12, so they cannot share a process. `sim_worker.py` runs the sim, optionally with the live 3D browser viewer (port 8766), and streams state, IMU, lidar, camera frames, joint states and telemetry to `bridge_node.py` over a local TCP socket (port 18765). Commands go back the other way.

`protocol.py` holds the framing and coordinate math shared by both. It uses only the standard library and NumPy, so both Pythons can import it:
- frames: a length-prefixed JSON header followed by raw binary buffers;
- commands: newline-delimited JSON;
- quaternions: MuJoCo is `(w, x, y, z)`, ROS is `(x, y, z, w)`.

`/cmd_vel` (when enabled) is converted to Ackermann with the bicycle model.

## Startup

- **JAX cache.** The sim compiles its physics with JAX. Compiled programs are saved in `~/.cache/roboracer_sim/jax` (the `roboracer_cache` Docker volume), so only the first launch per track and settings compiles (about 60 s). The step is compiled before the worker reports "ready" (otherwise its first call stalls the first frame); placement (`/initialpose`) compiles in the background so it doesn't delay startup.
- **EGL.** MuJoCo locks its GL backend on first import; the worker defaults to headless EGL so Docker/X11 forwarding never triggers a fatal GLX `BadAccess`.

## Frames and sensor mounts

- **`base_link` is the `base_link` site of `vehicle.xml`** (rear axle), not the chassis origin (the free joint). The worker composes the chassis pose with the site offset, and velocities are those of the `base_link` point (`v + w x r`, in `base_link` axes), so the lateral speed stays near zero in a turn, the usual Ackermann reference for pure pursuit.
- **The accelerometer** reports the chassis origin's motion (no lever arm), in `base_link` axes.
- **`vehicle.xml` is the only source of sensor mounts.** The worker reads the sensor sites from the compiled model and sends them with the first frame; the bridge publishes the static TFs then. The sim's 2D lidar is cast from `LidarConfig`'s mount (forward and up in the chassis frame, no sideways offset or tilt), so the worker reads the `lidar` site to set it.
- **Camera axes.** MuJoCo cameras look along -z with x right and y up. ROS body frame: x forward (-z_cam), y left (-x_cam), z up (y_cam). Optical frames: +z forward, +x right, +y down.
- **With arcus-3D's `arcus_description`**, `robot_state_publisher` owns `base_link -> imu_link` and the camera mount, so the bridge doesn't publish them (`mounts_from_description`).

## Who publishes which transform

Each transform must have one publisher. The bridge adapts to what else is running:

| Setup | `map -> odom` | `odom -> base_link` |
| --- | --- | --- |
| ZED mode, no robot model (camera-rooted, like the ZED wrapper's default) | the ZED emulation | the ZED (`odom -> zed_camera_link`, robot hangs below the camera) |
| `arcus_description`, no localization | the bridge, **fixed** (`publish_map_tf`) | the bridge, from `/odom` |
| `rtabmap_sim.launch.py` (arcus_localization) | RTAB-Map | the EKF |

With `arcus_description`, the camera hangs below `base_link`, so the ZED cannot own `odom -> camera_link` or `map -> odom`: the launch file turns both off.

**Fixed `map -> odom`** (`publish_map_tf`, on by default with `arcus_description` while the bridge owns `odom -> base_link`): `/odom` starts at (and re-syncs to, after a reset or placement) the true pose in sim world coordinates, so `odom` is the sim world. `map -> odom` is then the constant `map_T_world`: identity without the ZED; with it, `map` starts at the first camera pose, so it waits for that frame. Nothing corrects the odometry: with `sensor_noise:=true`, `map -> base_link` drifts like `/odom`, as on the car without localization.

**ZED odometry frame** (`odom_in_world`): the ZED's own odometry starts at the first camera pose. When the bridge owns `odom -> base_link`, `odom` is the sim world, so the bridge expresses `~/odom` and `path_odom` in the sim world too. Otherwise RViz draws `path_odom` away from the car by the car's starting pose. The EKF only uses the ZED odometry's orientation differentially, so this doesn't affect it.

**`robot_state_publisher`** runs with `ignore_timestamp: true` in the sim; see [arcus-3D](../arcus-3d/arcus-3d.md#ignore_timestamp).

## Sensor imperfections (`sensor_model.py`)

The sim hands the bridge exact state. `sensor_model.py` degrades it like the car's sensors, so localization and control are tested against realistic inputs. It uses only the standard library and NumPy, so it is testable without ROS. `/ground_truth/odom` always stays exact.

- **`OdomDriftModel`** dead-reckons a planar pose from noisy, mis-scaled wheel speed and a biased yaw rate, like VESC wheel odometry: the error grows with distance driven. Height, roll and pitch stay true. Below 0.02 m/s (true speed, `STANDSTILL_SPEED`) the wheels read zero. A true-pose jump bigger than 0.5 m in one frame (`TELEPORT_DISTANCE`) is a teleport (reset, placement, restart): the estimate re-syncs to the truth.
- **`ImuNoiseModel`** adds white noise and a constant per-run bias to the gyro and accelerometer. The reported orientation keeps the true roll and pitch (gravity keeps them observable) but its heading drifts with the gyro's z bias, like an IMU's integrated yaw; the drift resets on a teleport.
- **`DelayLine`** runs callbacks `delay` seconds after they're scheduled, in order, on one worker thread (inline when the delay is 0, so a disabled delay costs nothing). It models command latency (`cmd_delay_sec`, `/drive` -> sim) and sensor latency (`sensor_delay_sec`, capture -> ROS message, still stamped at capture). Latency is in wall-time seconds.

Noise parameters in `config/bridge_params.yaml`:

| Parameter | Default | Unit |
| --- | --- | --- |
| `noise_seed` | 0 | same seed = same IMU biases every run; -1 = random |
| `odom_linear_noise_std` | 0.05 | m/s, white noise on body-frame speed |
| `odom_speed_scale_error` | 0.03 | fraction (0.03 reads 3 % fast: wheel radius error) |
| `odom_yaw_rate_noise_std` | 0.02 | rad/s |
| `odom_yaw_rate_bias` | 0.005 | rad/s, constant (heading drift) |
| `imu_gyro_noise_std` / `imu_gyro_bias_std` | 0.005 / 0.002 | rad/s, white noise / std of the per-run bias, per axis |
| `imu_accel_noise_std` / `imu_accel_bias_std` | 0.05 / 0.05 | m/s², same |
| `imu_orientation_noise_std` | 0.002 | rad, on the reported heading |
| `zed_vio_*` | smaller | the ZED's own VIO drift (guessed, smaller than wheel odometry) |

## ZED X emulation (`zed_model.py`, `zed_publisher.py`)

Topic names, encodings, frame IDs and QoS follow [stereolabs/zed-ros2-wrapper](https://github.com/stereolabs/zed-ros2-wrapper) (`zed_components`), with defaults from its `common_stereo.yaml` and `zedx.yaml`; geometry from `zed-ros2-description` (`zed_macro.urdf.xacro`, model `zedx`). `zed_model.py` is the ROS-free part (frames, intrinsics, clouds, poses), `zed_publisher.py` turns it into messages.

- **Images** are rectified pinhole views: `plumb_bob` with five zero coefficients, identity R, right `P[3] = -fx * baseline` (12 cm). MuJoCo pinhole: square pixels, principal point at the image centre. The wrapper advertises both `<prefix>/camera_info` and `<prefix>/image/camera_info`.
- **Stereo.** The model's `zed` camera is the lens midpoint; each eye moves it half a baseline along its own right axis. Parallel optical axes, same intrinsics for both eyes.
- **Depth** is `32FC1` metres along the optical axis: `+inf` beyond `max_depth` (the sky too), `-inf` below `min_depth`, NaN = no measurement.
- **Point clouds** use ROS axes (x forward, y left, z up) in `zed_left_camera_frame`, fields `x, y, z, rgb` (FLOAT32, 16-byte points); `rgb` holds the B, G, R, A bytes (the SDK's XYZBGRA layout). Organized, `is_dense = false`, invalid points NaN. Sizes follow `point_cloud_res` (`COMPACT` 448x256, `REDUCED` 224x128, `PUB` = image size).
- **IMU** frame is aligned with the camera (`zed_imu_link`, lever arm ignored); orientation is in the gravity-aligned map frame, like the ZED's fused IMU pose. Published at the sim control rate (50 Hz), not 200 Hz. The real wrapper reads `left camera -> IMU` from factory calibration; the sim puts the IMU at the camera centre.
- **Poses** follow the ZED positional tracking: `map` starts at the first camera pose, gravity aligned (`initial_base_pose = 0`). `pose` is exact (it stands in for area memory and loop closure); `odom` is the VIO pose, equal to `pose` unless noise is on. `map -> odom` ties them.
- **Rendering cost.** Each of left, right and depth is one render pass; a stream that is turned off (`zed_publish_*`) is not rendered at all. The point cloud needs the left depth and the left image (its colours). Every camera tick is announced even with no views, because pose, odom and TF publish per grab. Camera frames advance by whole periods so the average rate is `zed_fps` even when the period is not a multiple of the control step (15 Hz on 50 Hz steps).
- **Props** (cones, trees, barriers placed in the map editor) exist in the physics only as static collision boxes in geom group 3, which MuJoCo hides by default. The cameras show every static world geom that collides (like the sim's own depth camera), while the car's collision geoms stay hidden so they don't cover the lens; the meshes are only drawn in the browser viewer. Adding props rebuilds the physics: the worker rewraps the step function and reopens the cameras on the new model.
- **Not emulated:** `image_transport` variants (compressed, theora), raw/gray images, disparity, confidence, `depth_info`, object detection, spatial mapping and services. `zed_msgs` is optional (`ros-$ROS_DISTRO-zed-msgs`).

## Car URDF export (`urdf_export.py`)

Without arcus-3D's `arcus_description`, the bridge exports a URDF from the sim's car (it runs in the sim's uv environment):

```bash
uv run --directory <roboracer_sim> python urdf_export.py --out-dir DIR
```

- Meshes are written from the **compiled** model: MuJoCo re-centres every mesh at compile time and moves the geom to compensate, so the original STL files would sit in the wrong place.
- Links follow the MuJoCo bodies under `chassis`. The root `base_link` is the `base_link` site (rear axle); the chassis body hangs off it as link `chassis` through a fixed joint. Each link frame sits at its body's joint pivot (URDF joints rotate about the child link origin).
- Joint names are the MuJoCo joint names, the same ones on `/joint_states`, so `robot_state_publisher` animates steering, suspension and wheel spin.
- `mesh_uri` (e.g. `package://arcus_description/meshes/car`) replaces the absolute `file://` paths, for a URDF that is committed and shared (this is how arcus-3D's `car.urdf` is made).

## RTAB-Map in the sim (`rtabmap_sim.launch.py`)

Starts the sim and bridge in ZED mode, then arcus-3D's `arcus_localization`, the same launch the car runs. Without `arcus_localization` installed, an older setup runs instead: RTAB-Map on the emulated ZED VIO (`odom -> zed_camera_link`). Sensor noise is on by default, so the odometry drifts and loop closure has something to correct. Bridge launch arguments given on the command line reach the included launch as is, so they are not redeclared (an empty default there would override the bridge's own default).
