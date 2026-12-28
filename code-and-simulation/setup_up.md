
# SETTING UP THE ENVIRONNEMENT 

***IMPORTANT: THIS DOCUMENTATION IS A WORK IN PROGRESS. IF YOU SEE ANY ERRORS, UNCLEAR STEPS OR OUTDATED INFO, PLEASE NOTICE US OR UPDATE IT***

Before you start setting up, it's important that your **UBUNTU 22.04** set up is done.
 
First of all, it is important to note that we do **virtual AND real-life racing**. Therefore, distinct setup-up are needed for each and you might want to only set-up the environment that you're going to work with.
They are **4 main repositories** being used in the project. One is for virtual racing : *Autodrive_roboracer_ws*. The three other are used for real-life racing: *sim_ws*, *ARCUS* and *VESC*.

# 1. Virtual racing
Our team is not ready yet to compete in virtual roboracer competitions. The setup is still a work in progress and documentation will come soon.
# 2. Real-life racing
For real-life racing,they are 3 important repository that you will find in the **Robotiques_udes github**. Don't worry, the documentation will walk you through the setup step by step.
## Overview 
The workflow to code the car for real-life racing revolves around 3 important aspects:
- **Development**
- **Simulation**
- **Uploading the code in the car**  

Our team decided to use docker to make life easier for everyone. A docker is a containerized environment on your host machine that has it's own set of dependencies.
## 2.2 Cloning the ARCUS repo
The ARCUS repo, that you can find in the [**Robotiques_udes github**](https://github.com/robotique-udes), is the team's repo with all of our ROS2 packages. This is the core of our codebase, and chances are this is where you'll be coding the most.
- Make sure you're in your home directory:
```bash
cd ~
```
- Clone the **arcus** repo (**you'll need to setup an [SSH-key](https://github.com/Zach3292/NotesDeCours/blob/main/Connaissance%20autre/Github/Tutoriel%20Github-Git.md#synchronisation-avec-github)**):
```bash 
git clone git@github.com:robotique-udes/arcus.git
```

## 2.3 Setting up the sim_ws
Now that you have our ROS2 codebase on your host machine, you'll need the simulation workspace, allowing you to quickly test you're code in the f1tenth_gym, a custom tools built for f1tenth (now roboracer), on top of RViz.
- Make sure you're in your home directory:
```bash
cd ~
```
- Clone the **arcus-simulation** repo (**you'll need to setup an [SSH-key](https://github.com/Zach3292/NotesDeCours/blob/main/Connaissance%20autre/Github/Tutoriel%20Github-Git.md#synchronisation-avec-github)**):
```bash 
git clone git@github.com:robotique-udes/arcus-simulation.git
```

- Notice what's in sim_ws:
```
sim_ws/
├── docker-compose.yml
├── Dockerfile
└── src/
    ├── f1tenth_gym/
    ├── f1tenth_gym_ros/
    └── scripts/
```
1. The *Dockerfile* and the *docker-compose.yml* are the two files that will create the docker environnement. 
2. Their is also a src/ folder, whith *f1tenth_gym* and *f1tenth_gym_ros*. Think of the *f1tenth_gym* as the "simulation software". However, the f1tenth_gym_ros is essential to "bridge" our ROS2 package (in ARCUS) to the gym (allow "communication" between the simulation gym and our ROS2 node).
3. The scripts/ folder holds a couple of useful scripts, like the entrypoint script automating a couple of things for you everytime you build the *arcus* docker

## 2.3 Modifying your .bashrc
The *.bashrc* file is a **shell configuration file**. Everytime you open a terminal, a bash session starts, executing the *.bashrc*. You'll need to add a couple of macros and functions in your .bahsrc to work efficiently.

- Open the .bashrc with the gedit editor (simplest editor)
```bash
gedit ~/.bashrc
```
- At the top of the file, copy:
```
# Additions
# arcus-simulation: arcus-* = 3D stack (arcus-3D, container arcus-3d), arcus2d-* = 2D stack (arcus, container arcus)
alias arcus-build='xhost +local:docker && cd ~/arcus-simulation/sim_ws && docker compose build arcus-3d'
alias arcus-up='cd ~/arcus-simulation/sim_ws && docker compose up -d arcus-3d && xhost +local:docker'
alias arcus-down='cd ~/arcus-simulation/sim_ws && docker compose down arcus-3d'
alias arcus-bash='docker exec -it arcus-3d bash'
alias arcus2d-build='xhost +local:docker && cd ~/arcus-simulation/sim_ws && docker compose build arcus'
alias arcus2d-up='cd ~/arcus-simulation/sim_ws && docker compose up -d arcus && xhost +local:docker'
alias arcus2d-down='cd ~/arcus-simulation/sim_ws && docker compose down arcus'
alias arcus2d-bash='docker exec -it arcus bash'
alias arcus-nuke='docker system prune -a --volumes'
alias arcus-space='docker system df'
alias arcus-list='docker ps'
```
- Here's an important overview of what each macros and function mean:
There are two sim containers, from the same docker image: *arcus-3d* runs the 3D stack (the **arcus-3D** repo) and *arcus* runs the 2D stack (the **arcus** repo). The *arcus-* aliases are for the 3D container, the *arcus2d-* aliases do the same for the 2D one. Run one container at a time.

1. *arcus-build* (*arcus2d-build*) : this command will build the docker image (the same image for both containers).
2. *arcus-up* (*arcus2d-up*) : this command starts the *arcus-3d* (*arcus*) docker.
3. *arcus-down* (*arcus2d-down*) : this command stops and removes the *arcus-3d* (*arcus*) docker. Its ROS2 build is inside it, so run colcon build again after the next *up*.
4. *arcus-bash* (*arcus2d-bash*) : this command allows you to start a bash session in the *arcus-3d* (*arcus*) docker container. In other words, the docker container is isolated from your host machine. Therefore, you can't access or do anything in the container from your host terminal... You need to open the docker's terminal, with arcus-bash.
5. *arcus-space* : this will give you a summary of the space being taken on your host machine by the docker images.
6. *arcus-nuke* : this command destroys every docker image. It can be pretty useful if you have plenty of docker images on your host machine taking a lot of space (check using arcus-space)
7. *arcus-list* : this command will give you the list of the dockers running on your host machine.
8. b : this function handles the building of all the ROS2 packages using *colcon build*. **IMPORTANT: You can run it from anywhere on your HOST terminal. Meaning you can't use the 'b' command from a docker bash session. The function handles it by going in the docker itself.**

IMPORTANT: Recently, our team had to change DDS implementation from Fast DDS to Cyclone DDS. However, Cyclone DDS may have more trouble getting the right network interface, so you need to specify it manually.

First, you'll need to find the name of the network interface being used to handle ROS2 communications (via DDS). To do so:
```bash
ip a
```
You should then have a list of all of your network interfaces. Get the name of the one being used for ROS2 (ex: wlp0s20f3).
Then,  add and set the correct variable in your bashrc:
```bash
sudo gedit ~/.bashrc
```
Copy the following line under the ROS_DOMAIN_ID variable (with your network interface name):
```bash
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="YOUR NETWORK INTERFACE NAME"/></Interfaces></General></Domain></CycloneDDS>'
```

## 2.3 Building and running the docker
 First, you'll need to install docker and related packages: 
 - Installation: https://docs.docker.com/engine/install/ubuntu/
 Docker also needs root-level access.
- Add docker group:
```bash
sudo groupadd docker
```
- Join group:
```bash
sudo usermod -aG docker $USER
```
- Reboot your computer:
```bash
reboot
```
- Ensure that it worked:
```bash
groups
```
You should see docker in the groups !
- Give permission to the entrypoint.sh script:
```bash
chmod +x ~/arcus-simulation/sim_ws/src/scripts/entrypoint.sh
```
- Build the docker container:
```bash
arcus-build
```
(it may take a while, especially the first time, don't worry)
- Start the docker container:
```bash
arcus-up
```
- Check to make sure that the docker is running:
```bash
arcus-list
```

You should see a docker named *arcus* in the list !

**IMPORTANT : You'll need to get familiar with the folder structure in the docker. To do that, you can enter a bash session in the docker with `arcus-bash` , use `ls` the see the files/folders and `cd` to navigate.
This is the file structure IN the docker :
```
sim_ws/
└── src/
    ├── ARCUS/
    │   └── ros_kg/
    ├── f1tenth_gym/
    └── f1tenth_gym_ros/
```
Notice how it is another structure then on you're host machine. This is because we mount sim_ws/ and the ARCUS/ this way. Mounting allows the changes that you do IN the docker to immediately appear on your host machine (because yes, you will be coding in the container, and not on your host).

## 2.4 Testing the simulator with ROS2 

Now that the docker container is running with all the needed dependencies, we can test the simulation. 
- Build the ROS2 packages:
```bash
b
```
- Open a bash session in the docker:

```bash
arcus-bash
```
- Launch the simulation:
```bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```
- Launch the *gap_follower* package:
```bash
ros2 run gap_follow gap_follow
```
You should now see the car in the simulation moving around the track, using the *follow the gap* algorithm !

## 2.4 Developping using VSCode inside the docker
We are going to develop full-time INSIDE the docker container. Therefore, we need a VScode extension : *Dev Containers* by Microsoft. Open VScode and install the extension. Once downloaded :
- Ctrl + Shift + P
- In the dialog box, enter *Dev Containers: attach to running container* (make sure the arcus container is running by doing *arcus-up*)
- Enter
- A second dialog box should appear letting you select the docker image you want to open. Select *arcus*
- You should then be asked to select the folder you want to open. Navigate to open */sim_ws/src*/ARCUS  

You should be in ! You can now edit the code and develop, and should see all the ROS2 packages. Keep in mind that because the *sim_ws* and *ARCUS* folder are mounted in the container, any change you make in the docker are going to be mirrored on your host ! Therefore, all actions related to git can still be done outside the docker. However, the building happens inside the docker to containerize all the dependencies.

**IMPORTANT**: When you are working inside the docker with DevContainer, all your local VSCode extensions are not directly installed in the container. You need to install them manually once, and then VSCode should remember you configs in a .json. Feel free to install your favorite/needed extensions in the container (Like C/C++, Cmake tools, etc.). To view the file holding your configs, **Ctrl+Shift+P**, then type **Dev Containers: Open attached container configuration file**. Next time you'll attach the arcus container, the configs specified in that file are going to execute automatically. Here's an example of what you could want as a config file:
```
{
	"extensions": [
		"github.copilot",
		"github.copilot-chat",
		"github.vscode-github-actions",
		"ms-azuretools.vscode-containers",
		"ms-python.debugpy",
		"ms-python.python",
		"ms-python.vscode-pylance",
		"ms-python.vscode-python-envs",
		"ms-vscode.cmake-tools",
		"ms-vscode.cpptools",
		"ms-vscode.cpptools-extension-pack",
		"ms-vscode.cpptools-themes",
		"twxs.cmake"
	],
	"workspaceFolder": "/sim_ws/src/arcus",
}
```
**IMPORTANT**: To have VSCode C++ intellisense seeing ROS2 related headers and other dependencies, you need to add the correct include path to the **c_pp_properties.json** file in the **.vscode** folder. To create/view this file from the command palette, **Ctrl+Shift+P**, then type **C/C++: Edit Configuration (JSON)**.  For ROS2 related headers, the include path to specify is `"/opt/ros/humble/include/**"`.

# 3. Transition to 3D
The team is moving from the 2D stack (lidar, *f1tenth_gym*, the **arcus** repo) to a 3D stack: the car now sees with a **ZED X** stereo camera, the simulator is **RoboRacer Sim** (MuJoCo physics, 3D tracks), and localization is an **EKF + RTAB-Map**. The 3D code lives in a new repo, **arcus-3D**, shared by the real car (*arcus-onboard*) and the simulation (*arcus-simulation*):

| Package | What it does |
| --- | --- |
| `arcus_description` | URDF of the car (ZED X mount, IMU frame). The car and the sim publish the same TF tree. |
| `arcus_localization` | EKF (`odom -> base_link`) and RTAB-Map on the ZED (`map -> odom`). |
| `arcus_master` | Chooses which `/drive` source reaches the car (priority, deadman, heartbeat). |
| `drive_controller` | Joystick driving (`/controller/drive`, deadman). |
| `pure_pursuit` | Waypoint following (`/pure_pursuit/drive`). |
| `arcus_msgs` | Messages and services. |

How it works inside, and why: [arcus-3D](arcus-3d/arcus-3d.md) and [roboracer_bridge design notes](arcus-simulation/roboracer_bridge.md).

You keep the old 2D setup: both stacks run from the **same docker image**, in two different containers (*arcus* for 2D, *arcus-3d* for 3D). **Run only one container at a time** (both use the host network and the sim's ports).

## 3.1 Cloning arcus-3D
- Make sure you're in your home directory:
```bash
cd ~
```
- Clone the **arcus-3D** repo:
```bash
git clone git@github.com:robotique-udes/arcus-3D.git
```
**IMPORTANT**: keep the folder name **exactly** `arcus-3D` (capital D) and next to `arcus-simulation/` in your home directory. The *docker-compose.yml* mounts `../../arcus-3D`, so any other name or location will give you an empty `/sim_ws/src/arcus` in the container.

## 3.2 Checking out the 3D branch of arcus-simulation
The 3D simulator (RoboRacer Sim and its ROS2 bridge) is on the `3D` branch of **arcus-simulation**, and RoboRacer Sim is a git submodule.
```bash
cd ~/arcus-simulation
```
```bash
git fetch
```
```bash
git checkout 3D
```
```bash
git submodule update --init --recursive
```
If you forget the submodule step, the container will print a warning at startup and the bridge launch will fail.

On the 3D branch, the new things in *sim_ws/src/* are:
```
sim_ws/src/
├── roboracer_sim/      # the 3D simulator (submodule)
├── roboracer_bridge/   # ROS2 <-> RoboRacer Sim bridge (ZED X emulation, RTAB-Map launch)
├── f1tenth_gym/        # old 2D sim, still used by the 2D container
├── f1tenth_gym_ros/
└── scripts/
```

## 3.3 Updating the aliases in your .bashrc
The aliases now target a specific container. `arcus-*` is the **3D** container (*arcus-3d*, with arcus-3D mounted) and `arcus2d-*` is the **2D** container (*arcus*, with arcus mounted).
- Open your .bashrc:
```bash
gedit ~/.bashrc
```
- **Replace** your old arcus aliases with:
```
# Additions
# arcus-simulation: arcus-* = 3D stack (arcus-3D, container arcus-3d), arcus2d-* = 2D stack (arcus, container arcus)
alias arcus-build='xhost +local:docker && cd ~/arcus-simulation/sim_ws && docker compose build arcus-3d'
alias arcus-up='cd ~/arcus-simulation/sim_ws && docker compose up -d arcus-3d && xhost +local:docker'
alias arcus-down='cd ~/arcus-simulation/sim_ws && docker compose down arcus-3d'
alias arcus-bash='docker exec -it arcus-3d bash'
alias arcus2d-build='xhost +local:docker && cd ~/arcus-simulation/sim_ws && docker compose build arcus'
alias arcus2d-up='cd ~/arcus-simulation/sim_ws && docker compose up -d arcus && xhost +local:docker'
alias arcus2d-down='cd ~/arcus-simulation/sim_ws && docker compose down arcus'
alias arcus2d-bash='docker exec -it arcus bash'
alias arcus-nuke='docker system prune -a --volumes'
alias arcus-space='docker system df'
alias arcus-list='docker ps'
```
- Reload it (or open a new terminal):
```bash
source ~/.bashrc
```
See section 2.3 for what each alias does. To go back to the 2D stack: `arcus-down`, then `arcus2d-up` and `arcus2d-bash`.

## 3.4 Building
The 3D branch changes the Dockerfile (ROS2 **Jazzy**, RTAB-Map, ZED messages, etc.), so you need to rebuild the image. If the 2D container is running, stop it first:
```bash
arcus2d-down
```
- **Before building, update the submodules** (RoboRacer Sim is a git submodule of arcus-simulation). Do it every time you pull or change branch in arcus-simulation, so the submodule matches the commit the branch expects:
```bash
cd ~/arcus-simulation && git submodule update --init --recursive
```
- Build the image (long the first time):
```bash
arcus-build
```
- Start the 3D container and check that *arcus-3d* is in the list:
```bash
arcus-up
```
```bash
arcus-list
```
- Open a bash session in the container and build the ROS2 packages with `b` (the build function defined **inside** the container):
```bash
arcus-bash
```
```bash
b
```
`b` also tries to build *range_libc* and *particle_filter*: these are 2D-only packages, so the warnings about them in the 3D container are normal.

**IMPORTANT**: the ROS2 build lives inside the container. After `arcus-down` (or a rebuild of the image), run `b` again. The simulator's JAX cache, maps and Python environment are in docker volumes, so they survive.

Every terminal you open with `arcus-bash` needs the workspace sourced (the entrypoint does it only for the first shell):
```bash
source /sim_ws/install/setup.bash
```

## 3.5 Basic sim with keyboard teleop
The sim has its own keyboard teleop, in its 3D browser viewer: no extra ROS node is needed.
- Terminal 1, the simulator and the bridge (in ZED mode, with RViz):
```bash
ros2 launch roboracer_bridge roboracer_sim_bridge.launch.py track:=red_bull_ring zed:=true rviz:=true
```
The first launch of a track takes about 60 s (JAX compiles the physics), the next ones about 20-30 s. Other tracks: `flat_debug` (default), `bristol_motor_speedway`, `spa_francorchamps`, `offroad_3d`.
- Open the viewer in your browser: the launch prints its link (`Live 3-D browser viewer: http://127.0.0.1:8766/...`). Ctrl+click it.
- **Click in the 3D view** to give it the keys, then drive: **W/S** throttle and brake/reverse, **A/D** steer, **Space** brake, **R** restart. **−/+** change the top speed and **[/]** the steering sensitivity (also in the boxes of the bottom bar). Double-click the car to place it anywhere (drag to set its heading).

**IMPORTANT**: the keys only drive the car when nothing is publishing on `/drive`. As soon as a ROS command arrives, the bridge takes over, and the keys come back 0.5 s after the last one. So don't run `arcus_master` while you drive with the keyboard: it publishes a zero command on `/drive` 50 times per second when no source is active, and the car would never move.

## 3.6 SLAM and localization (RTAB-Map)
`rtabmap_sim.launch.py` starts the sim + bridge in ZED mode **and** arcus-3D's `arcus_localization`, the same launch as on the real car: the EKF (wheel `/odom`, `/imu/data`, ZED orientation) owns `odom -> base_link` and RTAB-Map on the ZED RGB-D stream owns `map -> odom`. Sensor noise is on by default so the odometry drifts and you can see loop closure fix it.

**Mapping** (builds a new map, saved in `~/.ros/rtabmap_sim.db`, overwritten each run):
```bash
ros2 launch roboracer_bridge rtabmap_sim.launch.py track:=red_bull_ring rviz:=true
```
- Drive a few laps with the keyboard in the viewer, like in 3.5.
- Stop with Ctrl+C when you're done: the map is saved.

**Localization** (reuses the saved map, the map doesn't grow anymore):
```bash
ros2 launch roboracer_bridge rtabmap_sim.launch.py track:=red_bull_ring localization:=true rviz:=true
```
Use the same track as when you mapped. To check how good the localization is, compare `map -> base_link` with `/ground_truth/odom`, the exact pose from the sim. Useful arguments: `rtabmap_viz:=false` to close the RTAB-Map window, `database_path:=...` to keep several maps, `sensor_noise:=false` for perfect odometry.

## 3.7 Pure pursuit
Pure pursuit follows a CSV of waypoints. In the sim, we use the track's reference line, in the sim's world coordinates. Its commands go to `/pure_pursuit/drive`, and `arcus_master` forwards them to `/drive`. There is no joystick in the sim, so we start the master with **`deadman_required:=false`** (it forwards commands without the deadman held). **Sim only, never on the real car.**

- Export the waypoints of the track (once per track, inside the container):
```bash
cd /sim_ws/src/roboracer_sim && .venv/bin/python /sim_ws/src/arcus/scripts/export_sim_waypoints.py red_bull_ring /sim_ws/red_bull_ring.csv
```
The track and the waypoints file must match. The target waypoint is published on `/target_waypoint`, to display in RViz.

### 3.7.1 Without localization
Without a localization stack, the bridge publishes `odom -> base_link` from `/odom`, plus a **fixed** `map -> odom` (and `world -> map`), so the full tree `world -> map -> odom -> base_link` exists, like with RTAB-Map. Nothing corrects the odometry: the pose pure pursuit sees is exactly `/odom`. Pure pursuit runs with the same `world` frame as with localization.
- Terminal 1, the sim:
```bash
ros2 launch roboracer_bridge roboracer_sim_bridge.launch.py track:=red_bull_ring zed:=true rviz:=true
```
- Terminal 2, pure pursuit (`sim:=true` loads *pure_pursuit_sim.yaml*: frame `world`, max speed 5 m/s):
```bash
ros2 launch pure_pursuit pure_pursuit.launch.py sim:=true waypoints_file_path:=/sim_ws/red_bull_ring.csv
```
- Terminal 3, the master without deadman:
```bash
ros2 launch arcus_master master_node.launch.py deadman_required:=false
```
The car should start following the track. With sensor noise off (the default), `/odom` is exact, so the car follows the line. With `sensor_noise:=true`, `/odom` drifts and `map -> base_link` drifts with it: pure pursuit slowly moves away from the real line, which is what happens on the car without localization. Compare with `/ground_truth/odom` to see the drift. The bridge turns this off by itself in `rtabmap_sim.launch.py` (RTAB-Map owns `map -> odom` there); to turn it off by hand, for your own localization node, add `publish_map_tf:=false`.

### 3.7.2 With localization
Same thing, but the pose comes from the EKF + RTAB-Map, like on the real car. Pure pursuit uses the `world` frame (the default of *pure_pursuit_sim.yaml*): the bridge publishes `world -> map`, RTAB-Map `map -> odom` and the EKF `odom -> base_link`.
- Terminal 1, sim + localization (mapping, or `localization:=true` on a saved map, see 3.6):
```bash
ros2 launch roboracer_bridge rtabmap_sim.launch.py track:=red_bull_ring
```
- Terminals 2 and 3: pure pursuit and the master, the same commands as in 3.7.1.
