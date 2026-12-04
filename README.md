English | [简体中文](README.zh-CN.md)

# Isaac Navigation Sim

<p align="center">
  <img src="asset/display/mt_r2st_logo.jpg" alt="Isaac Navigation Sim logo" height="80">
</p>

<p align="center">
  <img src="asset/display/mt_r2s.gif" alt="Isaac Navigation Sim — simulation demo" width="100%">
</p>

An Isaac Sim 5.1 simulation ↔ ROS1 Noetic unified navigation algorithm framework. It supports four robot types (kinematic_car, Spot, Go2 and the RoboMaster sentry car) for simulation testing and real-robot deployment validation of navigation algorithms.

> **Which branch should I use?** Use **`master`** — it always holds the released, verified simulation stack. **`v2` is our active development branch** and may contain unreleased changes; pull it only if you are contributing.

## Features

- **Four robot types**: kinematic_car (kinematic tracked vehicle), Spot, Go2, RoboMaster (RM sentry car, textured model with rolling wheels)
- **One-command launch**: `./start.sh` starts the Isaac Sim + ROS1 dual-container stack automatically
- **Zero-code switching**: switch robot types via command-line flags or configuration files
- **Simulation to real robot**: simulation and real robot use the same ROS1 interface, so navigation algorithms deploy without modification

## System architecture

```
┌──────────────── Docker containers ─────────────────┐
│                                                    │
│ Isaac Sim container                                │
│  ┌────────────────────────────────────┐            │
│  │ Robot (kinematic_car/Spot/Go2)     │            │
│  │ SensorSuite (LiDAR + Camera + IMU) │            │
│  │ TcpBridgeServer ──────────────────────┐         │
│  │   send: pose + pointcloud + image  │  │         │
│  │   recv: cmd_vel                    │  │         │
│  └────────────────────────────────────┘  │         │
│                                          │         │
│                  TCP localhost:9090                │
│                                          │         │
│ ROS1 Noetic container                              │
│  ┌────────────────────────────────────┐  │         │
│  │  sim_bridge    → /state_estimation │◄─┘         │
│  │                → /registered_scan  │            │
│  │                → /camera/image     │            │
│  │                → TF: map → sensor  │            │
│  │                ← /cmd_vel          │            │
│  │                                    │            │
│  │  nav_algo      navigation (C++)    │            │
│  │  nav_demo      demo/tests (Python) │            │
│  │  RViz          visualization       │            │
│  └────────────────────────────────────┘            │
└────────────────────────────────────────────────────┘

Real robot: odin_driver replaces sim_bridge; nav_algo unchanged
```

## Quick start

### Dependencies

- **OS**: Ubuntu 22.04 / 24.04
- **GPU**: NVIDIA RTX 3070+ (>= 8 GB VRAM)
- **Driver**: NVIDIA >= 560
- **Docker**: docker + docker-compose-v2 + nvidia-container-toolkit
- **Isaac Sim**: `r2s2r-isaac:5.1.0` Docker image (can be built/renamed from `nvcr.io/nvidia/isaac-sim:5.1.0`, see `docker/Dockerfile.isaac`)

### Launch

```bash
# Default: Unitree Go2 in the park scene (keyboard teleop)
./start.sh

# Other robots (same teleop mode)
./start.sh --robot kinematic_car
./start.sh --robot spot
./start.sh --robot robomaster     # RoboMaster + rm inspection scene

# Custom scene directory (USDZ assets)
./start.sh --scene /path/to/dataset

# ONS2 autonomous navigation (ROS2)
./start.sh --robot go2 --runtime ros2 --stack ons2 --map office_0923_sim

# Stop everything
./start.sh --stop
```

### Teleop

The default (non-ONS2) launch finishes with the keyboard teleop in the foreground:

- `W/S` forward/backward, `Q/E` turn, `Space` emergency stop
- **Hold a key to move; releasing it stops the robot automatically after ~0.35 s**
- Default speeds: 0.5 m/s linear, 0.8 rad/s angular (edit `start.sh`, or pass
  `_linear_speed:=... _angular_speed:=...` to the teleop command)
- Tip: run it under `tmux`, then attach later to drive (`Ctrl+B` then `D` detaches)

To keep the stack and the teleop in separate terminals, start the stack only, then
run the keyboard teleop from your own terminal:

```bash
./start.sh --robot go2 --no-teleop   # stack only, no built-in teleop

# in your own terminal
docker exec -it isaac_nav_ros1 bash -lc \
  'source /catkin_ws/devel/setup.bash && rosrun nav_demo teleop_keyboard.py \
     _linear_speed:=0.5 _lateral_speed:=0.0 _angular_speed:=0.8'
```

### Recording (video & bag)

```bash
# Video: grab the Isaac Sim window (Ctrl+C stops; unaffected by occlusion/focus)
python3 tools/record_window.py --out ~/videos/demo.mp4 --fps 10

# Bag: records all topics; ROS1 -> .bag, ROS2 -> .mcap (runtime auto-detected)
bash tools/record_sim_bag.sh --name demo1 --out ~/bags
bash tools/record_sim_bag.sh --name demo1 --duration 120   # fixed 120 s, then export
```

Both stop on `Ctrl+C`; the bag script mirrors each publisher's QoS, writes to
`/dev/shm` inside the container and exports the result to the `--out` directory.

### RoboMaster model & RM scene

`./start.sh --robot robomaster` uses the vendored model and scene config under
[`assets/rm/`](assets/rm/README.md). Copy the model (in repo) and the rm scan (large,
distributed separately) into your `DATASET_DIR` first — see that README for the
download channel, SHA-256 and licensing notes.

### First launch

The first launch requires:
1. Pulling the ROS Docker image (about 2 GB)
2. Building the ROS workspace (about 1-2 minutes)
3. Isaac Sim compiling shaders (about 5-10 minutes the first time)

Using a large timeout for the first run is recommended:
```bash
MAX_WAIT=1800 ./start.sh
```

Subsequent launches take about 30-60 seconds.

## ONS2 navigation integration

The simulator can run the ONS2 navigation stack directly through `sim_bridge` (ROS1) and `sim_bridge_ros2` (ROS2);
topics and TF contracts are identical to the real robot. The full flow from Q9000 scanning and the XAI export
through USDZ/map generation to ONS2 navigation is in
[`docs/Use the ONS2 and simulator manual.md`](docs/Use%20the%20ONS2%20and%20simulator%20manual.md);
the ONS2-side integration notes live in the navigation repository (`docs/simulation/04_simulation.md`).

```bash
./start.sh --robot go2 --runtime ros2 --stack ons2 --map office_0923_sim
```

Terminal 1 starts the simulation stack; terminal 2 (optional) dispatches the preset
inspection mission:

```bash
bash integrations/ons2/waypoints/send_waypoints.sh --runtime ros2 --scene office_0923_sim
```

Integration assets (maps, waypoints, smoke tooling) are in [`integrations/ons2/`](integrations/ons2/README.md);
topic/TF contracts are in [`docs/simulation-interface.md`](docs/simulation-interface.md).

ONS2 also requires: the Go2 simulation profile/launch from the navigation repository, the USDZ/PGM/waypoint assets exported per the tutorial,
and a locally built `isaac_nav_ros2` image. See the navigation repository simulation guide for the profile and startup details.

## Robot types

| Type | Purpose | Characteristics |
|------|---------|-----------------|
| **kinematic_car** | Navigation algorithm validation | Pure kinematic model, no physics simulation, fast iteration |
| **robomaster** | RoboMaster sentry (kinematic) | Same kinematic model, textured visual USDZ, teleop friendly |
| **spot** | Boston Dynamics Spot | RL gait policy, physics simulation |
| **go2** | Unitree Go2 | RL gait policy, physics simulation |

**Recommendation**: for navigation algorithm development, prefer `kinematic_car`, and migrate to `spot` or `go2` after debugging is complete.

## Camera views

The viewport camera and the Odin sensor camera are **decoupled**:

- **view_cam** (auto-created, e.g. `/World/Quadruped/base/view_cam`): a third-person camera rigidly attached to
  the robot body; it is selected as the active viewport camera on startup and is meant for filming/demo shots.
- **camera1** (sensor): the head-mounted Odin camera. Its stream drives `/odin1/image/compressed`, the depth
  topic and LiDAR colorization. **Do not move it from the viewport** — selecting `camera1` in the viewport
  camera menu and orbiting moves the sensor itself and changes those topics.

Switch cameras from the viewport camera menu (top-left of the viewport): keep `view_cam` for follow/demo
shots, or pick `Perspective` for a free orbit camera. Leave `camera1` untouched.

Depth stream (Go2 ONS2 scene config): `/odin1/depth` (`sensor_msgs/Image`, `16UC1`, millimeters) and
`/odin1/depth/camera_info`, both bound to the head camera.

## ROS interface (ROS1 & ROS2)

Both runtimes are supported and speak the **same topic / TF contract**, so navigation
code runs unmodified on either:

- **ROS1** (default classic mode): `./start.sh` brings up Isaac Sim + `isaac_nav_ros1`
  (`roscore`, `sim_bridge`, keyboard teleop).
- **ROS2**: `./start.sh --robot go2 --runtime ros2 --stack ons2 --map <map>` brings up
  `isaac_nav_ros2` with `sim_bridge_ros2` (`ROS_DOMAIN_ID` defaults to 77) and the ONS2 stack.

| Topic | Message type | Description |
|-------|--------------|-------------|
| `/odin1/odometry` | `nav_msgs/Odometry` | Sensor pose (`odom→imu`), used by ONS2 |
| `/odin1/cloud_slam` | `sensor_msgs/PointCloud2` | World-frame cloud (`rgb` field colored via LUT) |
| `/odin1/image/compressed` | `sensor_msgs/CompressedImage` | Camera JPEG |
| `/odin1/depth` + `/odin1/depth/camera_info` | `sensor_msgs/Image` (16UC1, mm) / `CameraInfo` | Depth from depth-enabled scenes |
| `/clock` | `rosgraph_msgs/Clock` | Simulation clock (use `use_sim_time:=true`) |
| `/state_estimation`, `/registered_scan`, `/camera/image/compressed`, `/imu/data` | legacy aliases | Same data, kept for older demos |
| `/cmd_vel` | `geometry_msgs/Twist` | Velocity command (sole control input) |
| `/sim_reset` | `std_msgs/Empty` | Reset the robot to the configured spawn |

TF: `map→odom→base_link→sensor` (legacy layout) or `map→odom→imu` (`odin` layout) — the
full contract, including TF ownership and clock rules, is in
[`docs/simulation-interface.md`](docs/simulation-interface.md).

## Project structure

```
isaac_navigation_sim/
├── r2s2r/                       # Isaac Sim simulation core
│   ├── core/                    #   robots, sensors, scene
│   │   ├── kinematic_vehicle.py #     kinematic vehicle
│   │   ├── robot_factory.py     #     robot factory
│   │   ├── sensor_suite.py      #     sensor suite
│   │   └── ...
│   ├── bridge/                  #   TCP bridge (no ROS dependency)
│   ├── configs/                 #   configurations + calibration
│   └── run_sim.py               #   main entry point
│
├── ros1_ws/src/                 # ROS1 workspace
│   ├── sim_bridge/              #   TCP↔ROS1 bridge
│   ├── nav_algo/                #   navigation algorithms (C++)
│   ├── nav_demo/                #   demo/tests (Python)
│   └── odin_interfaces/         #   real-robot interface placeholder
│
├── docker/                      # Docker configuration
│   ├── docker-compose.yml       #   dual-container orchestration
│   └── Dockerfile.ros1          #   ROS1 image
│
├── tools/                       # utility scripts
└── start.sh                     # one-command launch script
```

## Configuration files

Main configuration file: `r2s2r/configs/config.yaml`

```yaml
# Robot type (can also be overridden by start.sh --robot)
quadruped:
  robot_type: "kinematic_car"  # kinematic_car | spot | go2

# Scene
scene:
  environment:
    usdz_path: "/dataset/tunnel1.usdz"

# Sensor calibration (adapted automatically according to robot_type)
sensor_suite:
  calibration_dir: "calibration/kinematic_car"  # or pinhole, odin1
```

## Real-robot deployment

Navigation algorithms validated in simulation can be deployed directly to the real robot:

```bash
# On the real robot (Ubuntu 20.04 + ROS Noetic)
roslaunch odin_interfaces driver.launch  # replaces sim_bridge
roslaunch nav_algo navigation.launch     # the same navigation algorithms
```

The ROS interface is fully compatible; no code changes are needed.

## Troubleshooting

### Container launch failure

```bash
# Check Docker
docker info
groups | grep docker

# Check the GPU
nvidia-smi
docker run --rm --gpus all nvidia/cuda:12.0.0-base-ubuntu22.04 nvidia-smi

# Check the images
docker images | grep isaac
```

### Isaac Sim startup timeout

The first launch needs to compile shaders (5-10 minutes):
```bash
MAX_WAIT=1800 ./start.sh
```

View the Isaac Sim logs:
```bash
docker logs isaac_nav_isaac
```

### No data on ROS topics

Check the bridge log:
```bash
docker exec isaac_nav_ros1 cat /tmp/bridge.log
```

Test the bridge manually:
```bash
docker exec -it isaac_nav_ros1 bash
source /catkin_ws/devel/setup.bash
rostopic list
rostopic hz /registered_scan
```

## Development

### Adding a new navigation algorithm

1. Create a new ROS package under `ros1_ws/src/`
2. Subscribe to `/state_estimation` and `/registered_scan`
3. Publish `/cmd_vel`
4. Test in simulation

### Modifying sensor configuration

Edit the calibration files under `r2s2r/configs/calibration/<robot_type>/`.

### Debugging

```bash
# Enter the Isaac Sim container
docker exec -it isaac_nav_isaac bash

# Enter the ROS container
docker exec -it isaac_nav_ros1 bash
source /catkin_ws/devel/setup.bash
```

## License

Two-track licensing keeps the code reusable while the scanned competition assets stay
non-commercial:

- **Code & configuration**: **Apache-2.0** — see [`LICENSE`](LICENSE).
- **Scanned / reconstructed assets** (3DGS scans, scanned USDZ scenes, collision meshes,
  the RoboMaster venue and robot visual assets): **CC BY-NC-SA 4.0** — see
  [`DATA_LICENSE.md`](DATA_LICENSE.md). Other RM teams and university labs may use them
  free of charge for algorithm training and simulation testing; commercial use is not
  permitted, and derivatives must keep the same license.

The RM venue is an unofficial reconstruction collected at a publicly accessible site and
is not affiliated with DJI / RoboMaster; venue prop designs, visual tags (armor plates,
energy-mechanism patterns) and logos remain the property of the organizer — see the
disclaimer in `DATA_LICENSE.md`.

Based on a fusion of tunnel-inspection-v2 and MT-Real2Sim-Tutorial.


## Simulation updates

Go2 MoE-CTS + PI, ODIN1 calibration, synchronized lidar/ROS simulation time,
and diagnostics are described in [docs/simulation_updates.md](docs/simulation_updates.md).
