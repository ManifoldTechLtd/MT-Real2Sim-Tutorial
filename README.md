English | [简体中文](README.zh-CN.md)

# MT-Real2Sim (Isaac Sim 6.2)

![version](https://img.shields.io/badge/version-0.2.0-blue)

<p align="center">
  <img src="asset/display/mt_r2st_logo.jpg" alt="MT-Real2Sim logo" height="80">
</p>

<p align="center">
  <img src="asset/display/mt_r2s.gif" alt="MT-Real2Sim — Isaac Sim 6.2 Real2Sim demo" width="100%">
</p>

> **Demo Video**: *(Coming soon)* | **ONS2 Navigation Stack**: <https://github.com/ManifoldTechLtd/Odin-Nav-Stack2> | **Q9000 + MindCloudX AI Scanning Guide**: [`docs/q9000-scanning-guide.md`](docs/q9000-scanning-guide.md)

**MT-Real2Sim** is an **Isaac Sim 6.2 (RT2 + NuRec 3DGS) ↔ ROS 2 Jazzy** Real2Sim simulation framework with unified sensor/TF contracts for real-robot navigation deployment. It supports 1:1 photorealistic 3D Gaussian Splatting environments, multi-robot switching (Go2, RoboMaster, kinematic car, Spot), real-time colored LiDAR & depth perception, a bilingual Web Console, and direct integration with the ONS2 autonomous navigation stack.

> **No physical robot required — deploy and validate your own navigation, perception, and embodied AI algorithms out of the box in photorealistic 1:1 real-world scenes.**

---

## What's New

- **Isaac Sim 6.2 + RT2 + NuRec 3DGS**: Native 6.2 pipeline with photorealistic 3DGS rendering, invisible PhysX collision proxies (`mesh.usd`), and zero ground z-fighting.
- **Bilingual Web Console (EN / 中文)**: One-click launch, robot/mode switching, custom spawn `(X, Y, Yaw)` via 2D map picking, batch 3DGS+mesh+PCD scene conversion, live bag/video recording with custom output folders, and interactive waypoint mission control.
- **Odin1 Colored Point Cloud + LiDAR-Assisted Depth**: Official 6.2 `GenericModelOutput` RTX LiDAR pipeline with camera-projected RGB coloring (`/odin1/cloud_slam`), zero-GPU-overhead LiDAR depth completion (`/odin1/depth` + on-demand `/odin1/depth/color/compressed`), and FastDDS large-message transport.
- **RoboMaster Sentry & Smooth Vehicle Dynamics**: Textured PB2025 RoboMaster model with rolling wheels, turret pedestal, and realistic acceleration/deceleration slew-rate smoothing — fully integrated with the ONS2 navigation stack.
- **Two-Layer Gimbal `view_cam`**: World-stabilized third-person camera that tracks robot position + yaw with zero roll/pitch wobble while allowing free mouse orbit/zoom without snapping back.

---

## Features

- **RM Competition Arena Included**: A default RM competition arena `.usdz` scene (featuring stairs, flat ground, slopes/ramps, and obstacles) ships with the repository, so you can start testing navigation and perception algorithms immediately before scanning your own spaces.
- **Q9000 + XAI One-Click Real-World Scenes**: Scan any site with the **ManifoldTech Q9000**, export `pcd`, `3dgs`, and `mesh` via **MindCloudX AI (XAI)**, and batch-convert them into your own photorealistic simulation environment in one click (see [`docs/q9000-scanning-guide.md`](docs/q9000-scanning-guide.md)).
- **Photorealistic 3DGS + Metric Physics**: Combines NuRec 3DGS visuals with invisible `mesh.usd` collision/LiDAR geometry so RGB looks real while PhysX & RTX LiDAR see accurate 3D obstacles.
- **Multi-Robot Support**: Built-in **Unitree Go2** (MoE-CTS RL locomotion), **RoboMaster** (differential sentry car), **kinematic_car**, and **Spot** with identical ROS 2 topics & TF frames.
- **Sim-to-Real Interface Parity**: `/odin1/cloud_slam`, `/odin1/depth`, `/odin1/image/compressed`, `/odin1/imu`, `/odin1/odometry`, `/cmd_vel`, `/tf` are aligned with the real Odin1 sensor suite, so navigation algorithms deploy unchanged.
- **Web Console + Foxglove Ready**: Control launches, waypoints, batch scene conversion, and disk-safe `.mcap` bag / `.mp4` video recording from the browser; inspect live 3D point clouds, depth, and RGB in Foxglove (`ws://localhost:8765`).

---

## Links

| Resource | Link |
|---|---|
| Demo Video (HD) | *(Coming soon)* |
| ONS2 Navigation Repository | <https://github.com/ManifoldTechLtd/Odin-Nav-Stack2> |
| Q9000 + MindCloudX AI Scanning Guide | [`docs/q9000-scanning-guide.md`](docs/q9000-scanning-guide.md) |
| RM Arena & RoboMaster Assets | [`assets/rm/README.md`](assets/rm/README.md) |
| Robot Customization & Parameter Guide | [`docs/robot-customization.md`](docs/robot-customization.md) |
| Tuning, Scene Conversion & Troubleshooting | [`docs/tuning-and-maintenance.md`](docs/tuning-and-maintenance.md) |
| ROS Interface & Topic Contract | [`docs/simulation-interface.md`](docs/simulation-interface.md) |

---

## System Architecture

<p align="center"><img src="asset/display/architecture.svg" alt="MT-Real2Sim Architecture" width="100%"></p>

> **Sim-to-Real**: On the physical robot, the hardware driver replaces `sim_bridge_ros2` while the entire ONS2 navigation stack remains unchanged.

---

## Installation

### Prerequisites
- **OS**: Ubuntu 22.04 / 24.04 (X11 display for GUI)
- **GPU**: Fully tested on NVIDIA RTX 5080; any NVIDIA RTX GPU supported by Isaac Sim 6.2 will run the project
- **NVIDIA Driver**: `>= 570.169` (tested on `595.112.07`)
- **Docker**: Docker Engine + Docker Compose v2 + `nvidia-container-toolkit`
- **Python 3** (host): `pyyaml` (for the Web Console)

### Setup
1. **Clone the repository**:
   ```bash
   git clone https://github.com/ManifoldTechLtd/MT-Real2Sim-Tutorial.git
   cd MT-Real2Sim-Tutorial
   ```
2. **Prepare the Isaac Sim 6.2 image**:
   Build or tag `r2s2r-isaac:6.2.0` from `nvcr.io/nvidia/isaac-sim:6.2.0` (see `docker/`).
3. **Prepare scene & robot assets**:
   Place the RM arena USDZ (`inspection_rm_v2_gaussroot.usdz`) and RoboMaster model (`robomaster_visual.usdz`) into your `DATASET_DIR` (see [`assets/rm/README.md`](assets/rm/README.md)).
4. **Build the ROS 2 bridge workspace** (inside `isaac_nav_ros2`):
   ```bash
   source /opt/ros/jazzy/setup.bash
   cd /ons2/ros2_ws && colcon build --packages-select sim_bridge_ros2
   ```

---

## Quick Start

### 1. Start the Web Console (Recommended)
```bash
python3 webui/server.py --port 8766
```
Open **`http://127.0.0.1:8766`** (click **`EN / 中文`** in the top-right corner to switch language):
- **Launch**: Select Scene, Robot (`go2` / `robomaster`), Mode (`teleop` or `ons2`), optionally enter or map-pick Spawn `(X, Y, Yaw)`, and click **Launch**.
- **Teleop**: Focus the Isaac Sim viewport and drive with `W / A / S / D` + `Q / E`. Drag/zoom the viewport freely with the mouse — the gimbal `view_cam` keeps your angle without roll/pitch shake.
- **ONS2 Waypoints**: In `ons2` mode, click **Load Map**, pick waypoints on the 2D map, and click **Start Multi-Waypoint Mission**.
- **Record**: Choose output folders for Bag (`.mcap`) and Video (`.mp4`) and click **Start / Stop**.
- **Inspect in Foxglove**: Connect to `ws://localhost:8765` and subscribe to `/odin1/image/compressed`, `/odin1/depth/color/compressed` (or `/odin1/depth` with Min `0` / Max `10000`), and `/odin1/cloud_slam` (`RGB (packed)`).

### 2. Command-Line Launch (Alternative)
```bash
# Default Go2 in teleop mode
SIM_CONFIG62=/workspace/r2s2r/configs/go2_inspection_rm_62.yaml \
  docker compose -p isaac62 -f docker/compose.isaac62.yml up -d

# Switch to RoboMaster with custom spawn
ROBOT_TYPE=robomaster SIM_SPAWN_X=9.5 SIM_SPAWN_Y=1.5 SIM_SPAWN_YAW_DEG=0 \
  SIM_CONFIG62=/workspace/r2s2r/configs/go2_inspection_rm_62.yaml \
  docker compose -p isaac62 -f docker/compose.isaac62.yml up -d
```

---

## Quick Robot Switching

### Option A: Zero-Code Switch (Web Console or Env Var)
- **Web Console**: Change the **Robot** dropdown (`Go2` / `RoboMaster` / `kinematic_car` / `Spot`) and click **Launch**.
- **CLI**: Set `ROBOT_TYPE=robomaster` (or `go2` / `kinematic_car` / `spot`). `run_sim.py` automatically loads the matching robot geometry, sensor calibration, and teleop speed profile.

### Option B: Bring Your Own Robot (3 Steps)
1. **Export visual model**: Convert your URDF/DAE mesh to `.usdz` via `tools/urdf_to_usdz.py` and place it in `DATASET_DIR`.
2. **Add a YAML block**: Copy `r2s2r/configs/robomaster.yaml`, set `visual_usd`, `size`, `base_link_z_above_ground`, and `lidar_self_filter`.
3. **Register sensor calibration**: Point `sensor_suite.calibration_dir` to your camera/LiDAR extrinsics folder.

> Full parameter reference, wheel spin setup, acceleration tuning, and RL policy integration are documented in [`docs/robot-customization.md`](docs/robot-customization.md).
