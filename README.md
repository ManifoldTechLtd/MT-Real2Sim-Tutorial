English | [简体中文](README.zh-CN.md)

# MT-Real2Sim (Isaac Sim 6.2)

![version](https://img.shields.io/badge/version-0.2.1-blue) [![Project Page](https://img.shields.io/badge/Project_Page-Live_Showcase-16a34a)](https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/) [![ONS2 Stack](https://img.shields.io/badge/ONS2-Navigation_Stack-6366f1)](https://github.com/ManifoldTechLtd/Odin-Nav-Stack2) [![Nav Wiki](https://img.shields.io/badge/Nav_Wiki-Knowledge_Base-ea580c)](https://nav-wiki.netlify.app/en/entries/mt-real2sim-tutorial.html)

<p align="center">
  <img src="asset/display/mt_r2st_logo.jpg" alt="MT-Real2Sim logo" height="80">
</p>

<p align="center">
  <a href="https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/#video"><img src="asset/display/mt_r2s.gif" alt="MT-Real2Sim — Isaac Sim 6.2 Real2Sim demo" width="100%"></a><br>
  <sub>Click to watch the full 720p demo video with audio on the Project Page</sub>
</p>

> **Full Demo Video (ONS2 + Fast-RUA)**: [Watch on Project Page](https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/#video) | **Project Page**: <https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/> | **ONS2 Navigation Stack**: <https://github.com/ManifoldTechLtd/Odin-Nav-Stack2> | **Nav Wiki**: <https://nav-wiki.netlify.app/en/entries/mt-real2sim-tutorial.html>

**MT-Real2Sim** is an **Isaac Sim 6.2 (RT2 + NuRec 3DGS) ↔ ROS 2 Jazzy** Real2Sim framework for embodied AI. It covers two tracks on one shared simulation core: **ONS2 mobile navigation** in photorealistic 1:1 scanned scenes, and **Fast-RUA tabletop manipulation** with dual-Odin1 RGB-D perception and a persistent Python Harness.

> **No physical robot required — deploy and validate navigation, perception, manipulation, and embodied-AI algorithms out of the box in photorealistic real-world scenes.**

---

## What's New

- `[2026-12-19]` `[v0.2.1]` **Fast-RUA Real2Sim Tabletop Manipulation**: zero-shot execution on `Fast-RUA-4B-SFT` (compatible with `27B-RL`), original persistent Python Harness tool use, dual-Odin1 RGB-D perception, and quantitative episode recording.
- `[2026-12-19]` `[v0.2.1]` **Dual Odin1 Franka Real2Sim Bench & Scanned Tabletop**: `real_table` uses `rua_table_gaussroot.usdz`, `OdinPoseTracker`, `single_odin` vs `odin_plus_wrist`, and `mesh_depth` / `lidar_depth` sensing contracts.
- `[2026-12-19]` `[v0.2.1]` **RUA Web Console Workspace**: one-click launch for Arm Sim `:18400` + SAM3 `:18300` + VLM `:18080`, 3-channel live video, manual arm control, turn-by-turn reasoning trace, episode replay, benchmark export, and HD recording.
- `[2026-12-17]` `[v0.2.0]` **Isaac Sim 6.2 + RT2 + NuRec 3DGS**: 1:1 photorealistic 3DGS rendering with invisible `mesh.usd` collision and LiDAR geometry.
- `[2026-12-17]` `[v0.2.0]` **Bilingual Web Console (EN / 中文)**: one-click launch, custom spawn `(X, Y, Yaw)`, batch scene conversion, bag/video recording, and waypoint control.
- `[2026-12-17]` `[v0.2.0]` **RoboMaster Sentry & Kinematic Acceleration Smoothing**: PB2025 visual model with acceleration/deceleration smoothing and full ONS2 navigation integration.
- `[2026-12-17]` `[v0.2.0]` **Third-Person Follow Camera**: `view_cam` tracks the robot stably while preserving manual orbit and zoom in the viewport.

---

## System Architecture

### Track 1 — Mobile Navigation (`ONS2`)

<p align="center"><img src="asset/display/ons2_architecture_en.jpg" alt="MT-Real2Sim ONS2 navigation architecture" width="100%"></p>

**Figure 1. ONS2 mobile-navigation architecture.** Data flows upward through four horizontal layers: **(1)** a real-world Q9000 scan reconstructed by MindCloudX AI, **(2)** Isaac Sim 6.2 3DGS photorealistic rendering and mesh-geometry physics detection, **(3)** ROS 2 Jazzy middleware where `sim_bridge_ros2` exposes real-robot-identical `/odin1/*` topics and TF to the ONS2 navigation stack, and **(4)** the Web Console and Foxglove Studio for operation and inspection. At the Sim-to-Real boundary, the physical Odin1 driver simply replaces `sim_bridge_ros2`; the navigation stack remains unchanged.

<details>
<summary><strong>ONS2 Algorithm Architecture</strong></summary>
<p align="center"><img src="asset/display/ons2_algorithm_en.png" alt="ONS2 internal navigation stack architecture" width="100%"></p>

**ONS2 internal navigation stack architecture.** Odin1 sensing feeds global A* planning with blind-spot memory and NeuPAN local MPC obstacle avoidance, coordinated by mission management — the exact stack that runs unchanged on real robots.
</details>

### Track 2 — Tabletop Manipulation (`Fast-RUA`)

<p align="center"><img src="asset/display/rua_architecture_en.jpeg" alt="Fast-RUA full-stack system architecture" width="100%"></p>

**Figure 2. Fast-RUA full-stack manipulation architecture.** The four-layer stack combines **(1)** a Real2Sim scanned tabletop, **(2)** Isaac Sim 6.2 Franka and dual Odin1 RGB-D sensing exposed by Arm Sim on `:18400`, **(3)** the Fast-RUA algorithm layer — SAM3 segmentation on `:18300`, the VLM service on `:18080`, the persistent Python Harness, and `OdinRecorder` — and **(4)** the bilingual Web Console on `:8766`. Two bidirectional buses connect the system: the Sim↔Algo HTTP bus for observations/actions and the Algo↔Web REST/artifact bus for control, live state, and recorded episodes.

<details>
<summary><strong>Original Fast-RUA Closed-Loop Inference</strong></summary>
<p align="center"><img src="asset/display/rua_inference_en.jpeg" alt="Original Fast-RUA closed-loop inference flowchart" width="100%"></p>

**Figure 3. Original Fast-RUA closed-loop inference.** The task prompt, Python API contract, live camera observations, and previous tool feedback are sent to the local non-thinking VLM (`Fast-RUA-4B-SFT`). The model emits concise Python tool calls into the persistent Harness (`find/measure/goto/arc/gripper/look`), which executes them and returns RGB-D observations, robot state, stdout, or errors for round `t+1`.
</details>

<details>
<summary><strong>Fast-RUA Post-Training — SFT + Online GRPO RL</strong></summary>
<p align="center"><img src="asset/display/rua_training_en.jpeg" alt="Fast-RUA SFT and GRPO reinforcement-learning pipeline" width="100%"></p>

**Figure 4. Fast-RUA post-training pipeline.** Upstream Fast-RUA first distills concise tool-use trajectories with supervised fine-tuning, then improves the policy through online GRPO reinforcement learning in simulation. The Real2Sim bench and `OdinRecorder` in this repository provide a reproducible local execution, evaluation, and episode-recording environment around that original training/inference contract.
</details>

---

## Features

### Shared Real2Sim Core

- **Q9000 + XAI One-Click Real-World Scenes**: scan with the **ManifoldTech Q9000**, export `pcd`, `3dgs`, and `mesh` via **MindCloudX AI (XAI)**, and batch-convert photorealistic simulation environments.
- **3DGS + Real 3D Geometry**: NuRec 3DGS visuals paired with invisible mesh collision/LiDAR geometry.
- **Bilingual Web Console**: operate navigation and manipulation workspaces from one browser UI, with English/Chinese switching and custom multi-language extension support.
- **Recording & Evaluation Ready**: disk-safe `.mcap` / `.mp4` navigation recording and structured RUA episode records, benchmark statistics, and exported CSV/Markdown reports.

### Mobile Navigation (ONS2)

- **RM Competition Arena Included**: a default RM arena `.usdz` scene ships with stairs, flat ground, ramps, and obstacles for immediate testing.
- **Multi-Robot Support**: **Unitree Go2** (MoE-CTS RL locomotion), **RoboMaster**, **kinematic_car**, and **Spot** share ROS 2 topics and TF frames.
- **Sim-to-Real Interface Parity**: `/odin1/cloud_slam`, `/odin1/depth`, `/odin1/image/compressed`, `/odin1/imu`, `/odin1/odometry`, `/cmd_vel`, `/tf` match the real Odin1 sensor suite.
- **ONS2 Waypoint Missions**: load maps, click waypoints, and run multi-waypoint autonomous navigation directly in the Web Console or Foxglove.

### Tabletop Manipulation (Fast-RUA)

- **Natural-Language Manipulation**: Fast-RUA reasons turn by turn and calls a persistent Python robot harness to detect, measure, grasp, move, release, and verify objects.
- **Dual Odin1 RGB-D Perception**: external Odin1 plus optional wrist Odin1 (`single_odin` or `odin_plus_wrist`), comparing single-camera vs. dual-camera performance.
- **Original Persistent Python Harness**: concise turn-by-turn tool use with `find`, `measure`, `goto`, `arc`, `gripper`, `look`, and geometric pixel/world projection.
- **Scanned Real Tabletop Benchmark**: `real_table` places the Franka workspace in a scanned tabletop scene and supports container, stacking, and multi-step tasks.
- **Operator-Grade Web Console**: live 3-channel video, manual arm control, turn trace, episode replay, benchmark export, and HD capture.

---

## Links

| Resource | Link |
|---|---|
| Full Demo Video (ONS2 + Fast-RUA, 720p with audio) | [Watch on Project Page](https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/#video) |
| Interactive Project Page | [Online](https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/) · [Local source](project_page/index.html) |
| Documentation reading hub | [`docs/README.md`](docs/README.md) |
| Contributing guide | [`CONTRIBUTING.md`](CONTRIBUTING.md) |
| Web Console visual guide | [`docs/guides/webui-guide.md`](docs/guides/webui-guide.md) |
| ONS2 Navigation Stack | <https://github.com/ManifoldTechLtd/Odin-Nav-Stack2> |
| Q9000 scanning & one-click scene conversion | [`docs/guides/q9000-scanning-guide.md`](docs/guides/q9000-scanning-guide.md) |
| Robot switching & customization | [`docs/ons2/robot-customization.md`](docs/ons2/robot-customization.md) |
| Tuning, scene conversion & troubleshooting | [`docs/ons2/tuning-and-maintenance.md`](docs/ons2/tuning-and-maintenance.md) |
| Simulator ↔ ONS2 interface contract | [`docs/ons2/simulation-interface.md`](docs/ons2/simulation-interface.md) |
| RM arena & RoboMaster assets | [`assets/rm/README.md`](assets/rm/README.md) |
| RUA architecture & code map | [`docs/rua/architecture.md`](docs/rua/architecture.md) |
| RUA data interfaces & port contracts | [`docs/rua/api-and-interfaces.md`](docs/rua/api-and-interfaces.md) |
| RUA deployment, quick start & troubleshooting | [`docs/rua/deployment-and-quickstart.md`](docs/rua/deployment-and-quickstart.md) |

---

## New-User Quick Start: 3 Steps

There are two installation paths:

**Option 1: 1-Click Browser Setup Wizard (Recommended for End Users)**

```bash
curl -fsSL https://raw.githubusercontent.com/ManifoldTechLtd/MT-Real2Sim-Tutorial/master/install.sh | bash
```

This single command clones the repository if needed and opens a guided setup wizard in the browser at `http://127.0.0.1:8768`, which performs hardware preflight checks, mirror selection, step-by-step installation with progress tracking, and desktop shortcut creation.

**Option 2: Clone from GitHub & CLI Setup (for Developers)**

Developers who intend to modify algorithms, robots, scenes, or WebUI code should clone the repository and follow the CLI setup described in the three steps below.

### Step 1 — One-Click Environment & Asset Installation

```bash
git clone https://github.com/ManifoldTechLtd/MT-Real2Sim-Tutorial.git
cd MT-Real2Sim-Tutorial
./scripts/setup.sh --check
```

Build the Isaac Sim 6.2 image and, optionally, the ROS 2 image:

```bash
./scripts/setup.sh --build-isaac   # uses docker/Dockerfile.isaac62
./scripts/setup.sh --build-ros2    # optional ROS 2 bridge image
# or everything in one pass:
./scripts/setup.sh --all
```

If pulling `nvcr.io/nvidia/isaac-sim:6.2.0` requires NGC authentication, run `docker login nvcr.io` first. Then initialize directories and copy downloaded assets:

```bash
./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets
```

If the release provides `inspection_rm_v2.usdz`, the helper automatically repacks it as the Isaac 6.2-compatible `inspection_rm_v2_gaussroot.usdz` without overwriting existing files.

| Asset | Needed for | Expected location |
|---|---|---|
| `inspection_rm_v2_gaussroot.usdz` | ONS2 navigation | `dataset/` |
| `robomaster_visual.usdz` | ONS2 RoboMaster | `dataset/` |
| `rua_table_gaussroot.usdz` | Fast-RUA scanned tabletop | `dataset/` |
| Franka USD assets | Fast-RUA arm simulation | `models/isaac_franka_62/` |
| `Fast-RUA-4B-SFT` | Fast-RUA VLM | `models/Fast-RUA-4B-SFT/` |
| `sam3` | SAM3 segmentation | `models/sam3/` |

> **Fast-RUA model access note (VLM vs. SAM3)**: `Haodong082399/Fast-RUA-4B-SFT` (VLM) is public and downloads automatically. `facebook/sam3` is a **gated Meta model** on HuggingFace — each user needs to (1) request free access at <https://huggingface.co/facebook/sam3>, (2) generate a Read token at <https://huggingface.co/settings/tokens>, and (3) enter it in the Browser Setup Wizard (or export `HF_TOKEN`). If you only use **ONS2 Navigation**, no HuggingFace token is needed.

### Step 2 — One-Click Q9000 Scan Conversion

You can start immediately with the built-in RM arena and synthetic RUA tasks — no scan is required. When you have your own **Q9000 + MindCloudX AI** export (`3dgs.ply`, `mesh.ply`, `cloud.pcd`), convert it in one click using either interface:

- **Web Console (recommended)**: open `http://127.0.0.1:8766` → **Batch Conversion** → point to your export folder → **Scan** → **Start Batch Conversion**.
- **One-line CLI**:
  ```bash
  python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch
  ```

Full scanning, export, folder-layout, conversion, and troubleshooting instructions: [`docs/guides/q9000-scanning-guide.md`](docs/guides/q9000-scanning-guide.md).

### Step 3 — One-Click Run

Use one primary entry point for both tracks:

```bash
python3 webui/server.py --port 8766
# Open http://127.0.0.1:8766 in your browser
```

The same webpage lets you switch between **Tab 1: Mobile Navigation (`ONS2`)** and **Tab 2: Manipulation (`Fast-RUA / Odin1`)**. For a panel-by-panel walkthrough with annotated screenshots, read [`docs/guides/webui-guide.md`](docs/guides/webui-guide.md).

> **Web Console vs. CLI**: the Web Console is a visual orchestrator that invokes the same Docker Compose and Python commands shown below. New users only need the Web Console. CLI commands are useful for headless SSH servers, scripted batch runs, or restarting one service (`arm_sim` / `sam3` / `vlm`) independently.

#### Tab 1: Navigation Sim (ONS2)

- Choose scene, robot (`go2` / `robomaster` / `kinematic_car` / `spot`), mode (`teleop` or `ons2`), and optional spawn `(X, Y, Yaw)`, then click **Launch**.
- Teleop with `W / A / S / D` + `Q / E`; orbit the stable `view_cam` freely.
- In `ons2` mode, load a map, click waypoints, and run continuous missions.
- Record `.mcap` / `.mp4`; inspect RGB, depth, and colored point clouds in Foxglove (`ws://localhost:8765`).

#### Tab 2: RUA Arm (Odin1)

- Open `http://127.0.0.1:8766/#rua` and click **Start RUA** to launch Arm Sim `:18400`, SAM3 `:18300`, and VLM `:18080`.
- Switch **single / dual Odin1**, `mesh_depth` / `lidar_depth`, and `pick_place` / `color_sort` / `drawer_sort` / `real_table`.
- Enter a natural-language task such as `Put the blue cube into the red box`, then run it.
- Inspect live video, manual controls, reasoning/code trace, episode records, benchmark tables, and HD recordings.

<details>
<summary><strong>Optional CLI equivalents</strong></summary>

#### ONS2 navigation simulation

```bash
SIM_CONFIG62=/workspace/r2s2r/configs/go2_inspection_rm_62.yaml \
  docker compose -p isaac62 -f docker/compose.isaac62.yml up -d

ROBOT_TYPE=robomaster SIM_SPAWN_X=9.5 SIM_SPAWN_Y=1.5 SIM_SPAWN_YAW_DEG=0 \
  SIM_CONFIG62=/workspace/r2s2r/configs/go2_inspection_rm_62.yaml \
  docker compose -p isaac62 -f docker/compose.isaac62.yml up -d
```

#### Fast-RUA tabletop manipulation

```bash
# 1. Isaac Sim Franka Arm service on :18400
docker compose -p arm62 -f docker/compose.arm62.yml up -d

# 2. SAM3 segmentation service on :18300
python3 r2s2r/rua/sam3_hf_server.py --port 18300

# 3. Fast-RUA VLM service on :18080
python3 r2s2r/rua/vlm_server.py --port 18080

# 4. Run one autonomous episode
python3 -m r2s2r.rua.runner \
  --task real_table \
  --instruction "Put the red cube into the red box" \
  --camera-mode odin_plus_wrist --depth-mode mesh_depth --reset
```

For full model weights, asset paths, detailed startup order, scenarios, and troubleshooting, see [`docs/rua/deployment-and-quickstart.md`](docs/rua/deployment-and-quickstart.md).
</details>

---

## Quick Robot Switching

### Option A: Zero-Code Switch (Web Console or Env Var)

- **Web Console**: change the **Robot** dropdown (`Go2` / `RoboMaster` / `kinematic_car` / `Spot`) and click **Launch**.
- **CLI**: set `ROBOT_TYPE=robomaster` (or `go2` / `kinematic_car` / `spot`). `run_sim.py` automatically loads the matching robot geometry, sensor calibration, and teleop speed profile.

### Option B: Bring Your Own Robot (3 Steps)

1. **Export visual model**: convert your URDF/DAE mesh to `.usdz` via `tools/urdf_to_usdz.py` and place it in `DATASET_DIR`.
2. **Add a YAML block**: copy `r2s2r/configs/robomaster.yaml`, set `visual_usd`, `size`, `base_link_z_above_ground`, and `lidar_self_filter`.
3. **Register sensor calibration**: point `sensor_suite.calibration_dir` to your camera/LiDAR extrinsics folder.

> Full parameter reference, wheel spin setup, acceleration tuning, and RL policy integration are documented in [`docs/ons2/robot-customization.md`](docs/ons2/robot-customization.md).

---

## Contributing

The project accepts contributions of all kinds — bug reports with reproducible logs, simulator/bridge/Fast-RUA code improvements, new robots, sensors, converted Real2Sim scenes, additional Web Console languages, and bilingual documentation. Please read [`CONTRIBUTING.md`](CONTRIBUTING.md) for the fork-and-pull-request workflow, the quick map of where changes belong, local verification steps, and the large-asset/licensing rules every contributor must follow.

---

## License

This repository uses a strict two-track license: original code and configuration are released under [`Apache-2.0`](LICENSE) (with legacy third-party `ros1_ws` MIT code and `go2/moe_cts` Apache-2.0 code retaining their own notices), while scanned RoboMaster/scene assets and their committed derived navigation artifacts are released under [`CC BY-NC-SA 4.0`](DATA_LICENSE.md). The simulator only loads the `.usdz` assets as replaceable runtime data; the external GPLv3 `Odin-Nav-Stack2` (`ONS2`) remains a separate repository communicating through ROS 2/container boundaries and is not combined with or infected by the RM asset license. See [`LICENSE`](LICENSE) and [`DATA_LICENSE.md`](DATA_LICENSE.md) for the exact asset list, upstream attribution, isolation boundary, and third-party notices.
