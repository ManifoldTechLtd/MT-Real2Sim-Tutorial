English | [简体中文](robot-customization.zh-CN.md)

# Robot Switching & Customization Guide

This document covers parameter tuning for built-in robots (`go2`, `robomaster`, `kinematic_car`, `spot`) and how to integrate a custom robot into **MT-Real2Sim (Isaac Sim 6.2)**.

---

## 1. Zero-Code Built-In Robot Switching

### Via Web Console (Recommended)
Open `http://127.0.0.1:8766` → **Launch Control** → select **Robot** (`go2` / `robomaster` / `kinematic_car` / `spot`) → click **Launch**. You can pick **Robot + Scene + Mode + Spawn (X, Y, Yaw)** all in the Web Console without touching any files or commands — see [`Launch Control details`](../guides/webui-guide.md#22-launch-control-details).

### Via Environment Variables (Optional, for CLI / Automation)
`docker/compose.isaac62.yml` forwards the following override variables to `r2s2r/run_sim.py`:

| Environment Variable | Description | Example |
|---|---|---|
| `SIM_CONFIG62` | Base scene YAML path inside container | `/workspace/r2s2r/configs/go2_inspection_rm_62.yaml` |
| `ROBOT_TYPE` | Overrides `quadruped.robot_type` | `robomaster`, `go2`, `kinematic_car`, `spot` |
| `SIM_SPAWN_X` | Overrides initial spawn X (meters) | `9.50` |
| `SIM_SPAWN_Y` | Overrides initial spawn Y (meters) | `1.50` |
| `SIM_SPAWN_YAW_DEG` | Overrides initial spawn yaw (degrees) | `150` |

When `ROBOT_TYPE=robomaster` is set on a `go2_*` scene YAML, `run_sim.py` automatically:
1. Loads the `robomaster:` geometry & visual block from `r2s2r/configs/robomaster.yaml`;
2. Switches `sensor_suite.calibration_dir` to `calibration/kinematic_car`;
3. Sets natural wheeled-vehicle teleop speeds (`linear_speed: 0.9`, `lateral_speed: 0.0`, `yaw_speed: 0.9`).

---

## 2. Adding a Custom Wheeled / Tracked Robot (`KinematicVehicle`)

> **Advanced / Research & Development** — this section applies only when integrating a custom vehicle type.

### Step 1: Convert Visual Model to USDZ
```bash
python3 tools/urdf_to_usdz.py --urdf /path/to/robot.urdf --out $DATASET_DIR/my_robot_visual.usdz
```

### Step 2: Configure Vehicle Parameters in YAML
Add a top-level section matching your robot name (see `r2s2r/configs/robomaster.yaml` as template):

```yaml
quadruped:
  robot_type: "robomaster"
  prim_path: "/World/Quadruped"
  position: [9.50, 1.50, 0.20]

robomaster:
  size: [0.49, 0.37, 0.33]             # Footprint [length, width, height] in meters
  base_link_z_above_ground: 0.20       # Base height above terrain hit point
  raycast_max_dist: 20.0
  max_climb_height: 0.25               # Maximum single-step climbable height
  visual_usd: "/dataset/robomaster_visual.usdz"
  visual_offset: [0.0, 0.0, -0.124]    # Align wheel bottoms with ground plane
  visual_scale: 1.0
  ignore_lateral: true                 # True for differential drive, false for holonomic

  # Acceleration / deceleration smoothing
  max_lin_accel: 1.2                   # m/s^2
  max_lin_decel: 1.8                   # m/s^2
  max_yaw_accel: 1.8                   # rad/s^2
  max_yaw_decel: 2.5                   # rad/s^2

  # Optional visual wheel rotation (link names inside USDZ)
  wheel_spin: true
  wheel_links: [front_left_wheel, front_right_wheel, rear_left_wheel, rear_right_wheel]
  wheel_radius: 0.076

  # RTX LiDAR self-hit bounding box filter (robot base frame)
  lidar_self_filter:
    enable: true
    x_half: 0.40
    y_half: 0.30
    z_min: -0.55
    z_max: -0.10
```

### Step 3: Sensor Calibration (`calibration_dir`)
Point `sensor_suite.calibration_dir` to a folder containing camera intrinsics and sensor-to-body extrinsics (e.g., `calibration/odin1_go2` or `calibration/kinematic_car`).

---

## 3. Quadruped RL Policy (`Go2` / `Spot`)

> **Advanced / Research & Development** — this section applies only when tuning quadruped policy parameters.

- **Go2**: Uses `Go2MoeCTSPolicy` (`r2s2r/core/go2_moe_policy.py`) with 200 Hz physics (`0.005 s`) and 50 Hz policy step (`0.02 s`).
- **Ground Alignment**: If the feet are slightly below the visible 3DGS floor surface, adjust `scene.ground_z_offset` (e.g. `0.00` to `+0.05`) without moving `scene.environment.position.z`, preserving map & point-cloud coordinates.
- **Third-Person Camera (`view_cam`)**: Configurable under `simulation:` in any scene YAML:
  ```yaml
  simulation:
    view_cam: true
    view_cam_offset: [-1.75, 0.0, 1.00]
    view_cam_pitch: -22.0
    view_cam_focal: 16.0
  ```
  `view_cam_offset` sets the camera position relative to the robot, `view_cam_pitch` the downward pitch angle in degrees, and `view_cam_focal` the focal length. Manual orbit/zoom adjustments in the viewport are preserved while the camera tracks the robot.
