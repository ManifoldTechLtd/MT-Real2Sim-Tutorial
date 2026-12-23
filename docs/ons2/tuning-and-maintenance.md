English | [简体中文](tuning-and-maintenance.zh-CN.md)

# Tuning, Scene Conversion & Troubleshooting Guide

This guide covers 3DGS scene conversion, physics & sensor tuning, ROS 2 transport configuration, and common troubleshooting for **MT-Real2Sim (Isaac Sim 6.2)**.

> **Scope**: normal conversion, launching, bag/video recording, and freeze restart all work directly in the Web Console — see the [`Web Console Visual Guide`](../guides/webui-guide.md). This document is for **deep tuning, Foxglove debugging, and ROS 2 development**.

---

## 1. Converting 3DGS + Mesh + PCD into a Sim Scene

> **Data acquisition**: the three input files (`3dgs.ply`, `mesh.ply`, `cloud.pcd`) are captured
> in the real world with the **ManifoldTech Q9000** scanner and trained/exported with
> **MindCloudX AI (XAI)** — see [`docs/guides/q9000-scanning-guide.md`](../guides/q9000-scanning-guide.md) for the
> complete scanning-to-export walkthrough before converting.

Use the Web Console **Batch Scene Conversion** card (recommended), or the equivalent CLI `python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch`:
1. Prepare a folder containing `(3dgs.ply, mesh.ply, cloud.pcd)` per scene.
2. Click **Scan** → verify scene names (lowercase letters, digits, underscores) → click **Start Batch Conversion**.
3. The pipeline automatically:
   - Converts `3dgs.ply` → NuRec `.nurec` via `docs/mt-r2s/mindx2isaacsim/ply_to_usdz.py`;
   - Converts `mesh.ply` + `cloud.pcd` → collision `mesh.usd` + 2D occupancy grid (`.pgm` / `.yaml`) via `tools/build_scan_scene.py`;
   - Packs `<name>_gaussroot.usdz` with the invisible collision mesh wired in (required for PhysX collision and RTX LiDAR);
   - Generates `r2s2r/configs/go2_<name>_62.yaml`.


---

## 2. Physics & Stair Proxy Tuning

Recommended PhysX settings under `scene.physics` in scene YAMLs:
```yaml
scene:
  use_default_ground: true      # Automatically hidden visually in 3DGS scenes
  ground_z_offset: -0.02        # Tune to align robot feet with visible 3DGS floor
  physics:
    collision_approximation: none
    contact_offset: 0.02
    rest_offset: 0.0
```

For steep scanned stairs where blind quadruped policies snag their feet, add invisible physical ramp proxies under `scene.collision_proxies` (zero impact on RGB or RTX LiDAR perception):
```yaml
scene:
  collision_proxies:
    - name: "stair_ramp_a"
      type: "ramp"
      x0: 10.75
      z0: 0.15
      x1: 12.00
      z1: -0.15
      y: 2.15
      width: 3.80
      thickness: 0.06
```

---

## 3. Sensor & Visualization Tuning

### RTX LiDAR (`/odin1/cloud_slam`)
- In Foxglove 3D panel: set Fixed Frame to `map`, select `/odin1/cloud_slam`, and set Color mode to **`RGB (packed)`**.

### Depth (`/odin1/depth` & `/odin1/depth/color/compressed`)
- `/odin1/depth` is standard `16UC1` in millimeters (`0` = invalid).
- In Foxglove:
  - Subscribe to `/odin1/depth/color/compressed` for instant 0–10 m Turbo color visualization (rendered on-demand only when subscribed);
  - Or subscribe to `/odin1/depth` and manually set **Color map**, **Min: `0`**, **Max: `10000`** (default `Auto` maps `0–65535`, which renders 1–10 m as dark blue/black).

---

## 4. ROS 2 FastDDS Transport & Bag Recording

- **Large Point Clouds**: Always export FastDDS large-message profile inside the ROS 2 container (`sim_bridge`, ONS2, and `ros2 bag record`):
  ```bash
  export FASTRTPS_DEFAULT_PROFILES_FILE=/ons2/ros2_ws/src/sim_bridge_ros2/config/fastdds_large_msg.xml
  ```
  This profile is required for reliable large point-cloud transport; without it, point clouds may drop and `/scan` may starve.
- **Bag Recording via CLI**: `tools/record_sim_bag.sh` records inside the container, exports `.mcap` + `metadata.yaml` to the host output directory, and removes the temporary container copy automatically.

> Everyday `.mcap` bag and `.mp4` viewport video recording can be done with one click in the Web Console **Recording** card (see [`Web Console guide — zone-by-zone panel reference`](../guides/webui-guide.md#21-zone-by-zone-panel-reference)); `FASTRTPS_DEFAULT_PROFILES_FILE` and `tools/record_sim_bag.sh` above are for CLI/development workflows.

---

## 5. Common Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| Point cloud / depth only hits flat ground | `gauss.usda` inside `*_gaussroot.usdz` does not reference `mesh.usd` (startup log reports zero mesh references) | Re-pack using Web Console batch converter (wires `mesh.usd` automatically) |
| `/odin1/cloud_slam` is uniform gray | `camera_color` image buffer empty or Foxglove color mode wrong | Ensure `bridge_node` is rebuilt (`colcon build --packages-select sim_bridge_ros2`) and select `RGB (packed)` in Foxglove |
| `/odin1/depth` appears dark blue / black in Foxglove | 16-bit full scale `0–65535` compresses 1–10 m into bottom 15% | Set Min `0` / Max `10000` on `/odin1/depth`, or view `/odin1/depth/color/compressed` |
| `/map` topic missing | Launched in `teleop` mode (does not start ONS2 / `map_server`) | Switch mode to `ons2` if navigation map is needed |
| Sim main loop frozen (>30 s no frame increment) | Rare Isaac Sim 6.2 RT2 stall | Web Console shows red freeze banner and captures thread stack + GPU snapshot; click **Restart** |
| Rebuild `sim_bridge_ros2` without restarting Isaac Sim | Only ROS 2 bridge changed | `docker exec isaac_nav_ros2 bash -lc "source /opt/ros/jazzy/setup.bash && cd /ons2/ros2_ws && colcon build --packages-select sim_bridge_ros2"` |
