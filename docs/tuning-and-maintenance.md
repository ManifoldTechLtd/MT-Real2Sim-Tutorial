# Tuning, Scene Conversion & Troubleshooting Guide

This guide covers 3DGS scene conversion, physics & sensor tuning, ROS 2 transport configuration, and common troubleshooting for **MT-Real2Sim (Isaac Sim 6.2)**.

---

## 1. Converting 3DGS + Mesh + PCD into a Sim Scene

> **Data acquisition**: the three input files (`3dgs.ply`, `mesh.ply`, `cloud.pcd`) are captured
> in the real world with the **ManifoldTech (留形科技) Q9000** scanner and trained/exported with
> **MindCloudX AI (XAI)** — see [`docs/q9000-scanning-guide.md`](q9000-scanning-guide.md) for the
> complete scanning-to-export walkthrough before converting.

Use the Web Console **Batch Scene Conversion** card (recommended):
1. Prepare a folder containing `(3dgs.ply, mesh.ply, map.pcd)` per scene.
2. Click **Scan** → verify scene names (lowercase letters, digits, underscores) → click **Start Batch Conversion**.
3. The pipeline automatically:
   - Converts `3dgs.ply` → NuRec `.nurec` via `docs/mt-r2s/mindx2isaacsim/ply_to_usdz.py`;
   - Converts `mesh.ply` + `map.pcd` → collision `mesh.usd` + 2D occupancy grid (`.pgm` / `.yaml`) via `tools/build_scan_scene.py`;
   - Packs `<name>_gaussroot.usdz` and wires `mesh.usd` into `gauss.usda` as an `invisible` Xform with `custom rel proxy = </World/mesh>`;
   - Generates `r2s2r/configs/go2_<name>_62.yaml`.

> **Why `mesh.usd` must be wired into `gauss.usda`**: NuRec 3DGS Volumes provide photorealistic RGB, while the invisible `mesh.usd` provides PhysX collision and RTX LiDAR geometry (`hideForCamera=True` prevents gray mesh from appearing in RGB).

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
- On Isaac Sim 6.2, legacy 5.1 custom solid-state USD configs (`odin1`, `mlxs`, `raster`, `scatter`) automatically fall back to the 6.2 `GenericModelOutput` annotator with `SENSOR + NONCOMPENSATED` + 120°×90° FOV crop and `max_points=45000` downsampling.
- In Foxglove 3D panel: set Fixed Frame to `map`, select `/odin1/cloud_slam`, and set Color mode to **`RGB (packed)`**.

### Depth (`/odin1/depth` & `/odin1/depth/color/compressed`)
- `/odin1/depth` is standard `16UC1` in millimeters (`0` = invalid). Because 3DGS Volumes do not write camera depth, `observation.py:fill_depth_from_lidar()` projects valid LiDAR world points onto empty depth pixels (~2 ms CPU, zero extra GPU rendering).
- In Foxglove:
  - Subscribe to `/odin1/depth/color/compressed` for instant 0–10 m Turbo visualization (rendered on-demand only when subscribed);
  - Or subscribe to `/odin1/depth` and manually set **Color map**, **Min: `0`**, **Max: `10000`** (default `Auto` maps `0–65535`, which makes 1–10 m appear dark blue/black).

---

## 4. ROS 2 FastDDS Transport & Bag Recording

- **Large Point Clouds**: Always export FastDDS large-message profile inside the ROS 2 container (`sim_bridge`, ONS2, and `ros2 bag record`):
  ```bash
  export FASTRTPS_DEFAULT_PROFILES_FILE=/ons2/ros2_ws/src/sim_bridge_ros2/config/fastdds_large_msg.xml
  ```
  This configures a 16 MB SHM segment, 4 MB SHM max message, and 4 MB UDP buffers (`UDP maxMessageSize=65500` for FastDDS 2.14 compatibility) to prevent point-cloud drops and `/scan` starvation.
- **Disk-Safe Bag Recording**: `tools/record_sim_bag.sh` records to `/tmp/bags` inside the container (never `/dev/shm`), probes publisher QoS in ~0.5 s via a single `rclpy` node, exports `.mcap` + `metadata.yaml` to the host output directory, and deletes the temporary container copy automatically.

---

## 5. Common Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| Point cloud / depth only hits flat ground | `gauss.usda` inside `*_gaussroot.usdz` does not reference `mesh.usd` (`0 个 mesh` in startup log) | Re-pack using Web Console batch converter (wires `mesh.usd` automatically) |
| `/odin1/cloud_slam` is uniform gray | `camera_color` image buffer empty or Foxglove color mode wrong | Ensure `bridge_node` is rebuilt (`colcon build --packages-select sim_bridge_ros2`) and select `RGB (packed)` in Foxglove |
| `/odin1/depth` looks dark blue / black in Foxglove | 16-bit full scale `0–65535` compresses 1–10 m into bottom 15% | Set Min `0` / Max `10000` on `/odin1/depth`, or view `/odin1/depth/color/compressed` |
| `/map` topic missing | Launched in `teleop` mode (does not start ONS2 / `map_server`) | Switch mode to `ons2` if navigation map is needed |
| Sim main loop frozen (>30 s no frame increment) | Rare Isaac Sim 6.2 RT2 stall | Web Console shows red freeze banner and captures thread stack + GPU snapshot; click **Restart** |
| Rebuild `sim_bridge_ros2` without restarting Isaac Sim | Only ROS 2 bridge changed | `docker exec isaac_nav_ros2 bash -lc "source /opt/ros/jazzy/setup.bash && cd /ons2/ros2_ws && colcon build --packages-select sim_bridge_ros2"` |
