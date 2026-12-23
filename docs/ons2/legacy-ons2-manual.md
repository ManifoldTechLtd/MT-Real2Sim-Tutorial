English | [简体中文](legacy-ons2-manual.zh-CN.md)

# ONS2 Navigation Simulation Guide

> Applies to: **Isaac Sim 6.2 + ROS 2 Jazzy + ONS2 + Web Console**.
>
> All standard operations — scene conversion, spawn selection, launching, waypoint navigation, and data recording — are performed in the Web Console (`http://127.0.0.1:8766`) without command-line usage or manual YAML editing. The CLI and advanced configuration in Section 4 are intended only for custom scripting, headless deployment, and deep tuning.

---

## 1. Standard Workflow (Web Console)

**Step 1: Initialize the environment (first time only)**

```bash
./scripts/setup.sh --all
python3 webui/server.py --port 8766
```

Open `http://127.0.0.1:8766` in a browser. Panel-by-panel documentation is available in the [`Web Console Visual Guide`](../guides/webui-guide.md).

**Step 2: Convert Q9000 scan scenes and navigation maps**

In the "**Batch Scene Conversion (Q9000 → Sim)**" panel, select the exported `map-pack` directory, click "**Scan**" to confirm the scene list, then click "**Start Batch Conversion**". Outputs include `*_gaussroot.usdz`, the 2D navigation map `.pgm/.yaml`, and the default scene configuration (including the automatic spawn point). See [`Q9000 Scanning & Conversion Guide §5`](../guides/q9000-scanning-guide.md#5-option-a--one-click-web-console-batch-conversion).

**Step 3: Select scene and spawn point, then launch**

Switch to the **Navigation Sim (ONS2)** workspace in the top bar. In the "**Launch Control**" panel, select the scene, robot (`Go2` / `RoboMaster` / `kinematic_car` / `Spot`), and mode (`ons2`). Leaving the spawn fields empty uses the default spawn point generated during conversion; to customize it, pick a position and heading on the interactive map and click "**Use Last Waypoint**". Click "**Launch**" to start the simulation. See [`Web Console Guide §2.2 Launch Control`](../guides/webui-guide.md#22-launch-control-details).

**Step 4: Waypoint navigation and data recording**

Left-click on the interactive map and drag the desired heading to add a waypoint, then click "**Run Last Point Only**" or "**Start Continuous Mission**" to start autonomous navigation. To record a `.mcap` ROS 2 bag or an `.mp4` viewport video, use the start/stop buttons in the "**Recording**" panel. See [`Web Console Guide §2.3 Waypoint Missions`](../guides/webui-guide.md#23-waypoint-mission-workflow).

---

## 2. Spawn Point Configuration

### 2.1 Default Spawn Point

Scene conversion automatically aligns the floor height and generates a default spawn point in navigable free space (written to `r2s2r/configs/go2_<name>_62.yaml`). Leave the spawn fields empty at launch to use this default; no manual coordinate calculation is required.

### 2.2 Specifying a Spawn Point via the Web Console Interactive Map

1. In the "Waypoint Missions" panel, click "**Load/Refresh Map**" to load the 2D map;
2. Left-click the target spawn position and drag out the desired heading;
3. In the "Launch Control" panel, click "**Use Last Waypoint**", then click "**Launch**";
4. While running, click "**Teleport to Spawn**" at any time to return the robot to that spawn point.

See [`Launch Control details`](../guides/webui-guide.md#22-launch-control-details) and [`Waypoint mission workflow`](../guides/webui-guide.md#23-waypoint-mission-workflow).

### 2.3 Locating Coordinates in the Isaac Sim Viewport

1. In the Isaac Sim **Stage** panel on the right, select the robot rigid body (e.g. `/World/Quadruped`);
2. Press **`F`** to center the camera on it;
3. Move the robot to the target position using the translation gizmo;
4. Read the coordinates under **Property → Transform → Translate (X, Y, Z)** and enter them into the Web Console spawn `(X, Y)` or the scene YAML.

Constraints:

- Move only the robot rigid body; moving the entire USDZ scene misaligns the 3D scene with the 2D navigation map;
- In multi-level or steep-ramp scenes, if the horizontal fallback ground obstructs the robot, set `use_default_ground` to `false` in the scene YAML.

---

## 3. Simulation vs. Real-Robot Comparison

| | Simulation | Real robot |
|---|---|---|
| Scene | USDZ | Real site |
| Localization | Simulated pose | Odin localization |
| 2D map | PGM/YAML | PGM/YAML |
| Relocalization map `.bin` | Not required | Configured per Odin driver requirements |
| Control | Simulated `/cmd_vel` | Real chassis |

The real-robot `map.bin` is produced by the Odin driver/mapping pipeline. When generating real-robot PGM/YAML with `pcd_to_pgm.py`, set the slicing range according to the actual LiDAR mounting height; PCD/PGM/YAML/BIN must share the same base name (the YAML `image` field must match). The simulation spawn point must not be reused as the real-robot spawn/localization position.

---

## 4. CLI and Advanced Configuration (Optional)

> This section is intended for custom scripting, headless deployment, and deep tuning. It is not required for standard use.

### 4.1 CLI Scene Conversion & Height-Band Parameters

The Web Console batch conversion internally invokes `tools/convert_q9000_scene.py` (orchestration) and `tools/build_scan_scene.py` (per-scene conversion). For automation or custom parameters, use the CLI directly:

```bash
python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch
```

Main height-band parameters of `tools/build_scan_scene.py`:

| Parameter | Meaning |
|---|---|
| `--fixed-floor` | Z height of the target floor in the original point cloud; the ground is estimated automatically when omitted. For multi-floor/atrium sites, read `floor_z` from `*_meta.json` or measure it in a point-cloud viewer and pass the value here |
| `--min-height` / `--max-height` | Obstacle height range relative to the floor, defaults `0.30 / 0.90` m |
| `--free-min` / `--free-max` | Traversable height range relative to the floor, defaults `-0.30 / 3.00` m |
| `--resolution` | Meters per occupancy cell, default `0.05`; use `0.1` for large maps |

Output file reference (`*_sim.pgm/.yaml`, `*_meta.json`) and coordinate-consistency requirements are documented in [`Tuning, Scene Conversion & Troubleshooting`](tuning-and-maintenance.md).

### 4.2 Optional: Point-Cloud Fallback Color LUT

Required only when `/odin1/cloud_slam` points outside camera coverage need fallback colors:

```bash
python3 tools/build_color_lut.py \
  --pcd <scene>/cloud.pcd \
  --out integrations/ons2/color_luts/<scene>_sim.npz \
  --voxel 0.1 --stride 2 --max-points 25000000 \
  --translation 0 0 <scene_position_z>
```

`--translation` must exactly match the X/Y/Z of `scene.environment.position` in the scene YAML; the file name must match the map name `<scene>_sim`. The system operates normally without this file (uncovered points use the default color).

### 4.3 Optional: Foxglove 3D Inspection & Preset Waypoint Files

Connect Foxglove Studio to port `:8765` on the local machine and open the 3D panel:

- `/odin1/cloud_slam`: set color mode to **`RGB (packed)`** and field to **`rgb`**;
- `/odin1/depth/color/compressed`: view the color depth image directly;
- `/map`: inspect the 2D occupancy grid.

Preset waypoint file method: create `integrations/ons2/waypoints/<scene>.yaml`:

```yaml
waypoints:
  - {name: P1, x: 1.0, y: 0.0, yaw: 0.0, dwell_sec: 2.0}
  - {name: P2, x: 2.0, y: 1.0, yaw: 1.57, dwell_sec: 2.0}
```

The coordinates are format examples only and must be replaced with safe positions in the actual map (`yaw` in radians). Send the mission with:

```bash
bash integrations/ons2/waypoints/send_waypoints.sh --runtime ros2 --scene <scene>
```

### 4.4 Common Troubleshooting

| Symptom | What to check |
|---|---|
| No viewport image for an extended period after launch | First launch requires 3–5 minutes for NuRec loading and shader compilation; monitor progress in the "Event Log & Freeze Diagnostics" panel and use one-click diagnostics/restart if necessary |
| Spawn unusable / `START_OCCUPIED` | Whether the spawn is in the white area of the map with sufficient clearance from obstacles; prefer the default spawn or re-select on the interactive map |
| Robot falls through the floor or is ejected after spawning | Check `scene_position_z`, spawn height, and collision ground in the scene YAML; for multi-level scenes confirm the `use_default_ground` setting |
| Map and point cloud misaligned | Whether the map, scene, and spawn originate from the same project; whether the USDZ was moved without shifting the map and spawn correspondingly |
| Low simulation frame rate | Reduce camera resolution/rate or GUI resolution |
| TF expired or pose jumps | Navigation nodes must use the simulation clock; avoid sharing a ROS 2 domain with other ROS 2 systems |

---

> Integration details for the ONS2 navigation stack are documented in [`integrations/ons2/README.md`](../../integrations/ons2/README.md). Use only scan data you are authorized to use, and comply with the licensing requirements of the site owner and data provider.
