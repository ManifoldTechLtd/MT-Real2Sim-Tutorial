English | [简体中文](README.zh-CN.md)

# RoboMaster Model & RM Inspection Scene Assets

This directory documents the assets required by the RoboMaster differential-drive robot and the **RM inspection arena** (`inspectionMap` / `rm`) simulation. Large robot models and scene scans are distributed as release attachments rather than committed to git history; configuration, maps, and waypoints are versioned under `integrations/ons2/`.

Assets are licensed under **CC BY-NC-SA 4.0** (see [`DATA_LICENSE.md`](../../DATA_LICENSE.md) in the repository root).

## Directory Contents

| Path | Content | Size | Notes |
|---|---|---|---|
| `model/robomaster_visual.usdz` | PB2025 RoboMaster sentry visual model (DAE→USDZ, including armor-number textures) | 51 MB | Converted from the PB2025 SDF by `tools/urdf_to_usdz.py` |
| `scene/inspection_rm_meta.json` | Scene metadata (map resolution, floor height, spawn point) | 1 KB | Paired with `integrations/ons2/maps/inspection_rm_sim.*` |

## Large-File Distribution (Release Attachments, Not in Git)

| File | Size | SHA-256 |
|---|---|---|
| `robomaster_visual.usdz` (robot visual model) | 51 MB | `f4915246eaa82ff936ea04c7aa619682babcee41c169af69bf95c1d7ddf51852` |
| `inspection_rm_v2.usdz` (arena 3DGS + collision mesh) | 711 MB | `af38697697b89afeae0808b91d726b84695e792027b023e49654a7f77d1c2672` |

Distribution options, in priority order:

1. **GitHub Releases attachments** (currently used; avoids LFS quota and keeps repository clones lightweight)
2. Git LFS (**evaluated but not adopted** — the 711 MB scene scan exceeds typical LFS storage/bandwidth quotas and makes cloning depend on LFS credentials; if your fork prefers LFS, run `git lfs track "assets/rm/model/*.usdz"` and commit the corresponding files yourself)
3. Re-export from the original scan data (see [`docs/guides/q9000-scanning-guide.md`](../../docs/guides/q9000-scanning-guide.md))

## Regenerating the Visual Model

```bash
# Requires trimesh/pycollada/pxr from .pydeps-scene
PYTHONPATH=.pydeps-scene python3 tools/urdf_to_usdz.py \
  --urdf <pb2025_robomaster_robot_models>/sdf/pb2025_sentry_robot.sdf \
  --out assets/rm/model/robomaster_visual.usdz \
  --armor-texture <pb2025_robomaster_robot_models>/models/rm21_armor_module/materials/textures/small_num3.png \
  --skip-substr mid360 \
  --connector 0,0,0.24,0,0,0.41,0.045 \
  --spin-links front_left_wheel,front_right_wheel,rear_left_wheel,rear_right_wheel
```

Key converter flags:

- `--skip-substr mid360`: omits the mid360 LiDAR visual geometry (visual only; RTX LiDAR simulation is unaffected);
- `--connector 0,0,0.24,0,0,0.41,0.045`: adds a support column between the chassis top and the gimbal mount, which is absent in the source asset;
- `--spin-links <four wheel links>`: exports the wheels as independent nodes so they rotate at runtime;
- `--armor-texture`: applies the armor number texture.

As an alternative to the support column, `--link-offset gimbal_yaw,0,0,-0.0765` lowers the entire gimbal. The model is intended to be used with `visual_offset z=-0.124` in `robomaster.yaml`.

## Local Deployment (Required Before Use)

```bash
# After downloading the two USDZ release attachments:
export DATASET_DIR=<your_dataset_directory>
cp robomaster_visual.usdz inspection_rm_v2.usdz "$DATASET_DIR/"

# Optional verification against the SHA-256 values above
sha256sum "$DATASET_DIR/robomaster_visual.usdz" "$DATASET_DIR/inspection_rm_v2.usdz"
```

You can also use the repository one-click helper to initialize directories and copy downloaded assets:

```bash
./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets
```

For Isaac Sim 6.2, the helper also repacks `inspection_rm_v2.usdz` as `inspection_rm_v2_gaussroot.usdz` with `gauss.usda` as the USDZ root layer, without overwriting existing files.

## Launching RoboMaster + RM Arena

1. Place the release assets in `DATASET_DIR` as described above.
2. Start the Web Console with `python3 webui/server.py --port 8766` and open `http://127.0.0.1:8766`.
3. In **Launch Control**, select the `inspection_rm` scene, the `robomaster` robot, and the desired mode, then click **Launch**.

Teleoperation controls and waypoint missions are documented in [`docs/guides/webui-guide.md`](../../docs/guides/webui-guide.md).

## License & Third-Party Rights

- **Code and configuration** (including `tools/urdf_to_usdz.py`, `robomaster.yaml`, etc.): Apache-2.0 (repository-root `LICENSE`).
- **Assets** (robot visual model, arena 3DGS/USDZ, collision mesh, and scene metadata): **CC BY-NC-SA 4.0** (Attribution–NonCommercial–ShareAlike). Other RM teams and university laboratories may download them free of charge for algorithm training and simulation testing, and may modify arena lighting/collision geometry. They **must not be used for commercial sale or commercial training**; modified assets must be redistributed under the same license with attribution. Full terms: [`DATA_LICENSE.md`](../../DATA_LICENSE.md).
- **Unofficial statement**: this dataset is a **third-party unofficial reconstruction** created by competition participants/individuals from public venues. It has no official affiliation with DJI or the RoboMaster organizing committee. Rights in arena prop shapes, visual identification tags (armor plates / energy mechanism patterns), and logos belong to the event organizer and their respective owners; this project uses them only for non-commercial simulation research. If a rights holder objects, we will remove the material promptly after contact.
