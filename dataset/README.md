English | [简体中文](README.zh-CN.md)

# Dataset Directory

This directory is the default scene-file location read by the simulator (`DATASET_DIR`). Docker mounts it
read-only at `/dataset` inside the containers, and scene configurations reference files through container
paths such as `/dataset/<scene>.usdz`.

## Status

Only this README, `README.zh-CN.md`, and the `.gitkeep` placeholder are tracked in git. **No scan data is
included in the repository.** Large scans, USDZ scenes, and color LUTs are distributed outside git history
as release attachments (see [`assets/rm/README.md`](../assets/rm/README.md) for file names, sizes, and
SHA-256 checksums).

## Expected Layout

After the release assets are placed here, the directory typically contains:

```text
dataset/
├── README.md
├── README.zh-CN.md
├── .gitkeep
├── inspection_rm_v2_gaussroot.usdz   # RM arena scene for ONS2 navigation
├── robomaster_visual.usdz            # RoboMaster visual model
└── rua_table_gaussroot.usdz          # Tabletop scene for Fast-RUA manipulation
```

- Scene configurations reference files by container path, for example
  `scene.environment.usdz_path: "/dataset/inspection_rm_v2_gaussroot.usdz"`.
- 2D maps, waypoint missions, and color LUTs are stored separately; see the table below.
- Do not commit files from this directory except the READMEs.

| Asset | Location | Tracked in git |
|---|---|---|
| USDZ scene (visuals + collision) | `dataset/` | no |
| 2D navigation map (PGM/YAML) | `integrations/ons2/maps/` | yes (small maps) |
| Preset waypoint missions | `integrations/ons2/waypoints/` | yes |
| Color LUT (`.npz`) | `integrations/ons2/color_luts/` | no |

## First Run

Use the repository setup helper to initialize directories and copy downloaded release assets:

```bash
./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets
python3 webui/server.py --port 8766
```

Then open `http://127.0.0.1:8766` and use the **Launch Control** panel in the Web Console to select the
scene, robot, and mode. The complete workflow is documented in
[`docs/guides/webui-guide.md`](../docs/guides/webui-guide.md); converting a custom Q9000 scan into a USDZ
scene, PGM/YAML map, and configuration is documented in
[`docs/guides/q9000-scanning-guide.md`](../docs/guides/q9000-scanning-guide.md).

If the directory is empty, the simulator still starts, but the environment contains no scanned scene.

Use only scan data you are entitled to use, and follow the authorization requirements of the site owner and
data provider.
