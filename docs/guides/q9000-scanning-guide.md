English | [简体中文](q9000-scanning-guide.zh-CN.md)

# Q9000 Scanning & One-Click Scene Conversion Guide

This guide takes a brand-new user from a real-world scan captured with the **ManifoldTech Q9000 (or Pocket series scanners)** to a ready-to-run MT-Real2Sim scene. The input is a **MindCloudX AI (XAI)** export containing `3dgs.ply`, `mesh.ply`, and usually `cloud.pcd`; the output is a photorealistic Isaac Sim 6.2 scene with collision geometry and, for navigation, a 2D occupancy map.

---

## 0. Start Without Scanning Anything

You do **not** need your own scan to try MT-Real2Sim:

- **ONS2 navigation** can start from the built-in RM competition arena (`inspection_rm_v2_gaussroot.usdz`), which includes stairs, ramps, flat ground, and obstacles.
- **Fast-RUA manipulation** uses the scanned tabletop scene `real_table` (`rua_table_gaussroot.usdz`).

Use those first to validate Docker, GPU rendering, the Web Console, and your algorithms. Return to this guide when you want to reproduce your own room, lab, office, or tabletop.

---

## 1. Scan the Site with Q9000 + MindCloud Go

1. Power on the **Q9000** and pair it with the **MindCloud Go** mobile app.
2. Walk slowly and steadily, keeping the scanner roughly horizontal with a slight tilt to cover every area the robot needs to operate in (contact ManifoldTech technical support for detailed scanning guidance).
3. Close loops whenever possible: walk back and forth along all key paths during capture, and return to a previously scanned spot before finishing so the reconstruction can correct drift.
4. Finish the scan in MindCloud Go and inspect the preview for missing walls, stairs, tabletop surfaces, or reflective-area artifacts before uploading.

## 2. Reconstruct and Export on MindCloudX AI

1. Upload the scan project to **MindCloudX AI**: <https://mindcloudx.ai/> (recommended; you can also contact ManifoldTech for MindCloud Studio processing).
2. Start the reconstruction/training job and wait for completion.
3. Export the scene in a **Z-up metric coordinate frame**.
4. Download these files:

   | File | Content | Used for |
   |---|---|---|
   | `3dgs.ply` | 3D Gaussian Splatting visual model | Photorealistic NuRec rendering |
   | `mesh.ply` | Reconstructed triangle surface mesh | PhysX collision + RTX LiDAR geometry |
   | `cloud.pcd` | Dense point cloud | 2D occupancy map generation + vertex-color lookup |

> **Important**: the conversion assumes metric units and Z-up coordinates. If the scene appears rotated or vertically offset, first verify the export orientation and scale in MindCloudX AI.

---

## 3. Arrange the Export Folder

The scanner accepts both layouts used by the Web Console batch converter and `tools/convert_q9000_scene.py`.

### Layout A — One subfolder per scene (recommended)

```text
map-pack/
├── my_site_1f/
│   ├── 3dgs.ply
│   ├── mesh.ply
│   └── cloud.pcd
└── my_site_2f/
    ├── 3dgs.ply
    ├── mesh.ply
    └── cloud.pcd
```

The subfolder name becomes the suggested scene name.

### Layout B — Flat files with a shared prefix

```text
map-pack/
├── my_site_3dgs.ply
├── my_site_mesh.ply
├── my_site.pcd
├── office_3dgs.ply
├── office_mesh.ply
└── office.pcd
```

For flat files, the `.pcd` stem must appear inside the matching `3dgs` and `mesh` filenames, matching `webui/server.py:scan_convert_sets`.

### Scene naming rules

Final scene names must match:

```text
[a-z0-9_]{2,40}
```

Use lowercase letters, digits, and underscores only. Good examples: `lab_1f`, `office`, `real_table_v2`.

---

## 4. Install Conversion Dependencies

Recommended:

```bash
./scripts/setup.sh --install-python --with-converter
```

Equivalent direct command:

```bash
python3 -m pip install -r docs/mt-r2s/mindx2isaacsim/requirements.txt
```

Verify the host Python environment:

```bash
python3 tools/convert_q9000_scene.py --check-deps
```

The checker verifies `numpy`, `plyfile`, `open3d`, `pxr` (`usd-core`), `scipy`, and `msgpack`.

---

## 5. Option A — One-Click Web Console Batch Conversion

1. Start the Web Console:
   ```bash
   python3 webui/server.py --port 8766
   ```
2. Open <http://127.0.0.1:8766>.
3. Open **Batch Conversion**.
4. Enter the path to your `map-pack` folder and click **Scan**.
5. Check the detected triplets and edit suggested scene names if necessary.
6. Click **Start Batch Conversion** and wait for every scene to finish.

For each navigation scene, the pipeline produces four kinds of artifacts automatically:

1. `<name>_gaussroot.usdz` in the dataset directory — NuRec 3DGS plus an invisible collision/LiDAR mesh proxy;
2. `<name>_sim.pgm` and `<name>_sim.yaml` in `integrations/ons2/maps/` — the ONS2 occupancy map;
3. `r2s2r/configs/go2_<name>_62.yaml` — the ready-to-launch Isaac Sim scene config;
4. `<name>_build/` intermediates and conversion logs for debugging.


---

## 6. Option B — One-Line CLI Conversion

### Convert one explicit scene

```bash
python3 tools/convert_q9000_scene.py \
  --name my_site \
  --gauss /path/to/3dgs.ply \
  --mesh /path/to/mesh.ply \
  --pcd /path/to/cloud.pcd
```

### Convert a complete map pack

```bash
python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch
```

### Preview detection and outputs without converting

```bash
python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch --dry-run
```

### Convert a scanned tabletop for Fast-RUA

```bash
python3 tools/convert_q9000_scene.py \
  --input-dir ./table-export \
  --name real_table_v2 \
  --mode tabletop
```

Tabletop mode still packs `<name>_gaussroot.usdz`. It prints the exact `real_table` wiring snippet for `r2s2r/configs/franka_rua_62.yaml` — `task: real_table` plus `scene_usdz: /dataset/<name>_gaussroot.usdz` — without overwriting that file. `scene_position` is optional for aligning the exported scan origin. If a `.pcd` is present, the full mesh + map pipeline still runs; use `--no-map` when you only need collision geometry.

---

## 7. Launch and Verify the Converted Scene

### ONS2 navigation

1. Restart or open the Web Console.
2. Select the generated scene (`go2_<name>_62`) in **Launch Control**.
3. Choose the robot and `ons2` or `teleop` mode.
4. Launch and verify:
   - RGB uses the photorealistic NuRec 3DGS scene;
   - RTX LiDAR and depth hit the invisible mesh rather than passing through the world;
   - `/map` appears in ONS2 mode;
   - the robot spawns on a free area and the visible floor aligns with its feet.

### Fast-RUA tabletop

1. Copy or keep the generated `<name>_gaussroot.usdz` in the dataset directory mounted as `/dataset`.
2. Use `task: real_table` for scanned-tabletop experiments.
3. Add or update `scene_usdz: /dataset/<name>_gaussroot.usdz` in `r2s2r/configs/franka_rua_62.yaml` as printed by the converter; tune `scene_position` only if the exported scan origin needs alignment.
4. Confirm that Franka collision and Odin1 depth both see the tabletop mesh.

---

## 8. Common Pitfalls

| Symptom | Likely cause | Fix |
|---|---|---|
| Scene appears sideways or upside down | Export was not Z-up | Re-export from MindCloudX AI with Z-up metric coordinates |
| Converter cannot find files | Filenames do not follow the flat-prefix rule or files are not inside per-scene subfolders | Use Layout A or rename files using Layout B |
| Scene name rejected | Uppercase letters, spaces, hyphens, or too short/long | Use `[a-z0-9_]{2,40}` such as `lab_1f` |
| Point cloud/depth only hits flat ground | `mesh.usd` was not wired into `gauss.usda` | Repack with the Web Console or CLI converter; do not manually copy only the NuRec USDZ |
| RGB looks correct but the robot falls through | Missing invisible collision mesh | Verify `<name>_gaussroot.usdz` contains `mesh.usd` and the `proxy` relationship |
| `/map` missing | Scene was converted without `.pcd`, `--no-map` was used, or navigation launched in `teleop` mode | Provide `cloud.pcd`, rerun without `--no-map`, or switch to `ons2` mode |
| Floor height is slightly wrong | Scan floor estimate or `ground_z_offset` mismatch | Adjust `scene.ground_z_offset` in the generated scene YAML |
| `pxr` import fails | `usd-core` is not installed | Run `python3 -m pip install -r docs/mt-r2s/mindx2isaacsim/requirements.txt` |

For conversion internals and maintenance procedures, continue with [`tuning-and-maintenance.md`](../ons2/tuning-and-maintenance.md).
