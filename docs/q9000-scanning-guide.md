# Scanning Real-World Scenes with ManifoldTech Q9000 + MindCloudX AI

*使用留形科技 Q9000 与 MindCloudX AI（XAI）扫描真实场地并一键构建 1:1 仿真环境*

This guide explains how to capture a real-world site with the **ManifoldTech (留形科技) Q9000** 3D scanner,
train/export the data with **MindCloudX AI (XAI)**, and convert it into a photorealistic Isaac Sim 6.2
scene for MT-Real2Sim in one click.

---

> **Out-of-the-box default scene / 开箱自带场景**: You do **not** need a scan to get started —
> the repository ships with a default **RM competition arena `.usdz`** scene featuring stairs,
> flat ground, slopes/ramps, and obstacles. Use it to try out the simulator and validate your
> navigation/perception algorithms first, then follow this guide when you are ready to scan
> your own spaces.
> （仓库默认自带一套 RM 比赛场地仿真环境（含楼梯、平地、斜坡、障碍物等典型地形），
> 未扫描自己的场地前可直接用默认场地开箱上手；需要构建自己的真实场景时再按本教程操作。）

## 1. Scan the site with Q9000 + MindCloud Go

1. Power on the **Q9000** and pair it with the **MindCloud Go** mobile app.
2. Walk the site at a steady pace, keeping the scanner level; close the loop where possible
   and cover all areas the robot should later navigate (corridors, stairs/ramps, open halls).
3. Finish the scan in MindCloud Go and verify the preview coverage before uploading.

## 2. Upload and train on MindCloudX AI (XAI)

1. Upload the scan project to **MindCloudX AI** at <https://mindcloudx.ai/>.
2. Start a training/reconstruction job in the XAI console and wait for completion.
3. Export the following three files (export them **Z-up**):

   | File | Content | Used for |
   |---|---|---|
   | `3dgs.ply` | 3D Gaussian Splatting visual model | Photorealistic NuRec rendering |
   | `mesh.ply` | Reconstructed surface mesh | PhysX collision + RTX LiDAR geometry |
   | `cloud.pcd` | Dense point cloud | 2D occupancy map generation + color LUT |

## 3. Organize the map pack

Create one folder per scene inside a map-pack directory, e.g.:

```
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

## 4. One-click batch conversion

1. Start the Web Console (`python3 webui/server.py --port 8766`) and open <http://127.0.0.1:8766>.
2. In **Batch Conversion**, point the root directory at your map-pack folder and click **Scan**.
3. Verify/adjust the auto-suggested scene names, then click **Start Batch Conversion**.
4. For each dataset the pipeline automatically produces:
   - a NuRec 3DGS volume wired into `<name>_gaussroot.usdz`,
   - an invisible `mesh.usd` collision/LiDAR proxy,
   - a 2D occupancy map (`.pgm` / `.yaml`) for ONS2 navigation,
   - a ready-to-launch scene config (`go2_<name>_62.yaml`).
5. The new scenes appear in the **Launch Control** scene dropdown — pick a scene, robot,
   and mode, then click **Launch**.

## Tips

- For multi-floor buildings scan each floor as a separate dataset; convert them in one batch.
- After conversion you may hand-edit the generated `.pgm` to denoise the 2D map — restart the
  simulation for changes to take effect.
- Detailed conversion internals and troubleshooting: [`tuning-and-maintenance.md`](tuning-and-maintenance.md).
