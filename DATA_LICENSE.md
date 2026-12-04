# Data & Asset License — CC BY-NC-SA 4.0

This repository uses a **two-track license**:

| Track | Applies to | License |
|---|---|---|
| **Code & configuration** | `r2s2r/`, `ros1_ws/`, `ros2_ws/`, `tools/`, `docker/`, `start.sh`, configs, docs | **Apache-2.0** — see [`LICENSE`](LICENSE) |
| **Scanned / reconstructed assets** | 3DGS point clouds (`.ply`), scanned USDZ scenes, collision meshes, venue textures/meta, RoboMaster visual model (`.usdz`) | **CC BY-NC-SA 4.0** — this file |

## Covered assets (CC BY-NC-SA 4.0)

- RoboMaster (RM) venue: 3DGS scan → `inspection_rm_v2.usdz` (711 MB, distributed via
  Release), venue collision mesh, floor/spawn metadata (`assets/rm/scene/`).
- RoboMaster robot visual model: `robomaster_visual.usdz` (51 MB), converted from the
  open-source pb2025 RoboMaster robot model package; distributed via Release.
- Other scanned venues used for navigation testing, when distributed through Releases.

**Permissions** (Attribution–NonCommercial–ShareAlike 4.0):

- Other RoboMaster teams and university labs may download and use these assets **free of
  charge** for algorithm training and simulation testing;
- You may **modify** venue lighting / collision bodies / scene parameters for your own use;
- **No commercial use**: selling the assets, or using them in paid commercial training or
  services, is not permitted;
- **ShareAlike**: modified or republished versions of the venue/scene assets must keep the
  same license (CC BY-NC-SA 4.0) and credit this repository;
- Attribution: link to this repository and this file when redistributing.

Full legal text: <https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode>

## Third-party rights & disclaimer

> **Unofficial reconstruction.** The RoboMaster venue assets in this repository were
> reconstructed by the maintainers from a publicly accessible competition venue. This
> project is an independent, unofficial work: it is **not affiliated with, endorsed by,
> or sponsored by DJI / RoboMaster** or the RoboMaster Organizing Committee.
>
> Even where the maintainers hold copyright over the scan data itself, the designs of the
> venue props, the visual identification elements (armor plate and energy-mechanism
> patterns), and all logos and trademarks remain the property of the competition organizer
> and their respective owners. Those elements are reproduced here **only** to reproduce a
> realistic simulation environment for non-commercial research and competition training;
> they are not licensed by this project, and they must not be used for any commercial
> purpose. If you are a rights holder and object to the inclusion of these assets, please
> open an issue and we will remove them promptly.

## How the assets are distributed

Large binaries are **not committed to git history**. They are published as GitHub / GitLab
**Release attachments**, referenced from [`assets/rm/README.md`](assets/rm/README.md) with
their SHA-256 checksums:

- Git LFS was evaluated but is not used: the RM venue scan (711 MB) alone would exceed
  typical LFS storage/bandwidth quotas, and the code must stay clonable without LFS
  credentials. For forks that prefer LFS, see the note in `assets/rm/README.md`.

## 中文摘要

- **代码与配置（`r2s2r/`、`ros1_ws/`、`ros2_ws/`、`tools/`、`docker/`、`start.sh` 等）**：
  Apache-2.0（见 [`LICENSE`](LICENSE)）。
- **扫描/重建资产（3DGS `.ply`、扫描 USDZ、碰撞体、场地贴图与元数据、RoboMaster 视觉模型）**：
  **CC BY-NC-SA 4.0（署名–非商业性使用–相同方式共享）**——其他 RM 战队、高校实验室可免费
  下载，用于算法训练与仿真测试，也可修改场馆光照/碰撞体；**不得用于商业售卖或商业培训**，
  修改后的场景发布时必须沿用相同协议并注明出处。
- **第三方权利声明**：本数据集为参赛团队/个人基于公开赛场采集的**第三方非官方重建资产**，
  与大疆创新（DJI）及 RoboMaster 组委会**无官方隶属关系**；赛场道具造型、视觉识别标签
  （装甲板/能量机关图案）与 Logo 的权利归赛事主办方及其各自所有者，本项目仅将其用于
  非商业的仿真研究用途，不随本项目授权。如有权利方异议，联系我们后会立即移除。
