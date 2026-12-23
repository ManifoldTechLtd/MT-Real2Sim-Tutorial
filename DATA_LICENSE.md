# Data & Asset License — CC BY-NC-SA 4.0

This repository uses a **two-track license**:

| Track | Applies to | License |
|---|---|---|
| **Code & configuration** | `r2s2r/`, `ros1_ws/`, `ros2_ws/`, `tools/`, `docker/`, configs, docs | **Apache-2.0** — see [`LICENSE`](LICENSE) |
| **Scanned / reconstructed assets** | 3DGS point clouds (`.ply`), scanned USDZ scenes, collision meshes, venue textures/meta, RoboMaster visual model (`.usdz`) | **CC BY-NC-SA 4.0** — this file |

## Covered assets (CC BY-NC-SA 4.0)

- RoboMaster (RM) venue: 3DGS scan → `inspection_rm_v2.usdz` (711 MB, distributed via
  Release), including the repacked Isaac Sim 6.2 runtime package
  `inspection_rm_v2_gaussroot.usdz` generated from it with `gauss.usda` as the USDZ root layer,
  plus the venue collision mesh and floor/spawn metadata (`assets/rm/scene/`).
- RM venue derived navigation/map/LUT/metadata artifacts committed in git:
  - `integrations/ons2/maps/inspection_rm_sim.pgm`
  - `integrations/ons2/maps/inspection_rm_sim.yaml`
  - `integrations/ons2/color_luts/inspection_rm_sim.npz`
  - `integrations/ons2/waypoints/inspection_rm_sim.yaml`
  - `assets/rm/scene/inspection_rm_meta.json`
- RoboMaster robot visual model: `robomaster_visual.usdz` (51 MB), converted from the
  open-source `pb2025_robomaster_robot_models` package and distributed via Release. The converted
  asset retains upstream PB2025/RoboMaster attribution; this repository's conversion does not
  claim ownership of the upstream robot design, textures, or trademarks.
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

## No Nested Licensing & Isolation from External GPLv3 ONS2

This repository intentionally keeps licensing boundaries explicit and non-nested:

1. **Two-track separation inside this repository.** Code and configuration are licensed under
   **Apache-2.0**, except for the legacy third-party subtrees already carrying their own upstream
   permissive notices (`ros1_ws` MIT code and `go2/moe_cts` Apache-2.0 code). Scanned/reconstructed
   RM data assets are licensed separately under **CC BY-NC-SA 4.0**. The simulator code only loads
   `.usdz` scene/model files at runtime as replaceable data inputs; it is not a derivative work of
   the RM assets. Neither license overrides, expands into, or “infects” the other track.
2. **External GPLv3 navigation stack isolation.** `Odin-Nav-Stack2` (`ONS2`) is an external,
   separately distributed GNU GPLv3 repository. This repository communicates with it only through
   ROS 2 topics, TF, and container/process boundaries. ONS2 does not include, embed, or redistribute
   the RM venue scan or RM-derived assets listed above, and this repository does not copy GPLv3 ONS2
   source code into its Apache-2.0 track. This separation avoids the GPLv3 vs. CC BY-NC-SA 4.0
   incompatibility that could arise if the two were combined into one derivative distribution.
3. **External runtime and model dependencies.** NVIDIA Isaac Sim 6.2, SAM3, Fast-RUA weights, and
   other upstream runtimes/models are not bundled in this repository. They must be obtained separately
   and remain subject to their respective upstream licenses and terms.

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

Large binaries are **not committed to git history**. They are published as **GitHub Release
attachments**, referenced from [`assets/rm/README.md`](assets/rm/README.md) with
their SHA-256 checksums:

| File | Size | SHA-256 |
|---|---:|---|
| `robomaster_visual.usdz` | 51 MB | `f4915246eaa82ff936ea04c7aa619682babcee41c169af69bf95c1d7ddf51852` |
| `inspection_rm_v2.usdz` | 711 MB | `af38697697b89afeae0808b91d726b84695e792027b023e49654a7f77d1c2672` |

- Git LFS was evaluated but is not used: the RM venue scan (711 MB) alone would exceed
  typical LFS storage/bandwidth quotas, and the code must stay clonable without LFS
  credentials. For forks that prefer LFS, see the note in `assets/rm/README.md`.

## 中文摘要

- **代码与配置（`r2s2r/`、`ros1_ws/`、`ros2_ws/`、`tools/`、`docker/` 等）**：
  Apache-2.0（见 [`LICENSE`](LICENSE)）。既有第三方子目录仍保留其原始宽松协议声明
  （`ros1_ws` 中的 MIT 代码、`go2/moe_cts` 中的 Apache-2.0 代码）。
- **扫描/重建资产（3DGS `.ply`、扫描 USDZ、碰撞体、场地贴图与元数据、RoboMaster 视觉模型）**：
  **CC BY-NC-SA 4.0（署名–非商业性使用–相同方式共享）**——其他 RM 战队、高校实验室可免费
  下载，用于算法训练与仿真测试，也可修改场馆光照/碰撞体；**不得用于商业售卖或商业培训**，
  修改后的场景发布时必须沿用相同协议并注明出处。
- **明确覆盖的 RM 资产**：`inspection_rm_v2.usdz` 及由其重打包生成的
  `inspection_rm_v2_gaussroot.usdz`；提交在 git 中的 RM 场地衍生导航/地图/LUT/元数据文件
  `integrations/ons2/maps/inspection_rm_sim.pgm`、`integrations/ons2/maps/inspection_rm_sim.yaml`、
  `integrations/ons2/color_luts/inspection_rm_sim.npz`、`integrations/ons2/waypoints/inspection_rm_sim.yaml`、
  `assets/rm/scene/inspection_rm_meta.json`；以及由上游 `pb2025_robomaster_robot_models`
  转换而来并保留上游署名的 `robomaster_visual.usdz`。
- **第三方权利声明**：本数据集为参赛团队/个人基于公开赛场采集的**第三方非官方重建资产**，
  与大疆创新（DJI）及 RoboMaster 组委会**无官方隶属关系**；赛场道具造型、视觉识别标签
  （装甲板/能量机关图案）与 Logo 的权利归赛事主办方及其各自所有者，本项目仅将其用于
  非商业的仿真研究用途，不随本项目授权。如有权利方异议，联系我们后会立即移除。

## 无嵌套授权及与外部 GPLv3 ONS2 的隔离

1. **仓库内部双轨隔离。** 代码与配置采用 **Apache-2.0**（既有第三方子目录仍保留其原始 MIT
   或 Apache-2.0 声明），扫描/RM 数据资产单独采用 **CC BY-NC-SA 4.0**。仿真器代码只是在运行时
   将 `.usdz` 作为可替换的数据输入加载，并非 RM 资产的衍生作品；两个协议互不覆盖、互不扩张，
   也不会相互“传染”。
2. **外部 GPLv3 导航栈隔离。** `Odin-Nav-Stack2`（`ONS2`）是独立分发的 GNU GPLv3 外部仓库。
   本仓库只通过 ROS 2 topic、TF 与容器/进程边界与其通信；ONS2 不包含、不嵌入、也不再分发上方
   RM 场地扫描及 RM 衍生资产，本仓库也不把 GPLv3 ONS2 源码复制进 Apache-2.0 代码轨。因此避免把
   二者合并成同一衍生分发而触发 GPLv3 与 CC BY-NC-SA 4.0 的不兼容。
3. **外部运行时与模型依赖。** NVIDIA Isaac Sim 6.2、SAM3、Fast-RUA 权重及其他上游运行时/模型
   均不随本仓库捆绑分发；用户需单独获取，并继续受各自上游许可证与条款约束。
