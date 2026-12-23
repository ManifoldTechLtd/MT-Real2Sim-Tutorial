[English](README.md) | 简体中文

# MT-Real2Sim（Isaac Sim 6.2）

![version](https://img.shields.io/badge/version-0.2.1-blue) [![项目主页](https://img.shields.io/badge/%E9%A1%B9%E7%9B%AE%E4%B8%BB%E9%A1%B5-Project_Page-16a34a)](https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/?lang=zh) [![ONS2 导航仓库](https://img.shields.io/badge/ONS2-%E5%AF%BC%E8%88%AA%E4%BB%93%E5%BA%93-6366f1)](https://github.com/ManifoldTechLtd/Odin-Nav-Stack2) [![导航 Wiki](https://img.shields.io/badge/%E5%AF%BC%E8%88%AA_Wiki-%E5%9C%A8%E7%BA%BF%E7%99%BE%E7%A7%91-ea580c)](https://nav-wiki.netlify.app/en/entries/mt-real2sim-tutorial.html)

<p align="center">
  <img src="asset/display/mt_r2st_logo.jpg" alt="MT-Real2Sim logo" height="80">
</p>

<p align="center">
  <a href="https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/#video"><img src="asset/display/mt_r2s.gif" alt="MT-Real2Sim — Isaac Sim 6.2 仿真演示" width="100%"></a><br>
  <sub>点击前往项目主页观看完整 720p 有声演示视频</sub>
</p>

> **完整演示视频（ONS2 + Fast-RUA）**：[前往项目主页观看](https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/#video) | **项目主页**：<https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/> | **ONS2 导航仓库**：<https://github.com/ManifoldTechLtd/Odin-Nav-Stack2> | **导航 Wiki**：<https://nav-wiki.netlify.app/en/entries/mt-real2sim-tutorial.html>

**MT-Real2Sim** 是基于 **Isaac Sim 6.2（RT2 + NuRec 3DGS）↔ ROS 2 Jazzy** 的 Real2Sim 具身智能框架。它在同一套仿真核心上覆盖两条路线：面向照片级 1:1 扫描场景的 **ONS2 移动导航**，以及结合双 Odin1 RGB-D 感知、持久 Python Harness 的 **Fast-RUA 桌面操作**。

> **无需实体机器人，开箱即用——在 1:1 照片级真实场景中，一键部署并验证导航、感知、操作与具身智能算法。**

---

## 最新更新

- `[2026-12-19]` `[v0.2.1]` **Fast-RUA Real2Sim 桌面操作**：基于 `Fast-RUA-4B-SFT` 零样本执行（兼容 `27B-RL`），保留原始持久 Python Harness 工具调用、双 Odin1 RGB-D 感知与定量 episode 记录。
- `[2026-12-19]` `[v0.2.1]` **双 Odin1 Franka Real2Sim 基准与扫描实景桌面**：`real_table` 使用 `rua_table_gaussroot.usdz`、`OdinPoseTracker`、`single_odin` / `odin_plus_wrist` 与 `mesh_depth` / `lidar_depth` 感知契约。
- `[2026-12-19]` `[v0.2.1]` **RUA Web 控制台工作区**：一键启动 Arm Sim `:18400` + SAM3 `:18300` + VLM `:18080`，三路实时视频、手动机械臂控制、逐轮推理轨迹、episode 回放、基准导出与高清录制。
- `[2026-12-17]` `[v0.2.0]` **Isaac Sim 6.2 + RT2 + NuRec 3DGS**：照片级 3DGS 渲染搭配不可见 `mesh.usd` 碰撞与激光网格，1:1 还原真实场景。
- `[2026-12-17]` `[v0.2.0]` **中英文双语 Web 控制台（EN / 中文）**：一键启停、自定义启动起点 `(X, Y, Yaw)`、批量建场景、Bag/录屏录制及航点控制。
- `[2026-12-17]` `[v0.2.0]` **RoboMaster 哨兵差速车与运动学加减速平滑**：PB2025 视觉模型搭配加减速惯性平滑，完整接入 ONS2 导航栈。
- `[2026-12-17]` `[v0.2.0]` **第三人称跟随相机**：`view_cam` 稳定跟随机器人，并保留视口中的手动旋转与缩放。

---

## 系统架构流程图

### 路线 1 — 移动导航（`ONS2`）

<p align="center"><img src="asset/display/ons2_architecture_en.jpg" alt="MT-Real2Sim ONS2 导航架构" width="100%"></p>

**图 1. ONS2 移动导航架构。** 数据自底向上流经四个水平层：**(1)** 真实世界 Q9000 扫描并由 MindCloudX AI 重建，**(2)** Isaac Sim 6.2 3DGS 照片级渲染与 mesh 几何物理检测，**(3)** ROS 2 Jazzy 中间件层，`sim_bridge_ros2` 以与真实机器人完全一致的 `/odin1/*` 话题和 TF 接入 ONS2 导航栈，以及 **(4)** Web 控制台与 Foxglove Studio 操作/观测层。在 Sim-to-Real 边界，真机 Odin1 驱动只需替换 `sim_bridge_ros2`，导航算法栈保持不变。

<details>
<summary><strong>ONS2 算法架构</strong></summary>
<p align="center"><img src="asset/display/ons2_algorithm_en.png" alt="ONS2 算法内部架构" width="100%"></p>

**ONS2 算法内部架构。** Odin1 感知输入驱动带盲区记忆的全局 A* 规划与 NeuPAN 局部 MPC 避障，由任务调度管理统一协调——这套导航栈无需修改即可直接在真实机器人上运行。
</details>

### 路线 2 — 桌面操作（`Fast-RUA`）

<p align="center"><img src="asset/display/rua_architecture_en.jpeg" alt="Fast-RUA 全栈系统架构" width="100%"></p>

**图 2. Fast-RUA 全栈桌面操作架构。** 四层系统包括：**(1)** Real2Sim 扫描桌面场景，**(2)** Isaac Sim 6.2 Franka 与双 Odin1 RGB-D 感知，由 `:18400` Arm Sim 暴露，**(3)** Fast-RUA 算法层——`:18300` SAM3 分割、`:18080` VLM 服务、持久 Python Harness 与 `OdinRecorder`，以及 **(4)** `:8766` 中英文 Web 控制台。系统由两条双向总线连接：用于观测/动作的 Sim↔Algo HTTP 总线，以及用于控制、实时状态和 episode 记录的 Algo↔Web REST/artifact 总线。

<details>
<summary><strong>Fast-RUA 原始闭环推理流程</strong></summary>
<p align="center"><img src="asset/display/rua_inference_en.jpeg" alt="Fast-RUA 原始闭环推理流程图" width="100%"></p>

**图 3. Fast-RUA 原始闭环推理。** 任务提示、Python API 契约、实时相机观测和历史工具反馈输入本地非思考型 VLM（`Fast-RUA-4B-SFT`）。模型向持久 Harness 输出简洁 Python 工具调用（`find/measure/goto/arc/gripper/look`），由 Harness 执行并把 RGB-D 观测、机器人状态、stdout 或错误返回给第 `t+1` 轮。
</details>

<details>
<summary><strong>Fast-RUA 后训练流程 — SFT + 在线 GRPO RL</strong></summary>
<p align="center"><img src="asset/display/rua_training_en.jpeg" alt="Fast-RUA SFT 与 GRPO 强化学习流程" width="100%"></p>

**图 4. Fast-RUA 后训练流程。** 上游 Fast-RUA 先通过监督微调蒸馏简洁工具调用轨迹，再在仿真中通过在线 GRPO 强化学习继续提升策略。本仓库的 Real2Sim bench 与 `OdinRecorder` 围绕原始训练/推理契约提供可复现的本地执行、评估与 episode 录制环境。
</details>

---

## 功能介绍

### 共享 Real2Sim 核心

- **Q9000 + XAI 一键构建真实场景**：使用 **留形科技（ManifoldTech）Q9000** 扫描并经 **MindCloudX AI（XAI）** 导出 `pcd`、`3dgs` 与 `mesh`，批量转换为照片级仿真环境。
- **3DGS + 真实三维几何**：NuRec 3DGS 负责逼真画面，不可见 mesh 负责 PhysX 碰撞与 RTX LiDAR 命中。
- **中英文双语 Web 控制台**：在同一个浏览器界面中操作导航与机械臂两条工作区，支持中英双语切换与自定义多语言扩展。
- **录制与评测就绪**：导航支持 `.mcap` / `.mp4` 录制；RUA 支持结构化 episode、基准统计与 CSV/Markdown 导出。

### 移动导航（ONS2）

- **开箱自带 RM 比赛场地**：默认 `.usdz` 场景内置楼梯、平地、斜坡、障碍物等典型地形，可立即测试导航与避障。
- **多机器人统一框架**：内置 **Unitree Go2**（MoE-CTS 强化学习策略）、**RoboMaster**、**kinematic_car**、**Spot**，共用 ROS 2 话题与 TF。
- **仿真与真机接口一致**：`/odin1/cloud_slam`、`/odin1/depth`、`/odin1/image/compressed`、`/odin1/imu`、`/odin1/odometry`、`/cmd_vel`、`/tf` 与真实 Odin1 对齐。
- **ONS2 航点任务**：在 Web 控制台加载地图、点击航点并执行连续自主导航；也可使用 Foxglove 实时检查感知数据。

### 桌面操作（Fast-RUA）

- **自然语言操作**：Fast-RUA 逐轮推理，并调用持久 Python 机器人 Harness 完成检测、测量、抓取、移动、释放与结果验证。
- **双 Odin1 RGB-D 感知**：外部 Odin1 加可选腕部 Odin1（`single_odin` / `odin_plus_wrist`），对比单相机和双相机的效果。
- **原始持久 Python Harness**：逐轮简洁调用 `find`、`measure`、`goto`、`arc`、`gripper`、`look` 与像素/世界几何投影。
- **扫描实景桌面基准**：`real_table` 将 Franka 工作区放入扫描桌面场景，支持容器、堆叠与多步任务。
- **专业级 Web 控制台**：三路实时视频、手动机械臂控制、逐轮轨迹、episode 回放、基准导出与高清录制。

---

## 相关链接

| 资源 | 链接 |
|---|---|
| 完整演示视频（ONS2 + Fast-RUA，720p 有声） | [前往项目主页观看](https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/#video) |
| 交互式项目主页 | [在线访问](https://manifoldtechltd.github.io/MT-Real2Sim-Tutorial/project_page/) · [本地源码](project_page/index.html) |
| 文档阅读导航中心 | [`docs/README.zh-CN.md`](docs/README.zh-CN.md) |
| 参与开源贡献指南 | [`CONTRIBUTING.zh-CN.md`](CONTRIBUTING.zh-CN.md) |
| Web 控制台可视化指南 | [`docs/guides/webui-guide.zh-CN.md`](docs/guides/webui-guide.zh-CN.md) |
| ONS2 导航算法仓库 | <https://github.com/ManifoldTechLtd/Odin-Nav-Stack2> |
| Q9000 扫图与一键场景转换 | [`docs/guides/q9000-scanning-guide.zh-CN.md`](docs/guides/q9000-scanning-guide.zh-CN.md) |
| 机器人切换与自定义接入 | [`docs/ons2/robot-customization.zh-CN.md`](docs/ons2/robot-customization.zh-CN.md) |
| 调参、转换原理与维护排障 | [`docs/ons2/tuning-and-maintenance.zh-CN.md`](docs/ons2/tuning-and-maintenance.zh-CN.md) |
| 仿真器 ↔ ONS2 接口契约 | [`docs/ons2/simulation-interface.zh-CN.md`](docs/ons2/simulation-interface.zh-CN.md) |
| RM 比赛场地与 RoboMaster 资产 | [`assets/rm/README.zh-CN.md`](assets/rm/README.zh-CN.md) |
| RUA 架构与代码地图 | [`docs/rua/architecture.zh-CN.md`](docs/rua/architecture.zh-CN.md) |
| RUA 数据接口与端口契约 | [`docs/rua/api-and-interfaces.zh-CN.md`](docs/rua/api-and-interfaces.zh-CN.md) |
| RUA 部署、快速上手与排障 | [`docs/rua/deployment-and-quickstart.zh-CN.md`](docs/rua/deployment-and-quickstart.zh-CN.md) |

---

## 新用户快速上手：3 步

安装方式分为两种：

**方式一：一键浏览器安装向导（推荐普通用户使用）**

```bash
curl -fsSL https://raw.githubusercontent.com/ManifoldTechLtd/MT-Real2Sim-Tutorial/master/install.sh | bash
```

该命令会在需要时自动克隆仓库，并在浏览器 `http://127.0.0.1:8768` 中打开图形化安装向导，依次完成硬件预检、加速源选择、分步安装进度跟踪与桌面快捷方式创建。

**方式二：从 GitHub 克隆源码并使用命令行安装（适合开发者）**

需要修改算法、机器人、场景或 WebUI 代码的开发者，请克隆仓库并按照以下三个步骤使用命令行完成安装。

### 第 1 步 — 一键安装环境与资产

```bash
git clone https://github.com/ManifoldTechLtd/MT-Real2Sim-Tutorial.git
cd MT-Real2Sim-Tutorial
./scripts/setup.sh --check
```

构建 Isaac Sim 6.2 镜像，并可选构建 ROS 2 镜像：

```bash
./scripts/setup.sh --build-isaac   # 使用 docker/Dockerfile.isaac62
./scripts/setup.sh --build-ros2    # 可选 ROS 2 桥接镜像
# 或者一次全部执行：
./scripts/setup.sh --all
```

如果拉取 `nvcr.io/nvidia/isaac-sim:6.2.0` 时需要 NGC 登录，请先执行 `docker login nvcr.io`。随后初始化目录并复制已下载资产：

```bash
./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets
```

如果 Release 提供的是 `inspection_rm_v2.usdz`，辅助脚本会在不覆盖现有文件的前提下，自动重打包为兼容 Isaac 6.2 的 `inspection_rm_v2_gaussroot.usdz`。

| 资产 | 用途 | 预期位置 |
|---|---|---|
| `inspection_rm_v2_gaussroot.usdz` | ONS2 导航 | `dataset/` |
| `robomaster_visual.usdz` | ONS2 RoboMaster | `dataset/` |
| `rua_table_gaussroot.usdz` | Fast-RUA 扫描桌面 | `dataset/` |
| Franka USD 资产 | Fast-RUA 机械臂仿真 | `models/isaac_franka_62/` |
| `Fast-RUA-4B-SFT` | Fast-RUA VLM | `models/Fast-RUA-4B-SFT/` |
| `sam3` | SAM3 分割 | `models/sam3/` |

> **Fast-RUA 模型权重说明（VLM 与 SAM3）**：VLM 权重（`Haodong082399/Fast-RUA-4B-SFT`）为**公开模型**，可直接自动下载；而 **SAM3（`facebook/sam3`）为 Meta 门控权重**，需用户本人提前免费申请：① 打开 <https://huggingface.co/facebook/sam3> 同意协议并提交权限申请；② 前往 <https://huggingface.co/settings/tokens> 生成一个 Read Token；③ 在浏览器安装向导中填入（或终端设置 `HF_TOKEN`）。如果只体验 **ONS2 移动导航**，无需申请任何 HuggingFace 权限。

### 第 2 步 — 一键转换 Q9000 扫描场景

无需扫描也可以直接使用内置 RM 场地和合成 RUA 任务。当你拥有自己的 **Q9000 + MindCloudX AI** 导出文件（`3dgs.ply`、`mesh.ply`、`cloud.pcd`）后，可通过任一方式一键转换：

- **Web 控制台（推荐）**：打开 `http://127.0.0.1:8766` → **批量转换** → 指向导出目录 → **扫描** → **开始批量转换**；
- **一行命令行**：
  ```bash
  python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch
  ```

完整扫描、导出、目录规则、转换与排障教程见 [`docs/guides/q9000-scanning-guide.zh-CN.md`](docs/guides/q9000-scanning-guide.zh-CN.md)。

### 第 3 步 — 一键启动

两条路线共用一个主入口：

```bash
python3 webui/server.py --port 8766
# 在浏览器打开 http://127.0.0.1:8766
```

同一个网页即可在 **Tab 1：移动导航（`ONS2`）** 与 **Tab 2：桌面操作（`Fast-RUA / Odin1`）** 之间自由切换。逐面板截图操作说明见 [`docs/guides/webui-guide.zh-CN.md`](docs/guides/webui-guide.zh-CN.md)。

> **Web 控制台与命令行的关系**：Web 控制台只是可视化编排器，底层调用的正是下方列出的同一组 Docker Compose 与 Python 命令。新用户只需要使用 Web 控制台；命令行适合无界面 SSH 服务器、脚本化批量运行，或单独重启某个服务（`arm_sim` / `sam3` / `vlm`）进行调试。

#### Tab 1：导航仿真（ONS2）

- 选择场景、机器人（`go2` / `robomaster` / `kinematic_car` / `spot`）、模式（`teleop` 或 `ons2`）和可选启动点 `(X, Y, Yaw)`，点击 **一键启动**。
- 使用 `W / A / S / D` + `Q / E` 遥控；可自由拖动稳定的 `view_cam` 视角。
- 在 `ons2` 模式加载地图、选择航点并开始连续任务。
- 录制 `.mcap` / `.mp4`；通过 Foxglove（`ws://localhost:8765`）查看 RGB、深度与彩色点云。

#### Tab 2：机械臂 RUA（Odin1）

- 打开 `http://127.0.0.1:8766/#rua`，点击 **一键启动 RUA**，启动 Arm Sim `:18400`、SAM3 `:18300` 与 VLM `:18080`。
- 切换 **单 Odin1 / 双 Odin1**、`mesh_depth` / `lidar_depth`，以及 `pick_place` / `color_sort` / `drawer_sort` / `real_table`。
- 输入自然语言任务（例如 `Put the blue cube into the red box`），点击 **运行 RUA 任务**。
- 查看三路实时视频、手动控制、逐轮推理/代码轨迹、episode 记录、基准表格与高清录制。

<details>
<summary><strong>可选命令行等价入口</strong></summary>

#### ONS2 导航仿真

```bash
SIM_CONFIG62=/workspace/r2s2r/configs/go2_inspection_rm_62.yaml \
  docker compose -p isaac62 -f docker/compose.isaac62.yml up -d

ROBOT_TYPE=robomaster SIM_SPAWN_X=9.5 SIM_SPAWN_Y=1.5 SIM_SPAWN_YAW_DEG=0 \
  SIM_CONFIG62=/workspace/r2s2r/configs/go2_inspection_rm_62.yaml \
  docker compose -p isaac62 -f docker/compose.isaac62.yml up -d
```

#### Fast-RUA 桌面操作

```bash
# 1. 启动 :18400 Isaac Sim Franka Arm 服务
docker compose -p arm62 -f docker/compose.arm62.yml up -d

# 2. 启动 :18300 SAM3 分割服务
python3 r2s2r/rua/sam3_hf_server.py --port 18300

# 3. 启动 :18080 Fast-RUA VLM 服务
python3 r2s2r/rua/vlm_server.py --port 18080

# 4. 运行一次自主 episode
python3 -m r2s2r.rua.runner \
  --task real_table \
  --instruction "Put the red cube into the red box" \
  --camera-mode odin_plus_wrist --depth-mode mesh_depth --reset
```

完整模型权重、资产路径、启动顺序、任务场景与排障步骤请查阅 [`docs/rua/deployment-and-quickstart.zh-CN.md`](docs/rua/deployment-and-quickstart.zh-CN.md)。
</details>

---

## 如何最简单快速地更换机器人

### 方式一：零代码切换内置机器人

- **Web 控制台**：在「启动控制」把 **机器人** 下拉框切换为 `Go2` / `RoboMaster` / `kinematic_car` / `Spot`，点击「一键启动」即可。
- **环境变量**：启动时传 `ROBOT_TYPE=robomaster`（或 `go2` / `kinematic_car` / `spot`），`run_sim.py` 会自动补齐对应车型的外观模型、传感器外参标定与遥控速度。

### 方式二：3 步接入自己的自定义机器人

1. **导出外观模型**：使用 `tools/urdf_to_usdz.py` 将 URDF/DAE 模型转为 `.usdz` 并放入 `DATASET_DIR`。
2. **添加车型配置段**：复制 `r2s2r/configs/robomaster.yaml`，修改 `visual_usd`、`size`、`base_link_z_above_ground` 与 `lidar_self_filter`。
3. **指定传感器外参**：将 `sensor_suite.calibration_dir` 指向对应机器人的相机/雷达标定目录。

> 完整的车型参数、车轮滚动、加减速度手感调参及 RL 策略接入细节，请查阅 [`docs/ons2/robot-customization.zh-CN.md`](docs/ons2/robot-customization.zh-CN.md)。

---

## 参与开源贡献

支持多种贡献形式——附带可复现日志的 bug 反馈、仿真器/桥接/Fast-RUA 代码改进、新增机器人、传感器、转换好的 Real2Sim 场景、Web 控制台新语言以及双语文档完善。Fork 与 Pull Request 流程、改动位置速查表、本地验证步骤，以及每位贡献者都必须遵守的大文件/授权规则，请参阅 [`CONTRIBUTING.zh-CN.md`](CONTRIBUTING.zh-CN.md)。

---

## 开源协议

本仓库采用严格的双轨授权：原创代码与配置采用 [`Apache-2.0`](LICENSE)（既有第三方 `ros1_ws` MIT 代码与 `go2/moe_cts` Apache-2.0 代码保留各自原始声明），扫描的 RoboMaster/场景资产及其提交在 git 中的衍生导航产物采用 [`CC BY-NC-SA 4.0`](DATA_LICENSE.md)。仿真器只在运行时把 `.usdz` 作为可替换数据输入加载；外部 GPLv3 `Odin-Nav-Stack2`（`ONS2`）仍是独立仓库，仅通过 ROS 2/容器边界通信，不与 RM 资产合并分发，也不会发生许可证相互覆盖或“传染”。精确的资产清单、上游署名、隔离边界与第三方声明见 [`LICENSE`](LICENSE) 与 [`DATA_LICENSE.md`](DATA_LICENSE.md)。
