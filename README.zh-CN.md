[English](README.md) | 简体中文

# MT-Real2Sim（Isaac Sim 6.2）

![version](https://img.shields.io/badge/version-0.2.0-blue)

<p align="center">
  <img src="asset/display/mt_r2st_logo.jpg" alt="MT-Real2Sim logo" height="80">
</p>

<p align="center">
  <img src="asset/display/mt_r2s.gif" alt="MT-Real2Sim — Isaac Sim 6.2 仿真演示" width="100%">
</p>

> **演示视频**：*（待补充链接）* | **ONS2 导航仓库**：<https://github.com/ManifoldTechLtd/Odin-Nav-Stack2> | **Q9000 + MindCloudX AI 扫图教程**：[`docs/q9000-scanning-guide.md`](docs/q9000-scanning-guide.md)

**MT-Real2Sim** 是基于 **Isaac Sim 6.2（RT2 + NuRec 3DGS）↔ ROS 2 Jazzy** 的 Real2Sim 具身导航仿真框架，仿真与真机共享完全一致的传感器话题与 TF 契约。支持照片级 3DGS 场景、多机器人一键切换（Go2 四足 / RoboMaster 差速车 / kinematic_car / Spot）、Odin1 彩色点云与深度感知闭环、中英文 Web 控制台及 ONS2 自主导航联调。

> **无需实体机器人，开箱即用——在 1:1 照片级真实场景中，一键部署并验证你的导航、感知与具身智能算法。**

---

## What's New

- **Isaac Sim 6.2 + RT2 + NuRec 3DGS 管线**：照片级 3DGS 视觉渲染搭配不可见 `mesh.usd` 物理碰撞与激光网格，1:1还原真实场景。
- **中英文双语 Web 控制台（中文 / EN）**：一键启停、车型/模式切换、地图选点自定义启动起点 `(X, Y, Yaw)`、地图包一键批量转换、支持自定义目录的 Bag/录屏录制及航点任务控制。
- **Odin1 彩色 3D 点云 + 深度补全闭环**：升级 6.2 官方 `GenericModelOutput` RTX LiDAR 管线，支持相机反投影彩色点云（`/odin1/cloud_slam`）、深度图（`/odin1/depth` + `/odin1/depth/color/compressed`）及优化 FastDDS 大消息零丢包传输。
- **RoboMaster 哨兵差速车与真实车感平滑**：带滚轮与云台连接结构的 PB2025 视觉模型，内置加减速度惯性平滑，操作手感更优，并且接入ons2导航栈。
- **两层云台跟拍相机 `view_cam`**：仅跟随机器人位置与偏航角（彻底消除行走摇晃），同时允许鼠标在视口内自由拖动、缩放、调俯仰且不回弹。

---

## 功能介绍

- **开箱自带 RM 比赛场地**：仓库默认自带一套 RM 比赛场地的 `.usdz` 仿真环境（内置楼梯、平地、斜坡、障碍物等典型地形），在尚未扫描自己的场地之前，可直接用该默认场地开箱上手、测试导航与避障算法。
- **Q9000 + XAI 一键构建真实场景**：使用 **留形科技（ManifoldTech）Q9000** 扫描并经 **MindCloudX AI（XAI）** 导出 `pcd`、`3dgs` 与 `mesh`，Web 控制台批量转换一键构建自己的真实仿真环境（教程见 [`docs/q9000-scanning-guide.md`](docs/q9000-scanning-guide.md)）。
- **照片级 3DGS + 真实三维几何**：3DGS 负责逼真画面，不可见 `mesh.usd` 负责 PhysX 碰撞与 RTX LiDAR 命中，兼顾画质与感知精度。
- **多机器人统一框架**：内置 **Unitree Go2**（MoE-CTS 强化学习策略）、**RoboMaster 差速车**、**kinematic_car**、**Spot**，共用同一套 ROS 2 话题与 TF。
- **仿真与真机接口一致**：`/odin1/cloud_slam`、`/odin1/depth`、`/odin1/image/compressed`、`/odin1/imu`、`/odin1/odometry`、`/cmd_vel`、`/tf` 与Odin1真实传感器对齐，导航算法零改动部署。
- **Web 控制台 + Foxglove 开箱即用**：浏览器完成启停、选点导航、批量建场景与不占内存盘的 `.mcap` / `.mp4` 录制；Foxglove（`ws://localhost:8765`）实时查看彩色点云、深度图与 RGB。

---

## 相关链接

| 资源 | 链接 |
|---|---|
| 高清演示视频 | *（待补充）* |
| ONS2 导航算法仓库 | <https://github.com/ManifoldTechLtd/Odin-Nav-Stack2> |
| Q9000 + MindCloudX AI 扫图教程 | [`docs/q9000-scanning-guide.md`](docs/q9000-scanning-guide.md) |
| RM 比赛场地与 RoboMaster 车模型说明 | [`assets/rm/README.md`](assets/rm/README.md) |
| 更换机器人与车型参数手册 | [`docs/robot-customization.md`](docs/robot-customization.md) |
| 调参、场景转换与维护排障文档 | [`docs/tuning-and-maintenance.md`](docs/tuning-and-maintenance.md) |
| ROS 话题与接口契约 | [`docs/simulation-interface.md`](docs/simulation-interface.md) |

---

## 系统架构流程图

<p align="center"><img src="asset/display/architecture.svg" alt="MT-Real2Sim Architecture" width="100%"></p>

> **Sim-to-Real**：真机部署时仅用真机驱动替换 `sim_bridge_ros2`，ONS2 导航算法栈零修改直接运行。

---

## 如何安装

### 环境要求
- **系统**：Ubuntu 22.04 / 24.04（GUI 需 X11 桌面环境）
- **显卡**：已在 NVIDIA RTX 5080 上完整实测通过，其他支持 Isaac Sim 6.2 的 NVIDIA RTX 显卡均可运行
- **驱动**：NVIDIA 驱动 `>= 570.169`（已实测 `595.112.07`）
- **容器**：Docker + Docker Compose v2 + `nvidia-container-toolkit`
- **宿主机 Python**：Python 3 + `pyyaml`（运行 Web 控制台）

### 安装步骤
1. **克隆仓库**：
   ```bash
   git clone https://github.com/ManifoldTechLtd/MT-Real2Sim-Tutorial.git
   cd MT-Real2Sim-Tutorial
   ```
2. **准备 Isaac Sim 6.2 镜像**：
   基于 `nvcr.io/nvidia/isaac-sim:6.2.0` 构建或标记为 `r2s2r-isaac:6.2.0`（参考 `docker/`）。
3. **放置场景与车模型资产**：
   将 RM 比赛场 USDZ（`inspection_rm_v2_gaussroot.usdz`）与 RoboMaster 车模型（`robomaster_visual.usdz`）放入 `DATASET_DIR`（详见 [`assets/rm/README.md`](assets/rm/README.md)）。
4. **编译 ROS 2 桥接包**（在 `isaac_nav_ros2` 容器内）：
   ```bash
   source /opt/ros/jazzy/setup.bash
   cd /ons2/ros2_ws && colcon build --packages-select sim_bridge_ros2
   ```

---

## 如何使用

### 1. 通过 Web 控制台启动（推荐）
```bash
python3 webui/server.py --port 8766
```
浏览器访问 **`http://127.0.0.1:8766`**（右上角可一键切换 **中文 / EN**）：
- **一键启动**：选择场景、机器人（`Go2` / `RoboMaster`）、模式（`遥控` 或 `ONS2 导航`），可选在地图选点后点「填入最后选点」设置启动起点 `(X, Y, Yaw)`，点击 **「一键启动」**。
- **键盘遥控与视角**：点击 Isaac 视口，用 `W/A/S/D` + `Q/E` 遥控；鼠标可自由拖动/缩放 `view_cam` 视角且不会回弹，行走时自动过滤机身摇晃。
- **ONS2 航点导航**：在 `ons2` 模式下点击「加载/刷新地图」→ 地图左键选点拖动定朝向 → 点击「开始连续任务」。
- **录制**：自定义 Bag（`.mcap`）与视频（`.mp4`）保存目录，一键开始/停止录制。
- **Foxglove 查看**：连接 `ws://localhost:8765`，订阅 `/odin1/image/compressed`、`/odin1/depth/color/compressed`（原始 `/odin1/depth` 请设 Min `0` / Max `10000`）、`/odin1/cloud_slam`（颜色模式选 `RGB (packed)`）。

### 2. 命令行启动（可选）
```bash
# 默认 Go2 遥控模式
SIM_CONFIG62=/workspace/r2s2r/configs/go2_inspection_rm_62.yaml \
  docker compose -p isaac62 -f docker/compose.isaac62.yml up -d

# 切换 RoboMaster 差速车并指定起点
ROBOT_TYPE=robomaster SIM_SPAWN_X=9.5 SIM_SPAWN_Y=1.5 SIM_SPAWN_YAW_DEG=0 \
  SIM_CONFIG62=/workspace/r2s2r/configs/go2_inspection_rm_62.yaml \
  docker compose -p isaac62 -f docker/compose.isaac62.yml up -d
```

---

## 如何最简单快速地更换机器人

### 方式一：零代码切换内置机器人
- **Web 控制台**：在「启动控制」把 **机器人** 下拉框切换为 `Go2` / `RoboMaster` / `kinematic_car` / `Spot`，点击「一键启动」即可。
- **环境变量**：启动时传 `ROBOT_TYPE=robomaster`（或 `go2` / `kinematic_car` / `spot`），`run_sim.py` 会自动补齐对应车型的外观模型、传感器外参标定与遥控速度。

### 方式二：3 步接入自己的自定义机器人
1. **导出外观模型**：使用 `tools/urdf_to_usdz.py` 将 URDF/DAE 模型转为 `.usdz` 并放入 `DATASET_DIR`。
2. **添加车型配置段**：复制 `r2s2r/configs/robomaster.yaml`，修改 `visual_usd`、`size`、`base_link_z_above_ground` 与 `lidar_self_filter`。
3. **指定传感器外参**：将 `sensor_suite.calibration_dir` 指向对应机器人的相机/雷达标定目录。

> 完整的车型参数、车轮滚动、加减速度手感调参及 RL 策略接入细节，请查阅 [`docs/robot-customization.md`](docs/robot-customization.md)。
