[English](README.md) | 简体中文

# Isaac Navigation Sim

<p align="center">
  <img src="asset/display/mt_r2st_logo.jpg" alt="Isaac Navigation Sim logo" height="80">
</p>

<p align="center">
  <img src="asset/display/mt_r2s.gif" alt="Isaac Navigation Sim — 仿真演示" width="100%">
</p>

Isaac Sim 5.1 仿真 ↔ ROS1 Noetic 统一导航算法框架。支持四类机器人（kinematic_car、Spot、Go2 与 RoboMaster 哨兵车），用于导航算法的仿真测试和实机部署验证。

> **我该拉哪个分支？** 请使用 **`master`**——它始终是已发布、验证过的仿真栈；**`v2` 是开发分支**，可能包含未发布的改动，只在参与开发时才需要拉取。

## 特性

- **四类机器人支持**：kinematic_car（运动学履带车）、Spot、Go2、RoboMaster（RM 哨兵车，带贴图模型与滚轮）
- **一键启动**：`./start.sh` 自动启动 Isaac Sim + ROS1 双容器
- **零代码切换**：通过命令行参数或配置文件切换机器人类型
- **仿真到实机**：仿真与实机使用相同的 ROS1 接口，导航算法零修改部署

## 系统架构

```
┌──────────────── Docker 容器环境 ──────────────────┐
│                                                    │
│  Isaac Sim 容器                                    │
│  ┌────────────────────────────────────┐            │
│  │ Robot (kinematic_car/Spot/Go2)     │            │
│  │ SensorSuite (LiDAR + Camera + IMU) │            │
│  │ TcpBridgeServer ───────────────────────┐        │
│  │   send: pose + pointcloud + image     │        │
│  │   recv: cmd_vel                       │        │
│  └────────────────────────────────────┘  │        │
│                                           │        │
│              TCP localhost:9090            │        │
│                                           │        │
│  ROS1 Noetic 容器                          │        │
│  ┌─────────────────────────────────────┐  │        │
│  │  sim_bridge    → /state_estimation  │◄─┘        │
│  │                → /registered_scan   │           │
│  │                → /camera/image      │           │
│  │                → TF: map → sensor   │           │
│  │                ← /cmd_vel           │           │
│  │                                     │           │
│  │  nav_algo      导航算法 (C++)       │           │
│  │  nav_demo      演示/测试 (Python)   │           │
│  │  RViz          可视化               │           │
│  └─────────────────────────────────────┘           │
└────────────────────────────────────────────────────┘

实机部署: odin_driver 替换 sim_bridge, nav_algo 零修改
```

## 快速开始

### 依赖

- **系统**：Ubuntu 22.04 / 24.04
- **GPU**：NVIDIA RTX 3070+ (显存 >= 8GB)
- **驱动**：NVIDIA >= 560
- **Docker**：docker + docker-compose-v2 + nvidia-container-toolkit
- **Isaac Sim**：`r2s2r-isaac:5.1.0` Docker 镜像（可从 `nvcr.io/nvidia/isaac-sim:5.1.0` 构建/重命名，见 `docker/Dockerfile.isaac`）

### 启动

```bash
# 默认：Unitree Go2 + 园区场地（键盘遥控模式）
./start.sh

# 其他机型（同样的遥控模式）
./start.sh --robot kinematic_car
./start.sh --robot spot
./start.sh --robot robomaster     # RoboMaster + rm 巡检场地

# 指定场景目录（USDZ 资产）
./start.sh --scene /path/to/dataset

# ONS2 自主导航（ROS2）
./start.sh --robot go2 --runtime ros2 --stack ons2 --map office_0923_sim

# 停止所有容器
./start.sh --stop
```

### 遥控模式

默认（非 ONS2）启动流程最后会在前台运行键盘遥控：

- `W/S` 前进/后退，`Q/E` 转向，`Space` 急停
- **按住按键移动，松开后约 0.35 秒自动停车**
- 默认速度：0.5 m/s 线速度、0.8 rad/s 角速度（可改 `start.sh`，或在 teleop 命令后加
  `_linear_speed:=... _angular_speed:=...`）
- 建议放在 `tmux` 里运行，之后随时 attach 按键驾驶（`Ctrl+B` 再按 `D` 退出会话）

若想把仿真栈和遥控分到两个终端，先用 `--no-teleop` 只启动仿真栈，再在自己的终端里
启动键盘遥控：

```bash
./start.sh --robot go2 --no-teleop   # 只启动仿真与 ROS 栈，不起内置遥控

# 在你自己的终端里
docker exec -it isaac_nav_ros1 bash -lc \
  'source /catkin_ws/devel/setup.bash && rosrun nav_demo teleop_keyboard.py \
     _linear_speed:=0.5 _lateral_speed:=0.0 _angular_speed:=0.8'
```

### 录制（视频与数据）

```bash
# 视频：直接抓取 Isaac Sim 窗口（Ctrl+C 结束，不受遮挡/焦点影响）
python3 tools/record_window.py --out ~/videos/demo.mp4 --fps 10

# 数据 bag：录制全部话题；ROS1 输出 .bag、ROS2 输出 .mcap（自动识别）
bash tools/record_sim_bag.sh --name demo1 --out ~/bags
bash tools/record_sim_bag.sh --name demo1 --duration 120   # 固定录 120 秒后自动导出
```

两者都按 `Ctrl+C` 结束；bag 脚本会镜像各话题发布者的 QoS，先写容器 `/dev/shm`，
结束时自动导出到 `--out` 目录。

### RoboMaster 模型与 RM 场地

`./start.sh --robot robomaster` 使用仓库内 [`assets/rm/`](assets/rm/README.md) 的模型与场景配置。
先把模型（已入仓）和 rm 场地扫描（体积大、单独分发）拷贝到 `DATASET_DIR`，
下载渠道、SHA-256 与授权注意事项见该 README。

### 首次启动

首次启动需要：
1. 拉取 ROS Docker 镜像（约 2GB）
2. 编译 ROS 工作空间（约 1-2 分钟）
3. Isaac Sim 编译 shader（首次约 5-10 分钟）

建议首次使用大超时：
```bash
MAX_WAIT=1800 ./start.sh
```

后续启动约 30-60 秒。

## ONS2 导航集成

仿真器通过 `sim_bridge`（ROS1）与 `sim_bridge_ros2`（ROS2）可直接运行 ONS2 导航栈，
话题与 TF 契约和真机一致。从 Q9000 扫图、XAI 导出、USDZ/地图生成到 ONS2 导航的完整流程见
[`docs/Use the ONS2 and simulator manual.zh-CN.md`](docs/Use%20the%20ONS2%20and%20simulator%20manual.zh-CN.md)；
ONS2 侧的集成说明在导航仓库（`docs/simulation/04_simulation.md`）。

```bash
./start.sh --robot go2 --runtime ros2 --stack ons2 --map office_0923_sim
```

终端 1 启动仿真栈；终端 2（可选）下发预置巡检任务：

```bash
bash integrations/ons2/waypoints/send_waypoints.sh --runtime ros2 --scene office_0923_sim
```

集成资产（地图、航点、冒烟工具）见 [`integrations/ons2/`](integrations/ons2/README.md)，
话题/TF 契约见 [`docs/simulation-interface.md`](docs/simulation-interface.md)。

ONS2 运行还需要：导航仓库的 Go2 仿真 profile/launch、按教程导出的 USDZ/PGM/航点资产、
以及本地构建的 `isaac_nav_ros2` 镜像；profile 与启动细节见导航仓库的仿真指南。

## 机器人类型

| 类型 | 用途 | 特点 |
|------|------|------|
| **kinematic_car** | 导航算法验证 | 纯运动学模型，无物理仿真，快速迭代 |
| **robomaster** | RoboMaster 哨兵（运动学） | 同运动学模型，贴图视觉 USDZ，适合遥控演示 |
| **spot** | Boston Dynamics Spot | RL 步态策略，物理仿真 |
| **go2** | Unitree Go2 | RL 步态策略，物理仿真 |

**推荐**：导航算法开发优先使用 `kinematic_car`，调试完成后再迁移到 `spot` 或 `go2`。

## 相机视角

视口取景相机与 Odin 传感器相机是**解耦**的：

- **view_cam**（自动创建，如 `/World/Quadruped/base/view_cam`）：刚性挂在车身上的第三人称相机，启动时自动设为视口相机，用于拍摄/演示。
- **camera1**（传感器）：车头 Odin 相机。其数据驱动 `/odin1/image/compressed`、深度话题与点云着色。**不要在视口里移动它**——在视口相机菜单选中 camera1 后拖动会移动传感器本体，导致上述话题画面改变。

在视口左上角相机菜单切换：拍摄/演示用 `view_cam`，自由机位用 `Perspective`；`camera1` 保持不动。

深度话题（Go2 ONS2 场景配置）：`/odin1/depth`（`sensor_msgs/Image`，16UC1，毫米）与 `/odin1/depth/camera_info`，均绑定车头相机。

## ROS 接口（ROS1 与 ROS2）

两种运行时都支持，且**话题 / TF 契约完全一致**，导航代码可无改动切换：

- **ROS1**（默认经典模式）：`./start.sh` 启动 Isaac Sim + `isaac_nav_ros1`
  （`roscore`、`sim_bridge`、键盘遥控）；
- **ROS2**：`./start.sh --robot go2 --runtime ros2 --stack ons2 --map <地图>` 启动
  `isaac_nav_ros2`（`sim_bridge_ros2`，`ROS_DOMAIN_ID` 默认 77）与 ONS2 导航栈。

| 话题 | 消息类型 | 说明 |
|------|---------|------|
| `/odin1/odometry` | `nav_msgs/Odometry` | 传感器位姿（`odom→imu`），ONS2 使用 |
| `/odin1/cloud_slam` | `sensor_msgs/PointCloud2` | 世界坐标系点云（`rgb` 字段经 LUT 着色） |
| `/odin1/image/compressed` | `sensor_msgs/CompressedImage` | 相机 JPEG |
| `/odin1/depth` + `/odin1/depth/camera_info` | `sensor_msgs/Image`（16UC1 毫米）/ `CameraInfo` | 开启深度场景下的深度图 |
| `/clock` | `rosgraph_msgs/Clock` | 仿真时钟（配合 `use_sim_time:=true`） |
| `/state_estimation`、`/registered_scan`、`/camera/image/compressed`、`/imu/data` | 兼容别名 | 与上面同源，供旧 demo 使用 |
| `/cmd_vel` | `geometry_msgs/Twist` | 速度指令（唯一控制输入） |
| `/sim_reset` | `std_msgs/Empty` | 将机器人复位到出生点 |

TF：`map→odom→base_link→sensor`（legacy 布局）或 `map→odom→imu`（`odin` 布局）——
完整契约（含 TF 归属与时钟规则）见 [`docs/simulation-interface.md`](docs/simulation-interface.md)。

## 项目结构

```
isaac_navigation_sim/
├── r2s2r/                       # Isaac Sim 仿真核心
│   ├── core/                    #   机器人、传感器、场景
│   │   ├── kinematic_vehicle.py #     运动学车辆
│   │   ├── robot_factory.py     #     机器人工厂
│   │   ├── sensor_suite.py      #     传感器套件
│   │   └── ...
│   ├── bridge/                  #   TCP 桥接 (无 ROS 依赖)
│   ├── configs/                 #   配置 + 标定
│   └── run_sim.py               #   主入口
│
├── ros1_ws/src/                 # ROS1 工作空间
│   ├── sim_bridge/              #   TCP↔ROS1 桥接
│   ├── nav_algo/                #   导航算法 (C++)
│   ├── nav_demo/                #   演示/测试 (Python)
│   └── odin_interfaces/         #   真机接口占位
│
├── docker/                      # Docker 配置
│   ├── docker-compose.yml       #   双容器编排
│   └── Dockerfile.ros1          #   ROS1 镜像
│
├── tools/                       # 工具脚本
└── start.sh                     # 一键启动脚本
```

## 配置文件

主配置文件：`r2s2r/configs/config.yaml`

```yaml
# 机器人类型（也可通过 start.sh --robot 覆盖）
quadruped:
  robot_type: "kinematic_car"  # kinematic_car | spot | go2

# 场景
scene:
  environment:
    usdz_path: "/dataset/tunnel1.usdz"

# 传感器标定（自动根据 robot_type 适配）
sensor_suite:
  calibration_dir: "calibration/kinematic_car"  # or pinhole, odin1
```

## 实机部署

仿真中验证的导航算法可直接部署到实机：

```bash
# 实机上（Ubuntu 20.04 + ROS Noetic）
roslaunch odin_interfaces driver.launch  # 替换 sim_bridge
roslaunch nav_algo navigation.launch     # 相同的导航算法
```

ROS 接口完全兼容，无需修改代码。

## 故障排查

### 容器启动失败

```bash
# 检查 Docker
docker info
groups | grep docker

# 检查 GPU
nvidia-smi
docker run --rm --gpus all nvidia/cuda:12.0.0-base-ubuntu22.04 nvidia-smi

# 检查镜像
docker images | grep isaac
```

### Isaac Sim 启动超时

首次启动需要编译 shader（5-10 分钟）：
```bash
MAX_WAIT=1800 ./start.sh
```

查看 Isaac Sim 日志：
```bash
docker logs isaac_nav_isaac
```

### ROS topics 无数据

检查 bridge 日志：
```bash
docker exec isaac_nav_ros1 cat /tmp/bridge.log
```

手动测试 bridge：
```bash
docker exec -it isaac_nav_ros1 bash
source /catkin_ws/devel/setup.bash
rostopic list
rostopic hz /registered_scan
```

## 开发

### 添加新的导航算法

1. 在 `ros1_ws/src/` 创建新的 ROS 包
2. 订阅 `/state_estimation` 和 `/registered_scan`
3. 发布 `/cmd_vel`
4. 在仿真中测试

### 修改传感器配置

编辑 `r2s2r/configs/calibration/<robot_type>/` 下的标定文件。

### 调试

```bash
# 进入 Isaac Sim 容器
docker exec -it isaac_nav_isaac bash

# 进入 ROS 容器
docker exec -it isaac_nav_ros1 bash
source /catkin_ws/devel/setup.bash
```

## 许可

采用**双轨许可**：代码保持通用开源，扫描资产保持非商业：

- **代码与配置**：**Apache-2.0** —— 见 [`LICENSE`](LICENSE)；
- **扫描 / 重建资产**（3DGS 点云、扫描 USDZ 场景、碰撞体、RoboMaster 场地与机器人视觉资产）：
  **CC BY-NC-SA 4.0** —— 见 [`DATA_LICENSE.md`](DATA_LICENSE.md)。其他 RM 战队与高校实验室
  可免费用于算法训练与仿真测试；**不得商用**，修改后的资产发布必须沿用相同协议。

RM 场地为在公开赛场采集的**非官方重建资产**，与 DJI / RoboMaster 无隶属关系；道具造型、
视觉识别标签（装甲板/能量机关图案）与 Logo 的权利归赛事主办方——详见 `DATA_LICENSE.md`
中的第三方权利声明。

基于 tunnel-inspection-v2 和 MT-Real2Sim-Tutorial 融合。


## Simulation updates

Go2 MoE-CTS + PI, ODIN1 calibration, synchronized lidar/ROS simulation time,
and diagnostics are described in [docs/simulation_updates.md](docs/simulation_updates.md).
