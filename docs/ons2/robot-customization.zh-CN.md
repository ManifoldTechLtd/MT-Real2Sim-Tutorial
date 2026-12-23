[English](robot-customization.md) | 简体中文

# 机器人切换与自定义接入指南

本文介绍内置机器人（`go2`、`robomaster`、`kinematic_car`、`spot`）的参数调优方法，以及如何把自定义机器人接入 **MT-Real2Sim（Isaac Sim 6.2）**。

---

## 1. 零代码切换内置机器人

### 通过 Web 控制台（推荐）

打开 `http://127.0.0.1:8766` → **启动控制** → 选择 **机器人**（`go2` / `robomaster` / `kinematic_car` / `spot`）→ 点击 **启动**。**机器人 + 场景 + 模式 + 出生点 (X, Y, Yaw)** 全部可以在 Web 控制台中直接选择，不需要改动任何文件或命令——详见 [`启动控制细节`](../guides/webui-guide.zh-CN.md#22-启动控制细节)。

### 通过环境变量（可选，适合命令行/自动化脚本）

`docker/compose.isaac62.yml` 会将以下覆盖变量传给 `r2s2r/run_sim.py`：

| 环境变量 | 说明 | 示例 |
|---|---|---|
| `SIM_CONFIG62` | 容器内基础场景 YAML 路径 | `/workspace/r2s2r/configs/go2_inspection_rm_62.yaml` |
| `ROBOT_TYPE` | 覆盖 `quadruped.robot_type` | `robomaster`、`go2`、`kinematic_car`、`spot` |
| `SIM_SPAWN_X` | 覆盖初始出生点 X（米） | `9.50` |
| `SIM_SPAWN_Y` | 覆盖初始出生点 Y（米） | `1.50` |
| `SIM_SPAWN_YAW_DEG` | 覆盖初始朝向 yaw（度） | `150` |

当在 `go2_*` 场景 YAML 上设置 `ROBOT_TYPE=robomaster` 时，`run_sim.py` 会自动：

1. 从 `r2s2r/configs/robomaster.yaml` 加载 `robomaster:` 几何与外观配置段；
2. 将 `sensor_suite.calibration_dir` 切换到 `calibration/kinematic_car`；
3. 设置适合轮式车辆的遥控速度（`linear_speed: 0.9`、`lateral_speed: 0.0`、`yaw_speed: 0.9`）。

---

## 2. 接入自定义轮式 / 履带机器人（`KinematicVehicle`）

> **深入研究与二次开发**——本节仅面向新增自研车型的用户。日常使用者可以跳过。

### 第 1 步：把外观模型转换为 USDZ

```bash
python3 tools/urdf_to_usdz.py --urdf /path/to/robot.urdf --out $DATASET_DIR/my_robot_visual.usdz
```

### 第 2 步：在 YAML 中配置车辆参数

添加一个与机器人名称匹配的顶层配置段（可参考 `r2s2r/configs/robomaster.yaml` 模板）：

```yaml
quadruped:
  robot_type: "robomaster"
  prim_path: "/World/Quadruped"
  position: [9.50, 1.50, 0.20]

robomaster:
  size: [0.49, 0.37, 0.33]             # 车身 footprint [长, 宽, 高]，单位米
  base_link_z_above_ground: 0.20       # base_link 相对地面命中点的高度
  raycast_max_dist: 20.0
  max_climb_height: 0.25               # 单步可爬升的最大高度
  visual_usd: "/dataset/robomaster_visual.usdz"
  visual_offset: [0.0, 0.0, -0.124]    # 让车轮底部与地面平面对齐
  visual_scale: 1.0
  ignore_lateral: true                 # 差速车为 true，全向车为 false

  # 加减速平滑
  max_lin_accel: 1.2                   # m/s^2
  max_lin_decel: 1.8                   # m/s^2
  max_yaw_accel: 1.8                   # rad/s^2
  max_yaw_decel: 2.5                   # rad/s^2

  # 可选的外观车轮滚动（USDZ 内 link 名称）
  wheel_spin: true
  wheel_links: [front_left_wheel, front_right_wheel, rear_left_wheel, rear_right_wheel]
  wheel_radius: 0.076

  # RTX LiDAR 自身命中包围盒过滤（机器人 base 坐标系）
  lidar_self_filter:
    enable: true
    x_half: 0.40
    y_half: 0.30
    z_min: -0.55
    z_max: -0.10
```

### 第 3 步：传感器标定（`calibration_dir`）

将 `sensor_suite.calibration_dir` 指向包含相机内参和传感器到车体外参的目录，例如 `calibration/odin1_go2` 或 `calibration/kinematic_car`。

---

## 3. 四足 RL 策略（`Go2` / `Spot`）

> **深入研究与二次开发**——本节仅面向调整四足策略参数的用户。日常使用者可以跳过。

- **Go2**：使用 `Go2MoeCTSPolicy`（`r2s2r/core/go2_moe_policy.py`），物理频率 200 Hz（`0.005 s`），策略步频 50 Hz（`0.02 s`）。
- **地面贴合**：如果四足足部低于 3DGS 可视地面，可调整 `scene.ground_z_offset`（例如从 `0.00` 到 `+0.05`），不要移动 `scene.environment.position.z`，这样不会改变地图和点云坐标。
- **第三人称相机（`view_cam`）**：可在任意场景 YAML 的 `simulation:` 下配置：
  ```yaml
  simulation:
    view_cam: true
    view_cam_offset: [-1.75, 0.0, 1.00]
    view_cam_pitch: -22.0
    view_cam_focal: 16.0
  ```
  `view_cam_offset` 为相机相对机器人的位置，`view_cam_pitch` 为俯仰角（度），`view_cam_focal` 为焦距。相机跟随机器人期间保留视口中的手动旋转/缩放操作。
