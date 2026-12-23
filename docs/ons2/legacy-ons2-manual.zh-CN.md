[English](legacy-ons2-manual.md) | 简体中文

# ONS2 仿真导航使用指南

> 适用环境：**Isaac Sim 6.2 + ROS 2 Jazzy + ONS2 + Web 控制台**。
>
> 场景转换、出生点选择、启动、航点导航与数据录制的全部标准操作均可在 Web 控制台（`http://127.0.0.1:8766`）中完成，无需使用命令行或手工编辑 YAML。第 4 节的命令行与高级配置仅面向自定义脚本、无界面部署与深度调参场景。

---

## 1. 标准使用流程（Web 控制台）

**步骤 1：初始化环境（仅首次）**

```bash
./scripts/setup.sh --all
python3 webui/server.py --port 8766
```

在浏览器中打开 `http://127.0.0.1:8766`。各面板的功能说明见 [`Web 控制台可视化指南`](../guides/webui-guide.zh-CN.md)。

**步骤 2：转换 Q9000 扫描场景与导航地图**

在「**批量场景转换（Q9000 → Sim）**」面板中选择导出的 `map-pack` 目录，点击「**扫描**」确认场景列表，然后点击「**开始批量转换**」。转换产物包括 `*_gaussroot.usdz`、2D 导航地图 `.pgm/.yaml` 与默认场景配置（含自动出生点）。详见 [`Q9000 扫图与一键场景转换教程 §5`](../guides/q9000-scanning-guide.zh-CN.md#5-方式-a--web-控制台一键批量转换)。

**步骤 3：选择场景与出生点并启动**

在顶部切换到 **导航仿真（ONS2）** 工作区，在「**启动控制**」面板中选择场景、机器人（`Go2` / `RoboMaster` / `kinematic_car` / `Spot`）与模式（`ons2`）。出生点留空时使用转换生成的默认出生点；如需自定义，可在交互地图上点选位置与朝向并点击「**填入最后选点**」。点击「**一键启动**」开始仿真。详见 [`Web 控制台指南 §2.2 启动控制`](../guides/webui-guide.zh-CN.md#22-启动控制细节)。

**步骤 4：航点导航与数据录制**

在交互地图上左键点击并拖动朝向即可添加航点，点击「**仅执行最后一点**」或「**开始连续任务**」启动自主导航。录制 `.mcap` ROS 2 bag 或 `.mp4` 视口视频时使用「**录制**」面板的开始/停止按钮。详见 [`Web 控制台指南 §2.3 航点任务`](../guides/webui-guide.zh-CN.md#23-航点任务流程)。

---

## 2. 出生点配置

### 2.1 默认出生点

场景转换会自动对齐地面高度，并在可通行开阔区域内生成默认出生点（写入 `r2s2r/configs/go2_<name>_62.yaml`）。启动时将出生点字段留空即可使用该默认值，无需手工计算坐标。

### 2.2 通过 Web 控制台交互地图指定

1. 在「航点任务」面板点击「**加载/刷新地图**」载入 2D 地图；
2. 左键点击目标出生位置并拖动出期望朝向；
3. 在「启动控制」面板点击「**填入最后选点**」（`Use Last Waypoint`），然后点击「**一键启动**」（`Launch`）；
4. 运行过程中可点击「**传送回起点**」（`Teleport to Spawn`）将机器人移回该出生点。

详见 [`启动控制细节`](../guides/webui-guide.zh-CN.md#22-启动控制细节) 与 [`航点任务流程`](../guides/webui-guide.zh-CN.md#23-航点任务流程)。

### 2.3 通过 Isaac Sim 视口定位坐标

1. 在 Isaac Sim 右侧 **Stage** 面板中选中机器人刚体（例如 `/World/Quadruped`）；
2. 按 **`F`** 键将视角居中到该刚体；
3. 使用平移坐标轴将机器人移动到目标位置；
4. 在 **Property → Transform → Translate (X, Y, Z)** 中读取坐标，并填入 Web 控制台出生点 `(X, Y)` 或场景 YAML。

约束条件：

- 仅移动机器人刚体；移动整个 USDZ 场景会导致 3D 场景与 2D 导航地图错位；
- 多层或大坡道场景中，若水平兜底地面阻碍机器人运动，在场景 YAML 中将 `use_default_ground` 设为 `false`。

---

## 3. 仿真与真机对比

| | 仿真 | 真机 |
|---|---|---|
| 场景 | USDZ | 真实场地 |
| 定位 | 仿真位姿 | Odin 定位 |
| 2D 地图 | PGM/YAML | PGM/YAML |
| 重定位地图 `.bin` | 不需要 | 按 Odin 驱动要求配置 |
| 控制 | 仿真 `/cmd_vel` | 真实底盘 |

真机侧的 `map.bin` 由 Odin 驱动/建图流程生成。使用 `pcd_to_pgm.py` 生成真机 PGM/YAML 时，需按雷达真实安装高度设置切片范围；PCD/PGM/YAML/BIN 必须使用相同文件名（YAML 的 `image` 字段须一致）。仿真出生点不可直接用作真机出生/定位点。

---

## 4. 命令行与高级配置（可选）

> 本节面向自定义脚本、无界面（headless）部署与深度调参。标准使用无需阅读本节。

### 4.1 命令行场景转换与切层参数

Web 控制台的批量转换底层调用 `tools/convert_q9000_scene.py`（编排）与 `tools/build_scan_scene.py`（单场景转换）。自动化或自定义参数时可直接使用命令行：

```bash
python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch
```

`tools/build_scan_scene.py` 主要切层参数：

| 参数 | 含义 |
|---|---|
| `--fixed-floor` | 目标楼层在原始点云中的 Z 高度；缺省时自动估计地面。多层/中庭场景可在 `*_meta.json` 查看 `floor_z` 或用点云查看器测量后传入 |
| `--min-height` / `--max-height` | 相对楼层的障碍物高度范围，默认 `0.30 / 0.90` m |
| `--free-min` / `--free-max` | 相对楼层的可通行高度范围，默认 `-0.30 / 3.00` m |
| `--resolution` | 栅格分辨率（米/格），默认 `0.05`；大型地图可使用 `0.1` |

输出文件说明（`*_sim.pgm/.yaml`、`*_meta.json`）与坐标一致性要求见 [`调参、场景转换与排障指南`](tuning-and-maintenance.zh-CN.md)。

### 4.2 可选：点云回退颜色表（LUT）

仅在需要为相机视野外的 `/odin1/cloud_slam` 点云提供回退颜色时执行：

```bash
python3 tools/build_color_lut.py \
  --pcd <scene>/cloud.pcd \
  --out integrations/ons2/color_luts/<scene>_sim.npz \
  --voxel 0.1 --stride 2 --max-points 25000000 \
  --translation 0 0 <scene_position_z>
```

`--translation` 必须与场景 YAML 中 `scene.environment.position` 的 X/Y/Z 一致；文件名必须与地图名 `<scene>_sim` 一致。未生成该文件时系统仍可正常运行（相机未覆盖区域使用默认颜色）。

### 4.3 可选：Foxglove 3D 检查与预设航点文件

使用 Foxglove Studio 连接本机 `:8765`，在 3D 面板中：

- `/odin1/cloud_slam`：颜色模式选择 **`RGB (packed)`**，字段选择 **`rgb`**；
- `/odin1/depth/color/compressed`：直接查看彩色深度；
- `/map`：查看 2D 占据栅格。

预设航点文件方式：创建 `integrations/ons2/waypoints/<scene>.yaml`：

```yaml
waypoints:
  - {name: P1, x: 1.0, y: 0.0, yaw: 0.0, dwell_sec: 2.0}
  - {name: P2, x: 2.0, y: 1.0, yaw: 1.57, dwell_sec: 2.0}
```

上述坐标仅为格式示例，必须替换为实际地图中的安全位置（`yaw` 单位为弧度）。发送任务：

```bash
bash integrations/ons2/waypoints/send_waypoints.sh --runtime ros2 --scene <scene>
```

### 4.4 常见排障

| 症状 | 检查方向 |
|---|---|
| 启动后长时间无画面 | 首次启动需 3–5 分钟完成 NuRec 加载与着色器编译；在「事件日志与冻结诊断」面板查看进度，必要时执行一键诊断/重启 |
| 出生点不可用 / `START_OCCUPIED` | 出生点是否位于地图白色区域且与障碍物保持足够距离；优先使用默认出生点或在交互地图上重新选取 |
| 机器人出生后穿地或弹飞 | 检查场景 YAML 的 `scene_position_z`、出生高度与碰撞地面；多层场景确认 `use_default_ground` 设置 |
| 地图与点云错位 | 地图、场景与出生点是否来自同一项目；是否仅移动 USDZ 而未同步平移地图与出生点 |
| 仿真帧率过低 | 降低相机分辨率/帧率或 GUI 分辨率 |
| TF 过期或位姿跳变 | 导航节点需使用仿真时钟；避免与其他 ROS 2 系统共用同一 domain |

---

> ONS2 导航栈的集成细节见 [`integrations/ons2/README.md`](../../integrations/ons2/README.md)。请仅使用获得授权的扫描数据，并遵守场地方与数据提供方的授权要求。
