[English](q9000-scanning-guide.md) | 简体中文

# Q9000 扫图与一键场景转换教程

本教程面向全新用户，完整介绍如何把 **留形科技（ManifoldTech）Q9000（或者Pocket系列扫描仪）** 采集的真实场景转换成可直接运行的 MT-Real2Sim 仿真场景。输入是 **MindCloudX AI（XAI）** 导出的 `3dgs.ply`、`mesh.ply`，通常还包括 `cloud.pcd`；输出是带碰撞几何的照片级 Isaac Sim 6.2 场景，导航场景还会额外生成 2D 占据栅格地图。

---

## 0. 不扫图也能立即开始

体验 MT-Real2Sim **不需要**先扫描自己的场地：

- **ONS2 导航**可直接使用内置 RM 比赛场地（`inspection_rm_v2_gaussroot.usdz`），其中包含楼梯、斜坡、平地与障碍物。
- **Fast-RUA 桌面操作**使用扫描桌面场景 `real_table`（`rua_table_gaussroot.usdz`）。

建议先用这些默认场景验证 Docker、GPU 渲染、Web 控制台与算法链路。需要复刻自己的房间、实验室、办公室或桌面时，再回到本教程。

---

## 1. 使用 Q9000 + MindCloud Go 扫描场地

1. 开机 **Q9000**，并使用手机上的 **MindCloud Go** App 配对。
2. 缓慢、匀速行走，尽量保持扫描仪水平略微倾斜，覆盖机器人后续需要运行的所有区域（详细操作请联系留形科技技术支持）。
3. 尽可能闭环：采集过程尽可能把所有路径来回走一遍，并且在结束采集前回到此前扫描过的位置，让算法校正漂移。
4. 在 MindCloud Go 中结束扫描，并先检查预览是否存在墙面、楼梯、桌面或反光区域缺失，再上传重建。

## 2. 在 MindCloudX AI 上重建并导出

1. 推荐将扫描项目上传到 **MindCloudX AI**：<https://mindcloudx.ai/> （也可以联系留形科技获得MindCloud Studio处理）。
2. 启动重建/训练任务并等待完成。
3. 以 **Z-up、米制坐标系** 导出场景。
4. 下载以下文件：

   | 文件 | 内容 | 用途 |
   |---|---|---|
   | `3dgs.ply` | 3D Gaussian Splatting 视觉模型 | NuRec 照片级渲染 |
   | `mesh.ply` | 重建三角网格 | PhysX 碰撞 + RTX LiDAR 几何 |
   | `cloud.pcd` | 稠密点云 | 生成 2D 占据栅格地图 + 顶点颜色查找 |

> **重要**：转换流程默认输入为米制单位、Z-up 坐标。如果场景在仿真中旋转、倒置或高度异常，请先在 MindCloudX AI 中检查导出方向和尺度。

---

## 3. 整理导出目录

Web 控制台批量转换器与 `tools/convert_q9000_scene.py` 都支持以下两种布局。

### 布局 A — 每个场景一个子目录（推荐）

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

子目录名会作为建议场景名。

### 布局 B — 扁平文件 + 相同前缀

```text
map-pack/
├── my_site_3dgs.ply
├── my_site_mesh.ply
├── my_site.pcd
├── office_3dgs.ply
├── office_mesh.ply
└── office.pcd
```

扁平布局下，`.pcd` 文件的主文件名必须出现在对应的 `3dgs` 与 `mesh` 文件名中，规则与 `webui/server.py:scan_convert_sets` 一致。

### 场景命名规则

最终场景名必须匹配：

```text
[a-z0-9_]{2,40}
```

只能使用小写字母、数字和下划线。推荐示例：`lab_1f`、`office`、`real_table_v2`。

---

## 4. 安装转换依赖

推荐使用一键脚本：

```bash
./scripts/setup.sh --install-python --with-converter
```

等价的手动命令：

```bash
python3 -m pip install -r docs/mt-r2s/mindx2isaacsim/requirements.txt
```

检查宿主机 Python 环境：

```bash
python3 tools/convert_q9000_scene.py --check-deps
```

检查项包括 `numpy`、`plyfile`、`open3d`、`pxr`（`usd-core`）、`scipy` 与 `msgpack`。

---

## 5. 方式 A — Web 控制台一键批量转换

1. 启动 Web 控制台：
   ```bash
   python3 webui/server.py --port 8766
   ```
2. 打开 <http://127.0.0.1:8766>。
3. 进入 **批量转换**。
4. 输入 `map-pack` 文件夹路径并点击 **扫描**。
5. 检查识别出的文件三元组，如有需要可修改建议场景名。
6. 点击 **开始批量转换**，等待所有场景完成。

每个导航场景会自动产出 4 类结果：

1. 数据集目录中的 `<name>_gaussroot.usdz`——NuRec 3DGS + 不可见碰撞/激光 mesh 代理；
2. `integrations/ons2/maps/` 中的 `<name>_sim.pgm` 与 `<name>_sim.yaml`——ONS2 占据栅格地图；
3. `r2s2r/configs/go2_<name>_62.yaml`——可直接启动的 Isaac Sim 场景配置；
4. `<name>_build/` 中间产物与转换日志，便于排障。


---

## 6. 方式 B — 一行命令行转换

### 转换单个明确场景

```bash
python3 tools/convert_q9000_scene.py \
  --name my_site \
  --gauss /path/to/3dgs.ply \
  --mesh /path/to/mesh.ply \
  --pcd /path/to/cloud.pcd
```

### 批量转换完整 map pack

```bash
python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch
```

### 只预览识别结果，不实际转换

```bash
python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch --dry-run
```

### 转换 Fast-RUA 扫描桌面

```bash
python3 tools/convert_q9000_scene.py \
  --input-dir ./table-export \
  --name real_table_v2 \
  --mode tabletop
```

桌面模式仍会打包 `<name>_gaussroot.usdz`，并打印 `r2s2r/configs/franka_rua_62.yaml` 所需的精确接线片段：`task: real_table` 加 `scene_usdz: /dataset/<name>_gaussroot.usdz`，但不会覆盖该文件。`scene_position` 是可选项，用于对齐导出扫描的坐标原点。如果提供了 `.pcd`，仍会执行完整 mesh + 地图流水线；如果只需要碰撞几何，可显式添加 `--no-map`。

---

## 7. 启动并验证转换后的场景

### ONS2 导航

1. 重启或打开 Web 控制台。
2. 在 **启动控制** 中选择生成的场景（`go2_<name>_62`）。
3. 选择机器人以及 `ons2` 或 `teleop` 模式。
4. 启动后检查：
   - RGB 画面使用照片级 NuRec 3DGS 场景；
   - RTX LiDAR 与深度能命中不可见 mesh，而不是穿透场景；
   - `ons2` 模式下存在 `/map`；
   - 机器人出生点在可通行区域，脚底与可见地面对齐。

### Fast-RUA 桌面

1. 将生成的 `<name>_gaussroot.usdz` 放在容器内挂载为 `/dataset` 的数据集目录中。
2. 扫描桌面实验使用 `task: real_table`。
3. 按转换器输出，在 `r2s2r/configs/franka_rua_62.yaml` 中添加或更新 `scene_usdz: /dataset/<name>_gaussroot.usdz`；只有导出扫描原点需要额外对准时才调整 `scene_position`。
4. 确认 Franka 碰撞和 Odin1 深度都能看到桌面 mesh。

---

## 8. 常见问题

| 现象 | 可能原因 | 解决方法 |
|---|---|---|
| 场景侧翻或倒置 | 导出不是 Z-up | 在 MindCloudX AI 中按 Z-up 米制坐标重新导出 |
| 转换器找不到文件 | 文件名不符合扁平前缀规则，或没有按场景放入子目录 | 使用布局 A，或按布局 B 重命名 |
| 场景名被拒绝 | 含大写、空格、连字符，或长度不合法 | 使用 `[a-z0-9_]{2,40}`，例如 `lab_1f` |
| 点云/深度只能打到地面 | `mesh.usd` 没有接入 `gauss.usda` | 用 Web 控制台或 CLI 重新打包；不要只手动复制 NuRec USDZ |
| RGB 正常但机器人穿透掉落 | 缺少不可见碰撞 mesh | 检查 `<name>_gaussroot.usdz` 是否包含 `mesh.usd` 与 `proxy` 关系 |
| `/map` 不存在 | 转换时没有 `.pcd`、使用了 `--no-map`，或以 `teleop` 模式启动 | 提供 `cloud.pcd`、去掉 `--no-map` 重新转换，或切换到 `ons2` 模式 |
| 地面高度略有偏差 | 扫描地面估计或 `ground_z_offset` 不匹配 | 调整生成 YAML 中的 `scene.ground_z_offset` |
| `pxr` 导入失败 | 未安装 `usd-core` | 执行 `python3 -m pip install -r docs/mt-r2s/mindx2isaacsim/requirements.txt` |

转换内部原理与维护流程请继续阅读 [`tuning-and-maintenance.zh-CN.md`](../ons2/tuning-and-maintenance.zh-CN.md)。
