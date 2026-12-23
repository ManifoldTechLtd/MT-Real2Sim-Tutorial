[English](deployment-and-quickstart.md) | 简体中文

# RUA 部署、快速上手与排障

本指南用于在本地 Isaac Sim 6.2 工作站上部署 **MT-Real2Sim v0.2.1** 的 Fast-RUA 桌面操作路线。

---

## 0. 新机器快速安装

在查看下方服务级详细步骤前，可以先使用仓库自带的一键 onboarding 工具：

```bash
./scripts/setup.sh --check
./scripts/setup.sh --build-isaac
./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets
```

- `docker/Dockerfile.isaac62` 定义了机械臂仿真使用的已验证 `r2s2r-isaac:6.2.0` 镜像。
- `tools/convert_q9000_scene.py` 可将 Q9000 扫描桌面或房间导出转换为 `<name>_gaussroot.usdz`。
- Web 控制台是推荐入口。它只是下文同一组 Docker Compose 与 Python CLI 命令的可视化编排器；CLI 适合无界面服务器、脚本化运行，或单独重启某个微服务进行调试。

---


## 1. 环境要求

### 硬件与系统

- Ubuntu 22.04 / 24.04；可选 GUI 模式需要 X11 桌面
- 支持 Isaac Sim 6.2 的 NVIDIA RTX 显卡（本地已在 RTX 5080 验证）
- NVIDIA 驱动 `>= 570.169`（已验证 `595.112.07`）
- Docker Engine、Docker Compose v2、`nvidia-container-toolkit`
- 足够同时运行 Isaac Sim + SAM3 + Fast-RUA VLM 的显存

### 宿主机 Python 环境

- Web 控制台：系统 `python3` + `pyyaml`
- RUA 模型/Harness 环境：将 `RUA_PYTHON` 指向包含 RUA 依赖的 Python 解释器：

```bash
export RUA_PYTHON=/path/to/rua-env/bin/python
```

该环境需要包含 `numpy`、`opencv-python`（`cv2`）、`httpx`、`fastapi`、`uvicorn`、`torch`、`transformers`、`bitsandbytes`、`Pillow`、`pyyaml`。如果未设置 `RUA_PYTHON`，Web 控制台会使用兼容的本地回退解释器，最终回退到 `sys.executable`。

### 上游 Fast-RUA harness

`r2s2r/rua/adapter.py`、`runner.py`、`session.py`、`proxy.py` 按以下顺序解析上游 harness：

1. 已设置时使用 `RUA_HARNESS_SRC`；
2. 默认尝试本仓库同级目录下的 `../Fast-RUA/harness/src`。

示例：

```bash
export RUA_HARNESS_SRC=/path/to/Fast-RUA/harness/src
```

该目录必须包含 `rua_harness` 包；上游 Fast-RUA 安装无需修改即可使用。

### 模型与资产路径

| 资产 | 预期本地路径 / 挂载 | 使用者 |
|---|---|---|
| Fast-RUA VLM 权重 | `models/Fast-RUA-4B-SFT` | `vlm_server.py --checkpoint` 默认值 |
| SAM3 权重 | `models/sam3/sam3` | `sam3_hf_server.py --checkpoint` 默认值 |
| Franka/Odin 资产 | `models/isaac_franka_62` 挂载为 `/assets` | `docker/compose.arm62.yml` |
| 扫描实景桌面 | `$DATASET_DIR` 内的 `rua_table_gaussroot.usdz`，挂载为 `/dataset/rua_table_gaussroot.usdz` | `real_table` 场景 |
| Isaac Sim 镜像 | `r2s2r-isaac:6.2.0` | `docker/compose.arm62.yml` |

> **VLM 与 SAM3 权重下载说明**：
> - **Fast-RUA VLM（`Haodong082399/Fast-RUA-4B-SFT`）**：HuggingFace 公开权重，无需令牌即可直接自动下载。
> - **SAM3（`facebook/sam3`）**：Meta **门控权限权重**。下载前请先在 <https://huggingface.co/facebook/sam3> 提交免费权限申请，在 <https://huggingface.co/settings/tokens> 生成 Read Token，然后在一键安装向导中填入（仅内存使用、不落盘），或命令行执行 `HF_TOKEN=hf_xxx huggingface-cli download facebook/sam3 --local-dir models/sam3/sam3`。若暂未通过审核，向导会自动跳过 SAM3、照常完成 ONS2 与 VLM 安装，通过后重跑即可补下。

`compose.arm62.yml` 使用 host 网络并挂载：

```text
../r2s2r                  -> /workspace/r2s2r:ro
../lidar_configs          -> /workspace/lidar_configs:ro
$DATASET_DIR              -> /dataset:ro
$FRANKA_ASSETS_DIR       -> /assets:ro
```

为了在可迁移目录中使用，请显式设置资产位置：

```bash
export DATASET_DIR=/path/to/dataset
export FRANKA_ASSETS_DIR=/path/to/models/isaac_franka_62
```

---

## 2. 一键 WebUI 工作流（推荐）

### 启动控制台

```bash
cd /path/to/MT-Real2Sim
python3 webui/server.py --port 8766
```

打开：

```text
http://127.0.0.1:8766/#rua
```

### 运行技术栈

1. 点击 **一键启动 RUA**。控制台会启动：
   - `:18300` SAM3：`${RUA_PYTHON:-python3} r2s2r/rua/sam3_hf_server.py --port 18300`
   - `:18080` Fast-RUA VLM：`${RUA_PYTHON:-python3} r2s2r/rua/vlm_server.py --port 18080`
   - `:18400` Arm Sim：通过 `docker compose -p arm62 -f docker/compose.arm62.yml up -d`
2. 等待三个服务徽标恢复健康。冷缓存下模型加载和 Isaac 启动可能需要数分钟。
3. 选择相机模式：
   - `single_odin`：仅外部 Odin1；
   - `odin_plus_wrist`：外部 + 腕部 Odin1。
4. 选择深度模式：
   - `mesh_depth`：稠密 mesh 深度；
   - `lidar_depth`：仿 LiDAR 深度。
5. 选择或复位任务：`pick_place`、`color_sort`、`drawer_sort`、`real_table`。
6. 输入指令并点击 **运行 RUA 任务**。
7. 检查：
   - 三路实时画面：外部 RGB、外部深度、腕部 RGB；
   - 逐轮推理/代码/stdout 轨迹；
   - 历史、对比、基准导出与高清录制面板。

点击 **停止 RUA** 可停止 compose 栈并终止 SAM3/VLM 进程。

---

## 3. 手动 CLI 启动

除非特别说明，均在仓库根目录执行。

### 3.1 Arm Sim（`:18400`）

无头模式：

```bash
export DATASET_DIR=/path/to/dataset
docker compose -p arm62 -f docker/compose.arm62.yml up -d
docker compose -p arm62 -f docker/compose.arm62.yml logs -f
```

compose 默认已是 `RUN_ARGS=--headless`。工作站 GUI 模式：

```bash
xhost +local:docker
RUN_ARGS= DISPLAY=:1 docker compose -p arm62 -f docker/compose.arm62.yml up -d --force-recreate
```

停止：

```bash
docker compose -p arm62 -f docker/compose.arm62.yml down
```

健康检查：

```bash
curl -s http://127.0.0.1:18400/health
```

### 3.2 SAM3（`:18300`）

```bash
${RUA_PYTHON:-python3} r2s2r/rua/sam3_hf_server.py \
  --host 127.0.0.1 --port 18300 \
  --checkpoint models/sam3/sam3 \
  --cache-images 64
```

健康检查：

```bash
curl -s http://127.0.0.1:18300/health
```

### 3.3 Fast-RUA VLM（`:18080`）

```bash
${RUA_PYTHON:-python3} r2s2r/rua/vlm_server.py \
  --host 127.0.0.1 --port 18080 \
  --checkpoint models/Fast-RUA-4B-SFT
```

需要全精度时添加 `--no-quantize`。健康/模型检查：

```bash
curl -s http://127.0.0.1:18080/health
curl -s http://127.0.0.1:18080/v1/models
```

### 3.4 运行一次自主 episode

```bash
cd /path/to/MT-Real2Sim
${RUA_PYTHON:-python3} -m r2s2r.rua.runner \
  --task real_table \
  --instruction "Put the blue cube into the red box" \
  --camera-mode odin_plus_wrist \
  --depth-mode mesh_depth \
  --pose-source odin_pose \
  --model fast-rua-4b \
  --max-turns 10 \
  --step-limit 120 \
  --budget-s 900 \
  --reset
```

常用参数：

```text
--task pick_place|color_sort|drawer_sort|real_table
--camera-mode single_odin|odin_plus_wrist|dual_odin
--depth-mode mesh_depth|lidar_depth
--pose-source odin_pose|arm_fk
--sim-url http://127.0.0.1:18400
--sam3-url http://127.0.0.1:18300
--vlm-url http://127.0.0.1:18080/v1
--records-dir webui/runtime/rua_records
--run-id custom_name
--reset
```

`--reset` 会在 episode 前复位仿真。不加 `--reset` 时会复用当前仿真状态，适合受控的多步连续实验。

---

## 4. 任务场景

| 任务 | 场景内容 | 示例指令 | 说明 |
|---|---|---|---|
| `pick_place` | 红/蓝/绿方块 + 黑色托盘 | `Put the red cube into the black tray` | 基础测量、抓取、搬运、释放。 |
| `color_sort` | 红/蓝方块 + 红/蓝料盒 | `Sort the red and blue cubes into matching bins` | 多物体顺序操作。 |
| `drawer_sort` | 方块 + 柜子/抽屉 | `Open the drawer and put the red cube inside` | 更难的关节交互；当前基准快照 0/4 成功，是回归改进目标。 |
| `real_table` | 扫描桌面 `rua_table_gaussroot.usdz`、红盒、蓝/绿方块 | `Put the blue cube into the red box` | 照片级扫描场景；支持容器、堆叠与复合任务。 |

对于自定义 Q9000 扫描桌面，使用 `tools/convert_q9000_scene.py --mode tabletop` 转换，并在 `r2s2r/configs/franka_rua_62.yaml` 中设置 `task: real_table` 与 `scene_usdz: /dataset/<name>_gaussroot.usdz`；`scene_position` 是可选对齐项。转换器会打印该片段，且不会覆盖配置文件。

---

## 5. 干净桌面抓取放置演示流程

这是验证开源桌面操作全链路的最短流程：

1. 启动完整技术栈，选择 `real_table` + `odin_plus_wrist` + `mesh_depth`。
2. 复位任务，使扫描桌面、红盒与方块回到初始位姿。
3. 运行标准容器放置指令：
   ```bash
   ${RUA_PYTHON:-python3} -m r2s2r.rua.runner \
  --task real_table \
  --instruction "Put the blue cube into the red box" \
  --camera-mode odin_plus_wrist --depth-mode mesh_depth --reset
   ```
4. 在 Web 控制台观察外部 RGB、外部深度、腕部 RGB，以及逐轮推理/代码/stdout 轨迹。
5. 完成后检查 episode 目录中的 `turns.jsonl`、`states.jsonl`、`summary.json` 与 `final_snapshot.jpg`。
6. 用同一指令切换到 `single_odin` 再运行一次，对比仅外部相机与双 Odin 行为。公平对比时保持相同任务和复位流程。
7. 如需更难的多步检查，可使用 `Put the blue cube into the red box and then put the green cube above the red cube`，并按需增大 `--max-turns`。

预期行为：智能体测量目标方块/容器，从上方接近，在搬运前确认夹持，释放到目标容器或指定支撑上，并在结束前检查最终场景。

---

## 6. 单 Odin1 与双 Odin1 对比

三个服务均健康后运行定量基准：

```bash
${RUA_PYTHON:-python3} -m r2s2r.rua.benchmark_odin \
  --output webui/runtime/rua_records/odin_comparison.json
```

它会：

- Part A 在无遮挡 home 与遮挡 hover 位姿下比较 `single_odin+mesh_depth`、`single_odin+lidar_depth`、`odin_plus_wrist+mesh_depth`，测量红/蓝/绿方块与黑托盘相对仿真真值的误差。
- Part B 可选执行相同模式的完整 Fast-RUA episode。
- `--part-a-only` 跳过完整 episode；`--skip-part-a` 跳过定位测量。

当前本地 Part A 快照：

| 模式 / 位姿 | 平均中心误差 | 平均绝对 Z 误差 | 检出 |
|---|---:|---:|---:|
| `single_odin+mesh_depth`，无遮挡 home | 1.32 cm | 1.05 cm | 4/4 |
| `single_odin+mesh_depth`，遮挡 hover | 1.27 cm | 1.03 cm | 4/4 |
| `single_odin+lidar_depth`，无遮挡 home | 1.13 cm | 0.92 cm | 4/4 |
| `single_odin+lidar_depth`，遮挡 hover | 1.10 cm | 0.86 cm | 4/4 |
| `odin_plus_wrist+mesh_depth`，无遮挡 home | 1.31 cm | 1.05 cm | 4/4 |
| `odin_plus_wrist+mesh_depth`，遮挡 hover | 1.64 cm | 1.45 cm | 4/4 |

静态原始定位在各模式下均为厘米级。双 Odin1 主要提升近距离检查、遮挡消解与抓取/释放验证能力，而非降低静态平均误差。

---

## 7. 输出位置

| 工件 | 位置 |
|---|---|
| episode 目录 | `webui/runtime/rua_records/<run_id>/` |
| runner stdout/stderr | WebUI 启动时位于 `webui/runtime/rua_records/<run_id>/runner.log` |
| RGB/depth 帧 | `webui/runtime/rua_records/<run_id>/frames/` |
| 终帧 | `webui/runtime/rua_records/<run_id>/final_snapshot.jpg` |
| 模型轮次 | `webui/runtime/rua_records/<run_id>/turns.jsonl` |
| 状态/动作流 | `webui/runtime/rua_records/<run_id>/states.jsonl` |
| 运行摘要 | `webui/runtime/rua_records/<run_id>/summary.json` |
| 聚合基准 | `webui/runtime/rua_records/benchmark_stats.json/csv/md` |
| WebUI 启动的 SAM3 日志 | `/tmp/rua_sam3_hf_server.log` |
| WebUI 启动的 VLM 日志 | `/tmp/rua_vlm_server.log` |
| 容器内 Arm Sim 日志 | `/tmp/arm_sim.log` 与 compose logs |

---

## 8. 排障指南

### Arm Sim 一直不健康

- 查看 `docker compose -p arm62 -f docker/compose.arm62.yml logs --tail=200 isaac-rua-arm62`。
- 确认镜像存在：`docker image inspect r2s2r-isaac:6.2.0`。
- 确认 `models/isaac_franka_62` 含 Franka/Odin 资产。
- 使用 `real_table` 前确认 `$DATASET_DIR/rua_table_gaussroot.usdz` 存在。
- Isaac 冷启动 shader/cache 编译可能需要数分钟；不要在编译期间反复重建容器。

### SAM3 或 VLM 无法启动

- 若是 WebUI 启动，读取 `/tmp/rua_sam3_hf_server.log` 或 `/tmp/rua_vlm_server.log`。
- 确认 `${RUA_PYTHON:-python3}` 存在，并能导入 `torch`、`transformers`、`fastapi`、`uvicorn`。
- 确认权重路径存在且文件完整。
- 若 CUDA OOM，保持 VLM 量化开启，关闭无关 GPU 进程，或在 Isaac 完成缓存编译后重启服务。

### `/api/rua/status` 显示 degraded 或 starting

模型/Isaac 启动期间短暂的 `starting` 或 `degraded` 属正常现象。若长期存在，请直接 `curl` 服务并检查日志。

### 腕部相机不可用

- 确认模式是 `odin_plus_wrist` 而不是 `single_odin`。
- `single_odin` 不支持腕部相机调用。
- 若容器以 `ARM_SKIP_WRIST=1` 启动，请去掉该覆盖并重建。

### 深度稀疏或无效

- `mesh_depth` 是稠密 mesh 深度；`lidar_depth` 模拟 LiDAR 深度特性。
- 在 `real_table` 中，有效 LiDAR 返回会尽可能修补无效 mesh-depth 像素。
- 确认位姿跟踪已标定；可使用 WebUI 的复位/标定流程或 `POST /recalibrate_pose`。

### 抓取失败或撞桌

- 使用已验证方块抓取平面 `z=0.048 m`，不要用 `z=0.040 m`。
- 先到物体正上方（`z≈0.16 m`），再竖直下降。
- 单独调用闭合夹爪，横向搬运前确认 `holding`。

### 测量或检测不稳定

- 确认当前相机模式正确；`single_odin` 会有意拒绝腕部相机调用。
- 等仿真器与位姿链路稳定后重新运行 `measure_test`。
- 如果物体在 episode 外被手动移动，基准测试前先复位任务。

### episode 因轮数或步数上限停止

- 对复杂多步指令增大 `--max-turns` 或 `--step-limit`。
- 检查 `turns.jsonl` 是否反复测量失败或 API 拒绝。
- `benchmark_stats.md` 展示聚合失败类别；在 2026-12-19 快照中，`turn_or_step_limit` 是最大类别。

### 端口冲突

检查监听：

```bash
ss -ltnp | grep -E ':(18400|18300|18080|8766)\b'
```

使用 **停止 RUA** 停止 WebUI 管理的技术栈，或手动停止 compose 并终止残留的 `sam3_hf_server.py` / `vlm_server.py` 进程。
