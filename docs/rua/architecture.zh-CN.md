[English](architecture.md) | 简体中文

# RUA 架构与代码地图

> 范围：本仓库开源的 Fast-RUA 桌面操作路线——Real2Sim 扫描场景、Isaac Sim 6.2 Franka、单/双 Odin1 RGB-D 感知、SAM3、本地 Fast-RUA VLM、原始持久 Python Harness、`OdinRecorder` 与中英文 Web 控制台。

![RUA 系统架构](../../asset/display/rua_architecture_en.jpeg)

**图 1. Real2Sim + Fast-RUA 桌面操作架构。** 扫描桌面与机器人资产在 Isaac Sim 6.2 中实例化；Arm Sim 在 `:18400` 暴露 RGB-D、位姿、状态与控制；SAM3 `:18300`、VLM `:18080` 与持久 Python Harness 构成算法层；Web 控制台 `:8766` 负责服务编排、实时 episode 可视化与录制产物管理。

![Fast-RUA 原始推理闭环](../../asset/display/rua_inference_en.jpeg)

**图 2. Fast-RUA 原始闭环推理。** 任务提示、相机观测、Python API 契约与历史工具反馈输入本地非思考型 VLM。模型输出简洁 Python 工具调用；持久 Harness 通过 `find/measure/goto/arc/gripper/look` 执行，并把观测、状态、stdout 或错误返回给第 `t+1` 轮。

![Fast-RUA 后训练流程](../../asset/display/rua_training_en.jpeg)

**图 3. Fast-RUA 训练流程。** 上游 Fast-RUA 将简洁推理 SFT 与仿真在线 GRPO 强化学习结合。本仓库提供可复现的 Real2Sim 执行与录制环境，其产物可检查、导出，并用于后续数据工程。

---

## 1. 系统总览

桌面操作路线连接四层：

1. **真实/扫描资产层**：合成桌面任务，或经 Q9000 + MindCloudX AI 重建并转换的 Isaac Sim USDZ 场景。
2. **Isaac Sim 6.2 运行时**：Franka 操作、桌面物理、外部 Odin1、可选腕部 Odin1、稠密 mesh 深度或类 LiDAR 深度。
3. **Fast-RUA 算法层**：SAM3 分割、本地 OpenAI 兼容 VLM 推理、持久 Python 工具执行与成功判定。
4. **操作与数据层**：Web 控制台、实时 MJPEG 通道、手动控制、基准统计、`OdinRecorder`、MP4/WebM 录制与 episode 回放。

两条通信总线连接各层：

- **Sim ↔ 算法 HTTP 总线**：观测、深度、相机位姿、机器人状态、运动命令、夹爪命令、复位与配置。
- **算法 ↔ Web REST/artifact 总线**：进程编排、episode 启停、逐轮日志、实时图像、基准数据、视频与录制文件。

## 2. 运行时执行流程

1. `webui/server.py` 启动 Arm Sim、SAM3 与 VLM，或由用户手动启动。
2. `runner.py` 准备仿真任务、相机模式、深度模式与位姿来源。
3. `Real2SimSession` 打开持久 Fast-RUA Python worker，并注入任务卡与首批相机观测。
4. VLM 返回简洁推理与 Python 代码。
5. `Real2SimHost.dispatch()` 校验相机名、适配 bench 便捷调用形式，并调用上游 Harness 操作。
6. `SimBackend` 把运动与夹爪操作翻译成 Arm Sim HTTP 调用。
7. `DepthScene` 结合 SAM3 mask、深度、相机内参和相机位姿实现 `find`、`measure`、`to_world` 与 `to_pixel`。
8. `OdinRecorder` 写入观测、状态、动作、模型轮次、标定、终帧和 summary 元数据。
9. 每次完成的运行结束后，`stats.py` 重建聚合基准表。

## 3. 代码地图

| 路径 | 职责 |
|---|---|
| `r2s2r/rua/arm_sim.py` | `:18400` Isaac Sim 6.2 Franka 桌面服务；负责场景复位、RGB-D 采集、位姿跟踪、运动、夹爪、成功谓词与 MJPEG 流。 |
| `r2s2r/rua/sam3_hf_server.py` | `:18300` 本地 SAM3 分割服务；向 `DepthScene` 提供 OpenAI 风格分割接口。 |
| `r2s2r/rua/vlm_server.py` | `:18080` 本地 OpenAI 兼容 Fast-RUA VLM 服务；使用非思考 chat template 生成简洁工具调用。 |
| `r2s2r/rua/adapter.py` | Real2Sim 适配层。`SimBackend` 将 Harness 动作映射为 Arm Sim HTTP；`Real2SimHost` 连接相机校验、`DepthScene`、录制观测日志与上游 `ArmHost`。 |
| `r2s2r/rua/proxy.py` | 暴露给生成 Python 的机器人 API 兼容层。支持灵活的 `look(..., masks=...)`、默认相机 `to_world` 形式与 `Grip.ok` 兼容。 |
| `r2s2r/rua/session.py` | Fast-RUA `Session` 实现。构建任务卡、管理初始图像、评估几何成功谓词并记录逐轮模型输出。 |
| `r2s2r/rua/runner.py` | CLI episode 入口。准备仿真状态、创建 `OdinRecorder`、构造设置、运行 episode、写入最终产物并刷新基准统计。 |
| `r2s2r/rua/recorder.py` | `OdinRecorder` 以及 RGB-D/状态编码解码工具，用于帧级 episode 采集。 |
| `r2s2r/rua/stats.py` | 从 episode 目录聚合 benchmark，输出 JSON/CSV/Markdown。 |
| `r2s2r/rua/benchmark_odin.py` | 单/双 Odin 相机、深度与位姿配置的定量比较工具。 |
| `r2s2r/rua/prompts/single_odin.md` | 仅外部 Odin1 模式的系统提示词。 |
| `r2s2r/rua/prompts/odin_plus_wrist.md` | 外部 + 腕部 Odin1 模式的系统提示词。 |
| `r2s2r/configs/franka_rua_62.yaml` | Arm Sim 场景、资产、相机、深度、位姿与控制配置。 |
| `docker/compose.arm62.yml` | Arm Sim 容器编排。 |
| `webui/server.py` | `:8766` 本地操作控制台与 REST/artifact API。 |
| `webui/static/index.html` | 单文件中英文 Web 控制台前端。 |

## 4. 感知、深度与位姿契约

### 相机模式

| 模式 | 活动相机 | 适用场景 |
|---|---|---|
| `single_odin` | `over_shoulder` | 最小外部 RGB-D 基线与受控对比。 |
| `odin_plus_wrist` | `over_shoulder`、`wrist` | 全局搜索结合近距离检查、遮挡消解以及最终抓取/释放确认。 |

部分接口仍接受 `dual_odin` 作为向后兼容别名；规范状态名为 `odin_plus_wrist`。

### 深度模式

| 模式 | 含义 | 取舍 |
|---|---|---|
| `mesh_depth` | 对碰撞/mesh 场景射线求交得到的稠密深度。 | 对小桌面物体的几何连续性最好。 |
| `lidar_depth` | 类 LiDAR 的稀疏深度行为。 | 更接近传感器退化特性，适合鲁棒性对比。 |

在 `real_table` 中，无效 mesh 深度像素会在可行时使用有效 LiDAR 返回修复。

### 位姿来源

| 来源 | 含义 |
|---|---|
| `odin_pose` | 相机位姿来自仿真 Odin1 位姿链，并以 OpenCV 约定 `T_base_cam_cv` 暴露。 |
| `arm_fk` | 在适用场景下，腕部相机位姿回退到 Franka 正运动学。可以作为对比基线使用。 |

RGB-D 帧、内参 `K`、相机位姿、机器人状态与时间戳会作为同一个观测包解码，确保几何投影使用一致数据。

## 5. 持久 Python Harness 契约

生成的 Python 在持久 worker 中运行，`robot`、`np`、`math` 跨轮保留。标准动作/感知接口为：

```text
goto, arc, gripper, home, wait, find, measure, to_world, to_pixel,
look, state, image, depth, camera, task, things
```

关键语义：

- `goto` 在机械臂基座坐标中移动平行夹爪指垫之间的抓取点。
- `arc` 绕轴旋转，用于铰链类交互。
- `gripper` 开合平行夹爪并暴露夹持反馈。
- `find` 在指定相机中调用 SAM3 获取语义 mask。
- `measure` 结合 mask、深度、内参和位姿估计物体中心、尺寸、顶高与抓取方向。
- `look` 刷新视觉观测，也可给指定 mask 或测量物体描边。
- `to_world` 与 `to_pixel` 在相机像素和机械臂基座三维坐标之间转换。

## 6. 录制与评估产物

每个 episode 目录包含一致产物：

| 产物 | 用途 |
|---|---|
| `meta.json` | run ID、任务、指令、相机/深度/位姿模式、模型与启动元数据。 |
| `frames/` | 外部与腕部相机的同步 RGB 图像和深度数组。 |
| `states.jsonl` | 按仿真步索引的机器人状态与动作记录。 |
| `turns.jsonl` | 模型文本、生成 Python、stdout、错误、token/时延与逐轮状态。 |
| `harness/` | 上游 Fast-RUA worker/session 产物。 |
| `final_snapshot.jpg` | 外部相机最终视觉状态。 |
| `summary.json` | 成功标志、结束原因、轮/步数、时长、错误与产物指针。 |

`webui/runtime/rua_records/benchmark_stats.*` 按任务、相机模式、深度模式、指令、失败类别、轮数、步数、时延和耗时聚合已完成 episode。

## 7. Web 控制台操作模型

Web 控制台是主操作入口，提供：

- Arm Sim、SAM3 与 VLM 一键启停；
- 相机/深度/位姿/任务控制与场景复位；
- 外部 RGB、外部深度图、腕部 RGB 三路实时画面；
- 手动 home/夹爪/微动/测量控制；
- 单帧与连续 RGB-D 录制；
- 自主 episode 启停与逐轮推理/代码实时显示；
- 历史 episode 表、终帧预览、基准导出与对比面板；
- Isaac 高清 MP4 与浏览器 WebM 录制。

控制台调用的正是部署文档中的同一组容器与 Python 入口。CLI 仍适用于无界面服务器与单服务调试。

## 8. 坐标与控制约束

- 单位为米与角度。
- 机械臂基座坐标原点在基座板。
- `+X` 指向前方桌面，`+Y` 向左，`+Z` 向上。
- 桌面严格为 `z = 0.0 m`。
- 像素 `(x, y) = (column, row)`，原点在图像左上角。
- 默认俯视抓取姿态为 `pitch=90, yaw=180, roll=0`。
- 平行夹爪张开间隙约 `0.08 m`。
- 对 4.5 cm 方块，本仿真验证的抓取 TCP 高度为 `z = 0.048 m`；不要下降到 `z = 0.040 m`。
- 横向搬运前先升高，夹爪开合使用独立调用；结果不确定时重新检查或测量。

## 9. 设计边界

- Arm Sim 拥有真实执行的物理状态；生成 Python 不直接改写仿真器状态。
- SAM3 与 VLM 是独立 localhost 服务，可独立重启或替换。
- 上游 Fast-RUA harness 仍是标准工具语义来源；本仓库在其外增加 Real2Sim 传输、相机校验、录制与操作工具。
- `webui/runtime/` 下的录制运行产物是本地实验输出，不属于源代码。
- 外部模型与仿真器依赖没有 vendored 到本仓库，仍受各自上游协议约束。

## 10. 相关文档

- [RUA 部署、快速上手与排障](deployment-and-quickstart.zh-CN.md)
- [RUA 数据接口与端口契约](api-and-interfaces.zh-CN.md)
- [Q9000 扫图与一键场景转换](../guides/q9000-scanning-guide.zh-CN.md)
