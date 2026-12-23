[English](api-and-interfaces.md) | 简体中文

# RUA 数据接口与端口契约

本文档是 **MT-Real2Sim v0.2.1** Fast-RUA 桌面操作技术栈的接口参考。所有服务默认仅绑定本机 localhost。

---

## 1. 服务拓扑与端口

| 服务 | 实现 | 默认绑定 | 作用 |
|---|---|---:|---|
| Isaac Sim Franka Arm Sim | `r2s2r/rua/arm_sim.py` | `127.0.0.1:18400` | 物理仿真、RGB-D/LiDAR 合成、运动、任务复位、位姿跟踪。 |
| SAM3 分割 | `r2s2r/rua/sam3_hf_server.py` | `127.0.0.1:18300` | 图像缓存 + 文本/点/框提示分割掩码。 |
| Fast-RUA VLM | `r2s2r/rua/vlm_server.py` | `127.0.0.1:18080` | 本地 OpenAI 兼容 VLM；API base 通常为 `http://127.0.0.1:18080/v1`。 |
| Web 控制台 | `webui/server.py` | `127.0.0.1:8766` | 浏览器 UI、服务编排、反向代理、episode、录制与基准 API。 |

主要数据流：

```text
浏览器 -> Web 控制台 :8766 -> Arm Sim :18400
                            -> SAM3 :18300
                            -> VLM :18080/v1
Fast-RUA runner -> Arm Sim :18400 + SAM3 :18300 + VLM :18080/v1
```

---

## 2. Arm Sim HTTP API（`:18400`）

由 `r2s2r/rua/arm_sim.py` 使用 FastAPI 实现。

### 2.1 GET 端点

| 方法与路径 | 查询 / 请求体 | 响应契约 |
|---|---|---|
| `GET /health` | 无 | `{ok, pid, task, step}`；初始化中可能 `ok=false` 或 503。 |
| `GET /state` | 无 | 当前状态：`task`、`tcp_xyz`、`T_base_tcp`（4x4）、`joints`、`gripper`、`success`、`object_success`、`camera_mode`、`depth_mode`、`pose_source`、`odin_poses`、`step`、`camera_K`、`object_positions`。 |
| `GET /observe` | 可选 `camera_mode`、`depth_mode` | 打包观测：`jpeg_b64`、`depth_zlib_b64`、`depth_dtype=float32`、`K`、`T_base_cam_cv`、`h`、`w`；可选嵌套 `wrist` 包；另有 `state`、`gt_objects`、`lidar_points`、`lidar_kind`、`pose_source`、`odin_poses`、`wrist_lidar_kind`。 |
| `GET /frame.jpg` | `cam=odin_rgb\|odin_depth\|wrist_rgb` | JPEG 字节，`Cache-Control: no-store`。非法相机返回 400；启动中返回 503。 |
| `GET /stream.mjpeg` | 同 `cam` | `multipart/x-mixed-replace; boundary=frame` MJPEG 流。 |
| `GET /gui_camera` | 无 | GUI 视口相机 `{ok, position, target, focal_length}` 或 `{ok:false,error}`。 |

### 2.2 POST 端点

| 方法与路径 | 关键 JSON 字段 | 响应契约 |
|---|---|---|
| `POST /config` | `camera_mode: single_odin\|odin_plus_wrist\|dual_odin`；`depth_mode: mesh_depth\|lidar_depth`；`pose_source: odin_pose\|arm_fk`；可选 GUI 专用 `indirect_diffuse` | `{ok:true, camera_mode, depth_mode, pose_source, indirect_diffuse?}`。`dual_odin` 会归一化为 `odin_plus_wrist`。 |
| `POST /goto` | `xyz:[x,y,z]` 或 `x/y/z`，或完整 4x4 `pose`；可选 `pitch=90`、`yaw=180`、`roll=0`、`speed`、`grip` | 运动结果：`moved`、`end`（4x4）、`target`（4x4）、`pos_error_m`、`angle_error_deg`、`reached`、`state`，同时嵌在 `result`。IK 失败时 `moved:false` 并带错误字符串。 |
| `POST /arc` | `center:[x,y,z]`，可选 `axis:[x,y,z]`（默认 `[0,0,1]`）、`angle`（绝对值 <=180 按角度，否则按弧度）、`speed`、`grip` | 与 `/goto` 相同的运动结果。 |
| `POST /gripper` | `value`、`opening` 或 `grip`；支持 `open/close`、布尔值、`1/0` | 夹爪状态 `{width_m, opening, holding, finger1, finger2}`，并嵌套在 `result`。 |
| `POST /home` | 空对象 | 回 home 的关节/笛卡尔恢复运动，打开夹爪，返回运动结果。 |
| `POST /wait` | `seconds` 或 `duration` | `{result:{waited_s}, state}`。 |
| `POST /reset` | `task: pick_place\|color_sort\|drawer_sort\|real_table` | 重建物体位姿并重新标定位姿后返回 `{ok:true, task, state, gt_objects}`。 |
| `POST /gui_camera` | 可选 `position`、`target`、`focal_length` | 设置 GUI 俯视相机，返回辅助函数结果。 |
| `POST /recalibrate_pose` | 空对象 | 重置/重标定位姿跟踪器并返回结果。 |

多数仿真异常以 HTTP 500 加 `{error: "..."}` 返回。

### 2.3 关键状态子字段

`gripper`：

```json
{"width_m": 0.08, "opening": 1, "holding": false, "finger1": 0.04, "finger2": 0.04}
```

`odin_poses` 将 `odin_ext` 与可选 `odin_wrist` 映射到位姿记录。下游投影与测量代码使用 `T_base_cam_cv` 与可选 `xyz`。`camera_K` 将相同相机 key 映射到 3x3 内参。

---

## 3. SAM3 HTTP API（`:18300`）

由 `r2s2r/rua/sam3_hf_server.py` 实现。

| 方法与路径 | 请求 | 响应 |
|---|---|---|
| `GET /health` | 无 | `{ok:true, model:"sam3-hf", gpu_name, mem_mb, torch_alloc_mb, torch_reserved_mb, torch_peak_mb, images_cached, cache_capacity, requests, counts, checkpoint, pid, uptime_s}`。 |
| `POST /image` | 必须且只能提供一种图像编码：`png_b64`、`jpeg_b64`，或带 `shape:[h,w]` 的原始 `rgb_b64` | `{image_id, cached, h, w, ms}`。图像边长必须在 8..4096 px。 |
| `POST /segment` | `image_id` 加 `text`，或 `points`/`labels`，或 `box`；可选 `max_masks`（1..64，默认 8）、`min_score`（0..1）、`multimask` | `{masks:[{score, box, area, png_b64}], kind, h, w, ms, wait_ms}`。`kind` 为 `text`、`points`、`box` 或 `points+box`。 |

提示词校验细节：

- `text` 与 `points`、`labels`、`box` 互斥；最长 300 字符。
- `points` 最多 64 个 `[x,y]` 像素坐标；`labels` 每点一个 `1`（正点）或 `0`（负点）。
- `box` 为 `[x0,y0,x1,y1]`，会裁剪到图像边界。
- `image_id` 必须精确等于 `/image` 返回的字符串；未知 ID 返回 404。
- 掩码 `box` 是闭区间像素坐标 `[x0,y0,x1,y1]`；`png_b64` 为二值 PNG 掩码。

---

## 4. Fast-RUA VLM OpenAI 兼容 API（`:18080`）

由 `r2s2r/rua/vlm_server.py` 实现。固定模型 ID 为 `fast-rua-4b`。

| 方法与路径 | 请求 | 响应 |
|---|---|---|
| `GET /health` | 无 | `{ok:true, model:"fast-rua-4b", mem_mb, torch_alloc_mb, torch_reserved_mb, torch_peak_mb, busy, pid, uptime_s, requests}`。 |
| `GET /v1/models` | 无 | OpenAI 风格 `{object:"list", data:[{id:"fast-rua-4b", object:"model", created, owned_by:"local"}]}`。 |
| `POST /v1/chat/completions` | OpenAI 风格 `messages`；可选 `tools`、`max_tokens`/`max_new_tokens`、`temperature`、`top_p`、`stream`、`stream_options.include_usage` | 非流式：OpenAI 风格 chat completion，含 `choices[0].message.content` 或 `tool_calls`、`finish_reason`、`usage`。流式：SSE `chat.completion.chunk`，以 `[DONE]` 结束。 |

图像输入遵循 OpenAI 多模态 message 结构。`decode_image_url()` 支持 HTTP(S) URL 与 base64 data URL；服务端会把混合文本/图像内容规范化到 processor 输入。`parse_tool_calls()` 将模型输出的工具调用解析为结构化 `tool_calls`。

默认启动使用 4-bit NF4 量化；显存充足时可用 `--no-quantize` 运行全精度。

---

## 5. Web 控制台 RUA API（`:8766`）

由 `webui/server.py` 实现。它们是浏览器契约，额外提供校验、缓存与安全的进程编排。

### 5.1 GET 端点

| 路径 | 查询 | 作用 / 响应 |
|---|---|---|
| `/api/rua/status` | 无 | `arm_sim`、`sam3`、`vlm` 健康状态；缓存机械臂状态；当前 episode 元数据。 |
| `/api/rua/frame` | `cam=odin_rgb\|odin_depth\|wrist_rgb` | 代理 JPEG 帧，带短窗口合并与旧帧保护。 |
| `/api/rua/stream` | 同 `cam` | 代理 Arm Sim `/stream.mjpeg` MJPEG 流。 |
| `/api/rua/episode/log` | 可选 `run_id` | `{run_id, running, instruction, turns, summary, log_tail}`；turns 来自 `turns.jsonl`。 |
| `/api/rua/records` | 无 | `{records:[{run_id, meta, summary, frames, has_final_snapshot, mtime}]}`，按最新排序。 |
| `/api/rua/compare` | 无 | 可选 `odin_comparison.json`、按相机+深度模式聚合的成功率/轮数/时长/时延，以及重新生成的基准统计。 |
| `/api/rua/stats` | 无 | 重新生成的基准统计对象。 |
| `/api/rua/stats/export` | `fmt=csv\|md\|json` | 下载 `rua_benchmark_stats.csv`、`.md` 或 `.json`。 |
| `/api/rua/videos` | 无 | 列出本地 RUA 视频名称/大小/修改时间。 |
| `/api/rua/video` | `file=<安全文件名>` | 返回白名单内的本地 MP4。 |
| `/api/rua/record_image` | `run_id`、`file` | 安全返回所选记录目录内的 JPG/PNG。 |

### 5.2 POST 端点

| 路径 | 关键 JSON 字段 | 作用 / 响应 |
|---|---|---|
| `/api/rua/stack` | `action:start\|stop`；`service:all\|arm_sim\|sam3\|vlm`；可选 `gui`、`headless` | 启动/停止 RUA 服务栈。启动时 SAM3/VLM 会按 `RUA_PYTHON` / 本地解释器回退链以后台 Python 进程运行，Arm Sim 通过 `docker compose -p arm62` 启动；响应含各服务结果与当前状态。 |
| `/api/rua/config` | `camera_mode`、`depth_mode`、`pose_source` | 校验并转发模式配置到 Arm Sim。 |
| `/api/rua/arm` | `op` 与操作特定字段 | 统一手动机械臂操作端点；见下表。 |
| `/api/rua/record` | `action:snapshot\|start\|stop` | 手动单帧或连续 RGB-D 录制。 |
| `/api/rua/episode/start` | `instruction`、`task`、`camera_mode`、`depth_mode`、`pose_source`，可选 `run_id`、`max_turns`、`vlm_url`、`model`、`api_key`、`reset` | 启动 `python -m r2s2r.rua.runner`；响应 `{ok, run_id, pid}`。 |
| `/api/rua/episode/stop` | 空 | 向活动 episode 进程发送 SIGTERM；`{ok, stopped}`。 |

`/api/rua/arm` 操作：

| `op` | 额外字段 | 行为 |
|---|---|---|
| `home` | 无 | 代理 Arm Sim `/home`。 |
| `reset` | `task` | 复位任务并回 home；无活动 episode 时清理旧 episode 选择。 |
| `gripper` | `opening`（`open`/`close` 或数值） | 代理 `/gripper`。 |
| `nudge` | `dx`、`dy`、`dz` | 读取当前 TCP，将目标夹紧到 `x [0.18,0.75]`、`y [-0.40,0.40]`、`z [0.04,0.65]`，再执行俯视 `/goto`。 |
| `measure_test` | 无 | 对基准物体执行 SAM3 相对真值的定位测量，返回平均误差统计。 |

---

## 6. 持久 Python Harness 智能体 API

Fast-RUA episode 中，生成的 Python 在持久 kernel 中运行，`robot`、`np`、`math` 会跨 cell 保留。可用机器人方法：

```text
goto, arc, gripper, home, wait, find, measure, to_world, to_pixel,
look, state, image, depth, camera, task, things
```

重要语义：

- `robot` 跨轮次持久存在；应按多阶段任务组织，而不是一次性脚本。
- `robot.find('over_shoulder', 'red cube')` 相机名在前；本 bench 也支持 `robot.measure('red cube')` 等简化形式。
- `single_odin` 中仅 `over_shoulder` 有效；`odin_plus_wrist` 中 `over_shoulder` 与 `wrist` 均有效。
- 给既有 masks/things 描边时优先使用 `robot.look(..., masks=[...])`。
- `robot.to_world('over_shoulder', (u, v))` 相机名在前，然后才是像素。代理层也支持 bench 定制的默认相机形式。

### 坐标系规则

- 单位为米与角度。
- 机械臂基座坐标原点在基座板。
- `+X` 朝向前方桌面。
- `+Y` 向左，`+Z` 向上。
- 桌面严格为 `z = 0.0 m`。
- 像素 `(x,y) = (column,row)`，原点在图像左上角。
- 默认俯视抓取姿态：`pitch=90, yaw=180, roll=0`。
- 平行夹爪张开间隙约 `0.08 m`。
- 对 4.5 cm 方块，本仿真安全抓取 TCP 高度为 `z = 0.048 m`。不要下降到 `z = 0.040 m`。

---

## 7. 录制工件 schema

每次自主运行目录：

```text
webui/runtime/rua_records/<run_id>/
```

### `meta.json`

recorder 打开时创建，并随标定/位姿信息更新：

```json
{
  "run_id": "...",
  "created_at": "YYYY-MM-DDTHH:MM:SS+0800",
  "task": "real_table",
  "instruction": "...",
  "camera_mode": "odin_plus_wrist",
  "depth_mode": "mesh_depth",
  "model": "fast-rua-4b",
  "pose_source": "odin_pose",
  "odin_intrinsics": {"K": [[...],[...],[...]], "w": 640, "h": 360},
  "odin_extrinsics": {"T_base_cam_cv": [[...],[...],[...],[...]]},
  "odin_poses": {"odin_ext": {}, "odin_wrist": {}}
}
```

### `states.jsonl`

每行是一个观测或动作 JSON。常见字段：

```json
{
  "step": 1,
  "ts": 1766,
  "tcp_xyz": [0.35, 0.0, 0.36],
  "angles": null,
  "joints": [0.0],
  "gripper": {"width_m": 0.08, "opening": 1, "holding": false},
  "gt_objects": {"blue_cube": {"pos": [0.42, 0.06, 0.023]}},
  "task_success": false,
  "sim_step": 123,
  "pose_source": "odin_pose",
  "odin_poses": {"odin_ext": {}, "odin_wrist": {}},
  "odin_rgb": "frames/step_0001_odin_rgb.jpg",
  "odin_depth": "frames/step_0001_odin_depth.npy",
  "wrist_rgb": "frames/step_0001_wrist_rgb.jpg",
  "wrist_depth": "frames/step_0001_wrist_depth.npy",
  "action": {"op": "gripper", "args": {"opening": 0.0}, "result": {}}
}
```

### `turns.jsonl`

每行是一次模型交互：

```json
{
  "turn": 1,
  "ts": 1766,
  "latency_s": 3.21,
  "prompt_tokens": 1234,
  "completion_tokens": 120,
  "text": "模型推理 / 回复文本",
  "code": "kernel 执行的 python 代码",
  "stdout": "执行输出",
  "error": null,
  "finish": false,
  "success": false,
  "steps": 12
}
```

### `summary.json`

```json
{
  "run_id": "...",
  "camera_mode": "odin_plus_wrist",
  "depth_mode": "mesh_depth",
  "task": "real_table",
  "instruction": "...",
  "success": true,
  "turns": 6,
  "steps": 45,
  "duration_s": 92.757,
  "avg_turn_latency_s": 5.1,
  "total_prompt_tokens": 12000,
  "total_completion_tokens": 900,
  "frames_recorded": 18,
  "end_reason": "episode_over",
  "final_snapshot": ".../final_snapshot.jpg",
  "episode_errors": [],
  "harness_result": ".../harness/result.json",
  "record_dir": "..."
}
```

### 基准聚合文件

位于 `webui/runtime/rua_records/`：

- `benchmark_stats.json`：机器可读聚合；
- `benchmark_stats.csv`：表格导出；
- `benchmark_stats.md`：人类可读表格；
- `odin_comparison.json`：`benchmark_odin.py` 的可选输出。

聚合 schema 包含 `overall` 计数/比例/均值、按 `(task, camera, depth)` 分组、按 instruction 分组、失败类别计数和逐运行表格。

---

## 8. 安全与兼容性说明

- 所有服务默认仅绑定 localhost；如需对外暴露，应只通过可信基础设施。
- WebUI 文件服务接口会校验路径穿越与文件类型。
- Arm Sim adapter 会把大于 0 且低于 `0.048 m` 的 TCP 抓取高度夹紧到 `0.048 m`，避免撞桌。
- `dual_odin` 是向后兼容输入别名，规范状态名为 `odin_plus_wrist`。
- 仿真 `/state` 可能暴露真值 `object_positions`，其用途是评测/调试。Fast-RUA 提示词明确要求智能体使用实时测量，而不是把真值当作感知输入。
