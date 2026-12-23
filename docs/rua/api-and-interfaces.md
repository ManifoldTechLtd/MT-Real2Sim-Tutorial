English | [简体中文](api-and-interfaces.zh-CN.md)

# RUA Data Interfaces & Port Contracts

This document is the interface reference for the Fast-RUA tabletop-manipulation stack in **MT-Real2Sim v0.2.1**. All bindings are localhost-only by default.

---

## 1. Service topology and ports

| Service | Implementation | Default bind | Role |
|---|---|---:|---|
| Isaac Sim Franka Arm Sim | `r2s2r/rua/arm_sim.py` | `127.0.0.1:18400` | Physics simulation, RGB-D/LiDAR synthesis, motion, task reset, pose tracking. |
| SAM3 segmentation | `r2s2r/rua/sam3_hf_server.py` | `127.0.0.1:18300` | Image cache + segmentation masks for text/point/box prompts. |
| Fast-RUA VLM | `r2s2r/rua/vlm_server.py` | `127.0.0.1:18080` | OpenAI-compatible local VLM endpoint; API base normally `http://127.0.0.1:18080/v1`. |
| Web Console | `webui/server.py` | `127.0.0.1:8766` | Browser UI, orchestration, reverse proxy, episode, recording, and benchmark APIs. |

Primary data flow:

```text
Browser -> Web Console :8766 -> Arm Sim :18400
                              -> SAM3 :18300
                              -> VLM :18080/v1
Fast-RUA runner -> Arm Sim :18400 + SAM3 :18300 + VLM :18080/v1
```

---

## 2. Arm Sim HTTP API (`:18400`)

Implemented with FastAPI in `r2s2r/rua/arm_sim.py`.

### 2.1 GET endpoints

| Method & path | Query / body | Response contract |
|---|---|---|
| `GET /health` | none | `{ok, pid, task, step}`; `ok=false`/503 while initializing. |
| `GET /state` | none | Current state object: `task`, `tcp_xyz`, `T_base_tcp` (4x4), `joints`, `gripper`, `success`, `object_success`, `camera_mode`, `depth_mode`, `pose_source`, `odin_poses`, `step`, `camera_K`, `object_positions`. |
| `GET /observe` | optional `camera_mode`, `depth_mode` | Packed observation: `jpeg_b64`, `depth_zlib_b64`, `depth_dtype=float32`, `K`, `T_base_cam_cv`, `h`, `w`; optional nested `wrist` packet; plus `state`, `gt_objects`, `lidar_points`, `lidar_kind`, `pose_source`, `odin_poses`, `wrist_lidar_kind`. |
| `GET /frame.jpg` | `cam=odin_rgb\|odin_depth\|wrist_rgb` | JPEG bytes, `Cache-Control: no-store`. Invalid camera returns 400; startup returns 503. |
| `GET /stream.mjpeg` | same `cam` values | `multipart/x-mixed-replace; boundary=frame` MJPEG stream. |
| `GET /gui_camera` | none | GUI viewport camera `{ok, position, target, focal_length}` or `{ok:false,error}`. |

### 2.2 POST endpoints

| Method & path | Key JSON fields | Response contract |
|---|---|---|
| `POST /config` | `camera_mode: single_odin\|odin_plus_wrist\|dual_odin`; `depth_mode: mesh_depth\|lidar_depth`; `pose_source: odin_pose\|arm_fk`; optional GUI-only `indirect_diffuse` | `{ok:true, camera_mode, depth_mode, pose_source, indirect_diffuse?}`. `dual_odin` is normalized to `odin_plus_wrist`. |
| `POST /goto` | either `xyz:[x,y,z]` or `x/y/z`, or full 4x4 `pose`; optional `pitch=90`, `yaw=180`, `roll=0`, `speed`, `grip` | Motion result with `moved`, `end` (4x4), `target` (4x4), `pos_error_m`, `angle_error_deg`, `reached`, `state`; also repeated under `result`. IK failure returns `moved:false` and an error string. |
| `POST /arc` | `center:[x,y,z]`, optional `axis:[x,y,z]` default `[0,0,1]`, `angle` (degrees if magnitude <=180, radians otherwise), `speed`, `grip` | Same motion-result shape as `/goto`. |
| `POST /gripper` | `value`, `opening`, or `grip`; accepted values include `open/close`, booleans, `1/0` | Gripper state `{width_m, opening, holding, finger1, finger2}`, also nested as `result`. |
| `POST /home` | empty object | Cartesian/joint recovery move to home, opens gripper, returns motion-result shape. |
| `POST /wait` | `seconds` or `duration` | `{result:{waited_s}, state}`. |
| `POST /reset` | `task: pick_place\|color_sort\|drawer_sort\|real_table` | `{ok:true, task, state, gt_objects}` after rebuilding object poses and recalibrating pose tracking. |
| `POST /gui_camera` | optional `position`, `target`, `focal_length` | Sets GUI overview camera; returns GUI camera helper result. |
| `POST /recalibrate_pose` | empty object | Re-seeds pose trackers and returns recalibration result. |

Errors are JSON objects of the form `{error: "..."}` with HTTP 500 in most simulator exceptions.

### 2.3 Important state subfields

`gripper`:

```json
{"width_m": 0.08, "opening": 1, "holding": false, "finger1": 0.04, "finger2": 0.04}
```

`odin_poses` maps `odin_ext` and optionally `odin_wrist` to pose records. Downstream projection and measurement code uses `T_base_cam_cv` and, when available, `xyz`. `camera_K` maps the same camera keys to 3x3 intrinsics.

---

## 3. SAM3 HTTP API (`:18300`)

Implemented in `r2s2r/rua/sam3_hf_server.py`.

| Method & path | Request | Response |
|---|---|---|
| `GET /health` | none | `{ok:true, model:"sam3-hf", gpu_name, mem_mb, torch_alloc_mb, torch_reserved_mb, torch_peak_mb, images_cached, cache_capacity, requests, counts, checkpoint, pid, uptime_s}`. |
| `POST /image` | exactly one image encoding: `png_b64`, `jpeg_b64`, or raw `rgb_b64` with `shape:[h,w]` | `{image_id, cached, h, w, ms}`. Images must be 8..4096 px per side. |
| `POST /segment` | `image_id` plus either `text`, or `points`/`labels`, or `box`; optional `max_masks` (1..64, default 8), `min_score` (0..1), `multimask` | `{masks:[{score, box, area, png_b64}], kind, h, w, ms, wait_ms}`. `kind` is `text`, `points`, `box`, or `points+box`. |

Prompt validation details:

- `text` is mutually exclusive with `points`, `labels`, and `box`; maximum length 300 characters.
- `points` is a list of at most 64 `[x,y]` pixel coordinates; `labels` contains one `1` (positive) or `0` (negative) per point.
- `box` is `[x0,y0,x1,y1]` and is clamped to image bounds.
- `image_id` must be the exact string returned by `/image`; unknown IDs return 404.
- Mask `box` is inclusive pixel coordinates `[x0,y0,x1,y1]`; `png_b64` is a binary PNG mask.

---

## 4. Fast-RUA VLM OpenAI-compatible API (`:18080`)

Implemented in `r2s2r/rua/vlm_server.py`. The static model id is `fast-rua-4b`.

| Method & path | Request | Response |
|---|---|---|
| `GET /health` | none | `{ok:true, model:"fast-rua-4b", mem_mb, torch_alloc_mb, torch_reserved_mb, torch_peak_mb, busy, pid, uptime_s, requests}`. |
| `GET /v1/models` | none | OpenAI-style `{object:"list", data:[{id:"fast-rua-4b", object:"model", created, owned_by:"local"}]}`. |
| `POST /v1/chat/completions` | OpenAI-style `messages`; optional `tools`, `max_tokens`/`max_new_tokens`, `temperature`, `top_p`, `stream`, `stream_options.include_usage` | Non-streaming: OpenAI-style chat completion with `choices[0].message.content` or `tool_calls`, `finish_reason`, and `usage`. Streaming: SSE `chat.completion.chunk` events ending in `[DONE]`. |

Image inputs follow the OpenAI multimodal message shape. `decode_image_url()` accepts HTTP(S) URLs and base64 data URLs; the server normalizes mixed text/image content into processor inputs. `parse_tool_calls()` extracts model-emitted tool calls into structured `tool_calls`.

Default startup uses 4-bit NF4 quantization. Use `--no-quantize` for full precision if GPU VRAM allows.

---

## 5. Web Console RUA API (`:8766`)

Implemented in `webui/server.py`. These endpoints are the browser contract; they add validation, caching, and safe process orchestration.

### 5.1 GET endpoints

| Path | Query | Purpose / response |
|---|---|---|
| `/api/rua/status` | none | Service health for `arm_sim`, `sam3`, `vlm`; cached arm state; current episode metadata. |
| `/api/rua/frame` | `cam=odin_rgb\|odin_depth\|wrist_rgb` | Proxied JPEG frame with short merging/stale-frame protection. |
| `/api/rua/stream` | same `cam` values | Proxied MJPEG stream from Arm Sim `/stream.mjpeg`. |
| `/api/rua/episode/log` | optional `run_id` | `{run_id, running, instruction, turns, summary, log_tail}`; turns are parsed from `turns.jsonl`. |
| `/api/rua/records` | none | `{records:[{run_id, meta, summary, frames, has_final_snapshot, mtime}]}` sorted newest first. |
| `/api/rua/compare` | none | Optional `odin_comparison.json`, aggregate success/turn/duration/latency by camera+depth mode, plus regenerated benchmark stats. |
| `/api/rua/stats` | none | Regenerated benchmark statistics object. |
| `/api/rua/stats/export` | `fmt=csv\|md\|json` | Downloads `rua_benchmark_stats.csv`, `.md`, or `.json`. |
| `/api/rua/videos` | none | Lists local RUA videos with name/size/mtime. |
| `/api/rua/video` | `file=<safe filename>` | Returns a whitelisted local MP4. |
| `/api/rua/record_image` | `run_id`, `file` | Safely returns a JPG/PNG image contained inside the selected record directory. |

### 5.2 POST endpoints

| Path | Key JSON fields | Purpose / response |
|---|---|---|
| `/api/rua/stack` | `action:start\|stop`; `service:all\|arm_sim\|sam3\|vlm`; optional `gui`, `headless` | Starts/stops the RUA service stack. Start launches SAM3/VLM as detached Python processes using the `RUA_PYTHON` / local-interpreter fallback chain, and Arm Sim through `docker compose -p arm62`; response includes per-service result and current status. |
| `/api/rua/config` | `camera_mode`, `depth_mode`, `pose_source` | Validates and forwards mode configuration to Arm Sim. |
| `/api/rua/arm` | `op` plus operation-specific fields | Unified manual arm operation endpoint; see operation table below. |
| `/api/rua/record` | `action:snapshot\|start\|stop` | Manual one-frame or continuous RGB-D recording. |
| `/api/rua/episode/start` | `instruction`, `task`, `camera_mode`, `depth_mode`, `pose_source`, optional `run_id`, `max_turns`, `vlm_url`, `model`, `api_key`, `reset` | Spawns `python -m r2s2r.rua.runner`; response `{ok, run_id, pid}`. |
| `/api/rua/episode/stop` | empty | Sends SIGTERM to active episode process; `{ok, stopped}`. |

`/api/rua/arm` operations:

| `op` | Extra fields | Behavior |
|---|---|---|
| `home` | none | Proxies Arm Sim `/home`. |
| `reset` | `task` | Resets the task, homes the arm, and clears stale episode selection when no episode is active. |
| `gripper` | `opening` (`open`/`close` or numeric) | Proxies `/gripper`. |
| `nudge` | `dx`, `dy`, `dz` | Reads current TCP, clamps target to `x [0.18,0.75]`, `y [-0.40,0.40]`, `z [0.04,0.65]`, then issues top-down `/goto`. |
| `measure_test` | none | Runs SAM3-vs-ground-truth localization measurement for benchmark objects and returns mean error statistics. |

---

## 6. Persistent Python Harness Agent API

Inside a Fast-RUA episode, generated Python runs in a persistent kernel with `robot`, `np`, and `math` preserved between cells. The available robot methods are:

```text
goto, arc, gripper, home, wait, find, measure, to_world, to_pixel,
look, state, image, depth, camera, task, things
```

Important semantics:

- `robot` is persistent across turns; use multi-step phases rather than one-off scripts.
- `robot.find('over_shoulder', 'red cube')` takes camera first; the bench also supports simplified forms such as `robot.measure('red cube')`.
- In `single_odin`, only `over_shoulder` is valid. In `odin_plus_wrist`, both `over_shoulder` and `wrist` are valid.
- `robot.look(..., masks=[...])` is preferred when outlining existing masks/things.
- `robot.to_world('over_shoulder', (u, v))` takes camera first, then pixel. The proxy also accepts the bench-specific default-camera form.

### Coordinate-frame rules

- Units are metres and degrees.
- Arm-base frame origin is the arm base plate.
- `+X` is forward toward the table.
- `+Y` is left; `+Z` is up.
- Tabletop is exactly `z = 0.0 m`.
- Pixels are `(x,y) = (column,row)` from the image top-left.
- Default top-down grasp orientation: `pitch=90, yaw=180, roll=0`.
- Parallel-finger open gap is about `0.08 m`.
- For 4.5 cm cubes, safe grasp TCP height is `z = 0.048 m` in this simulator. Do not descend to `z = 0.040 m`.

---

## 7. Recorded artifact schemas

Each autonomous run lives in:

```text
webui/runtime/rua_records/<run_id>/
```

### `meta.json`

Created when the recorder opens and updated with calibration/pose information:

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

One JSON object per observation or action. Common fields:

```json
{
  "step": 1,
  "ts": 1766..., 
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

One JSON object per model interaction:

```json
{
  "turn": 1,
  "ts": 1766..., 
  "latency_s": 3.21,
  "prompt_tokens": 1234,
  "completion_tokens": 120,
  "text": "model reasoning / response text",
  "code": "python code executed by the kernel",
  "stdout": "execution output",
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

### Benchmark aggregate files

At `webui/runtime/rua_records/`:

- `benchmark_stats.json` — machine-readable aggregate;
- `benchmark_stats.csv` — flat spreadsheet export;
- `benchmark_stats.md` — human-readable tables;
- `odin_comparison.json` — optional output of `benchmark_odin.py`.

The aggregate schema includes `overall` counters/rates/averages, grouped rows by `(task, camera, depth)`, grouped rows by instruction, failure-category counts, and a per-run table.

---

## 8. Safety and compatibility notes

- All services bind localhost by default; expose them only through trusted infrastructure.
- WebUI file-serving endpoints validate path traversal and file type.
- The Arm Sim adapter clamps sub-`0.048 m` positive TCP grasp heights to `0.048 m` for tabletop cube grasps.
- `dual_odin` remains a backward-compatible input alias, but canonical state is `odin_plus_wrist`.
- The simulator `/state` may expose ground-truth `object_positions`; this is for evaluation/debugging. Fast-RUA prompts direct the agent not to use ground truth as a substitute for measured perception.
