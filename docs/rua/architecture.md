English | [简体中文](architecture.zh-CN.md)

# RUA Architecture & Code Map

> Scope: the open-source Fast-RUA tabletop track in this repository — Real2Sim scanned scenes, Isaac Sim 6.2 Franka, single or dual Odin1 RGB-D sensing, SAM3, a local Fast-RUA VLM, the original persistent Python Harness, `OdinRecorder`, and the bilingual Web Console.

![RUA system architecture](../../asset/display/rua_architecture_en.jpeg)

**Figure 1. Real2Sim + Fast-RUA tabletop architecture.** A scanned tabletop and robot assets are instantiated in Isaac Sim 6.2; Arm Sim exposes RGB-D, pose, state, and control on `:18400`; SAM3 `:18300`, the VLM `:18080`, and the persistent Python Harness form the algorithm layer; the Web Console `:8766` orchestrates services, visualizes live episodes, and stores recorded artifacts.

![Original Fast-RUA inference loop](../../asset/display/rua_inference_en.jpeg)

**Figure 2. Original Fast-RUA closed-loop inference.** The task prompt, camera observations, Python API contract, and previous tool feedback are sent to a local non-thinking VLM. The model emits concise Python tool calls; the persistent Harness executes them through `find/measure/goto/arc/gripper/look` and returns observations, state, stdout, or errors for round `t+1`.

![Fast-RUA post-training pipeline](../../asset/display/rua_training_en.jpeg)

**Figure 3. Fast-RUA training pipeline.** Upstream Fast-RUA combines concise-reasoning SFT with online GRPO reinforcement learning in simulation. This repository supplies a reproducible Real2Sim execution and recording environment whose artifacts can be inspected, exported, and used for downstream data-engineering work.

---

## 1. System overview

The tabletop track connects four layers:

1. **Real-world/scanned assets** — synthetic tabletop tasks or Q9000 + MindCloudX AI reconstructions converted into Isaac Sim USDZ scenes.
2. **Isaac Sim 6.2 runtime** — Franka manipulation, tabletop physics, external Odin1, optional wrist Odin1, dense mesh depth or the `lidar_depth` mode.
3. **Fast-RUA algorithm layer** — SAM3 segmentation, local OpenAI-compatible VLM inference, persistent Python tool execution, and success evaluation.
4. **Operator and data layer** — the Web Console, live MJPEG channels, manual controls, benchmark statistics, `OdinRecorder`, MP4/WebM capture, and episode replay.

Two communication buses connect the layers:

- **Sim ↔ algorithm HTTP bus**: observations, depth, camera pose, robot state, motion commands, gripper commands, and reset/config calls.
- **Algorithm ↔ Web REST/artifact bus**: process orchestration, episode start/stop, turn logs, live frames, benchmark data, videos, and recorded files.

## 2. Runtime execution flow

1. `webui/server.py` starts Arm Sim, SAM3, and the VLM, or the user starts them manually.
2. `runner.py` prepares the simulator task, camera mode, depth mode, and pose source.
3. `Real2SimSession` opens a persistent Fast-RUA Python worker and injects the task card plus first camera observations.
4. The VLM returns concise reasoning and Python code.
5. `Real2SimHost.dispatch()` validates camera names, adapts bench-specific convenience forms, and invokes the upstream Harness operations.
6. `SimBackend` translates motion and gripper operations into HTTP calls on Arm Sim.
7. `DepthScene` uses SAM3 masks, depth, camera intrinsics, and camera pose to implement `find`, `measure`, `to_world`, and `to_pixel`.
8. `OdinRecorder` writes observations, states, actions, model turns, calibration, final frames, and summary metadata.
9. `stats.py` rebuilds aggregate benchmark tables after each completed run.

## 3. Code map

| Path | Responsibility |
|---|---|
| `r2s2r/rua/arm_sim.py` | Isaac Sim 6.2 Franka tabletop service on `:18400`; owns scene reset, RGB-D capture, pose tracking, motion, gripper, success predicates, and MJPEG streams. |
| `r2s2r/rua/sam3_hf_server.py` | Local SAM3 segmentation service on `:18300`; exposes OpenAI-style segmentation helpers consumed by `DepthScene`. |
| `r2s2r/rua/vlm_server.py` | Local OpenAI-compatible Fast-RUA VLM service on `:18080`; uses non-thinking chat-template generation for concise tool-use responses. |
| `r2s2r/rua/adapter.py` | Real2Sim adaptation layer. `SimBackend` maps Harness actions to Arm Sim HTTP; `Real2SimHost` wires camera validation, `DepthScene`, recorder observation logging, and upstream `ArmHost` behavior. |
| `r2s2r/rua/proxy.py` | Robot API compatibility layer exposed to generated Python. Adds flexible `look(..., masks=...)`, default-camera `to_world` handling, and `Grip.ok` compatibility. |
| `r2s2r/rua/session.py` | Fast-RUA `Session` implementation. Builds the task card, manages initial images, evaluates geometric success predicates, and records per-turn model output. |
| `r2s2r/rua/runner.py` | CLI episode entry point. Prepares simulation state, creates `OdinRecorder`, constructs settings, runs the episode, writes final artifacts, and refreshes benchmark statistics. |
| `r2s2r/rua/recorder.py` | `OdinRecorder` and RGB-D/state encoding/decoding helpers for frame-level episode capture. |
| `r2s2r/rua/stats.py` | Benchmark aggregation from recorded episode directories into JSON/CSV/Markdown reports. |
| `r2s2r/rua/benchmark_odin.py` | Quantitative camera/depth/pose comparison utilities for single-Odin and dual-Odin configurations. |
| `r2s2r/rua/prompts/single_odin.md` | System prompt for external-Odin-only operation. |
| `r2s2r/rua/prompts/odin_plus_wrist.md` | System prompt for external plus wrist Odin1 operation. |
| `r2s2r/configs/franka_rua_62.yaml` | Arm Sim scene, asset, camera, depth, pose, and control configuration. |
| `docker/compose.arm62.yml` | Arm Sim container orchestration. |
| `webui/server.py` | Local operator console and REST/artifact API on `:8766`. |
| `webui/static/index.html` | Single-file bilingual Web Console frontend. |

## 4. Sensing, depth, and pose contract

### Camera modes

| Mode | Active cameras | Intended use |
|---|---|---|
| `single_odin` | `over_shoulder` | Minimal external-RGB-D baseline and controlled comparison. |
| `odin_plus_wrist` | `over_shoulder`, `wrist` | Overview search plus close-range inspection, occlusion resolution, and final grasp/release checks. |

`dual_odin` remains a backward-compatible input alias in some interfaces; canonical state is `odin_plus_wrist`.

### Depth modes

| Mode | Meaning | Tradeoff |
|---|---|---|
| `mesh_depth` | Dense depth ray-cast against the collision/mesh scene. | Best geometric continuity for measuring small tabletop objects. |
| `lidar_depth` | Sparse depth behavior in the LiDAR depth mode. | Closer to sensor-like degradation; useful for robustness comparison. |

In `real_table`, invalid mesh-depth pixels may be repaired from valid LiDAR returns where possible.

### Pose sources

| Source | Meaning |
|---|---|
| `odin_pose` | Camera pose comes from the simulated Odin1 pose chain and is exposed as OpenCV-convention `T_base_cam_cv`. |
| `arm_fk` | Wrist-camera pose falls back to Franka forward kinematics where appropriate. Can be used as a comparison baseline. |

RGB-D frames, intrinsics `K`, camera pose, robot state, and timestamps are decoded together so geometric projections use one consistent observation bundle.

## 5. Persistent Python Harness contract

Generated Python runs in a persistent worker with `robot`, `np`, and `math` preserved across turns. The standard action/perception surface is:

```text
goto, arc, gripper, home, wait, find, measure, to_world, to_pixel,
look, state, image, depth, camera, task, things
```

Key semantics:

- `goto` moves the grasp point between the parallel finger pads in arm-base coordinates.
- `arc` rotates around an axis for articulated interaction.
- `gripper` opens/closes the parallel fingers and exposes holding feedback.
- `find` asks SAM3 for semantic masks in a selected camera.
- `measure` combines masks, depth, intrinsics, and pose into object center, dimensions, top height, and grasp orientation estimates.
- `look` refreshes visual observations and can outline selected masks or measured things.
- `to_world` and `to_pixel` convert between camera pixels and arm-base 3D coordinates.

## 6. Recording and evaluation artifacts

Each episode directory contains a consistent artifact set:

| Artifact | Purpose |
|---|---|
| `meta.json` | Run ID, task, instruction, camera/depth/pose modes, model, and start metadata. |
| `frames/` | Synchronized RGB images and depth arrays for external and wrist cameras. |
| `states.jsonl` | Robot state and action records indexed by simulator step. |
| `turns.jsonl` | Model text, generated Python, stdout, errors, token/latency data, and per-turn status. |
| `harness/` | Upstream Fast-RUA worker/session artifacts. |
| `final_snapshot.jpg` | Final external-camera visual state. |
| `summary.json` | Success flag, end reason, turn/step counts, duration, errors, and artifact pointers. |

`webui/runtime/rua_records/benchmark_stats.*` aggregates completed episodes by task, camera mode, depth mode, instruction, failure class, turns, steps, latency, and duration.

## 7. Web Console operator model

The Web Console is the primary operator interface. It provides:

- one-click start/stop for Arm Sim, SAM3, and VLM;
- camera/depth/pose/task controls and scene reset;
- three live channels: external RGB, external Odin1 depth map, and wrist RGB;
- manual home/gripper/jog/measurement controls;
- one-frame and continuous RGB-D recording;
- autonomous episode start/stop and live turn-by-turn reasoning/code display;
- historical episode table, final-frame preview, benchmark export, and comparison panels;
- HD Isaac MP4 capture and browser WebM capture.

The console invokes the same container and Python entry points documented in the deployment guide. CLI commands remain useful for headless servers and single-service debugging.

## 8. Coordinate and control constraints

- Units are metres and degrees.
- The arm-base frame origin is the arm base plate.
- `+X` points toward the front tabletop, `+Y` left, and `+Z` upward.
- The tabletop is exactly `z = 0.0 m`.
- Pixels use `(x, y) = (column, row)` from the image top-left.
- Default top-down grasp orientation is `pitch=90, yaw=180, roll=0`.
- The parallel-finger open gap is approximately `0.08 m`.
- For 4.5 cm cubes, the validated grasp TCP height in this simulator is `z = 0.048 m`; do not descend to `z = 0.040 m`.
- Lift before lateral transfer, close/open the gripper in separate calls, and inspect or measure again when success is uncertain.

## 9. Design boundaries

- Arm Sim owns physically executed state; generated Python never writes simulator state directly.
- SAM3 and the VLM are separate localhost services so they can be restarted or replaced independently.
- The upstream Fast-RUA harness remains the source of standard tool semantics; this repository adds Real2Sim transport, camera validation, recording, and operator tooling around it.
- Recorded runtime artifacts under `webui/runtime/` are local experiment outputs and are not source code.
- External models and simulator dependencies are not vendored into this repository and remain governed by their upstream licenses.

## 10. Related documents

- [RUA deployment, quick start & troubleshooting](deployment-and-quickstart.md)
- [RUA data interfaces & port contracts](api-and-interfaces.md)
- [Q9000 scanning & one-click conversion](../guides/q9000-scanning-guide.md)
