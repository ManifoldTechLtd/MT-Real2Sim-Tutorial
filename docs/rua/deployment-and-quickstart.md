English | [简体中文](deployment-and-quickstart.zh-CN.md)

# RUA Deployment, Quick Start & Troubleshooting

This guide deploys the Fast-RUA tabletop-manipulation track of **MT-Real2Sim v0.2.1** on a local Isaac Sim 6.2 workstation.

---

## 0. Fast setup for a new machine

Before following the detailed service-level instructions below, you can use the repository onboarding utilities:

```bash
./scripts/setup.sh --check
./scripts/setup.sh --build-isaac
./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets
```

- `docker/Dockerfile.isaac62` defines the verified `r2s2r-isaac:6.2.0` image used by the arm simulator.
- `tools/convert_q9000_scene.py` converts a scanned Q9000 tabletop or room export into `<name>_gaussroot.usdz`.
- The Web Console is the recommended interface. It is a visual orchestrator for the same Docker Compose and Python CLI commands documented below; use the CLI only for headless servers, scripted runs, or restarting one microservice independently.

---


## 1. Prerequisites

### Hardware and system

- Ubuntu 22.04 / 24.04 with an X11 desktop for optional GUI mode
- NVIDIA RTX GPU supported by Isaac Sim 6.2 (validated locally on RTX 5080)
- NVIDIA driver `>= 570.169` (validated on `595.112.07`)
- Docker Engine, Docker Compose v2, and `nvidia-container-toolkit`
- Enough GPU memory for Isaac Sim + SAM3 + Fast-RUA VLM at the same time

### Host Python environments

- Web Console: system `python3` with `pyyaml`
- RUA model/harness environment: set `RUA_PYTHON` to a Python interpreter that provides the packages imported by the RUA code:

```bash
export RUA_PYTHON=/path/to/rua-env/bin/python
```

This environment must include `numpy`, `opencv-python` (`cv2`), `httpx`, `fastapi`, `uvicorn`, `torch`, `transformers`, `bitsandbytes`, `Pillow`, and `pyyaml`. If `RUA_PYTHON` is unset, the Web Console uses its compatible local fallback and otherwise `sys.executable`.

### Upstream Fast-RUA harness

`r2s2r/rua/adapter.py`, `runner.py`, `session.py`, and `proxy.py` resolve the upstream harness in this order:

1. `RUA_HARNESS_SRC` when set;
2. a sibling checkout at `../Fast-RUA/harness/src` relative to this repository.

Example:

```bash
export RUA_HARNESS_SRC=/path/to/Fast-RUA/harness/src
```

The directory must contain the `rua_harness` package; the upstream Fast-RUA installation is used without modification.

### Model and asset paths

| Asset | Expected local path / mount | Used by |
|---|---|---|
| Fast-RUA VLM checkpoint | `models/Fast-RUA-4B-SFT` | default `vlm_server.py --checkpoint` |
| SAM3 checkpoint | `models/sam3/sam3` | default `sam3_hf_server.py --checkpoint` |
| Franka/Odin assets | `models/isaac_franka_62` mounted as `/assets` | `docker/compose.arm62.yml` |
| Scanned tabletop | `rua_table_gaussroot.usdz` inside `$DATASET_DIR`, mounted as `/dataset/rua_table_gaussroot.usdz` | `real_table` scene |
| Isaac Sim image | `r2s2r-isaac:6.2.0` | `docker/compose.arm62.yml` |

> **Downloading VLM vs. SAM3 weights**:
> - **Fast-RUA VLM (`Haodong082399/Fast-RUA-4B-SFT`)**: open access on HuggingFace — downloads directly with no token.
> - **SAM3 (`facebook/sam3`)**: **gated model** controlled by Meta. Before downloading, request free access at <https://huggingface.co/facebook/sam3>, create a Read token at <https://huggingface.co/settings/tokens>, and pass it in the Setup Wizard (`HF_TOKEN`, memory-only) or run `HF_TOKEN=hf_xxx huggingface-cli download facebook/sam3 --local-dir models/sam3/sam3`. If access is still pending, the Setup Wizard skips SAM3 without blocking ONS2 or VLM setup.

`compose.arm62.yml` uses host networking and mounts:

```text
../r2s2r                  -> /workspace/r2s2r:ro
../lidar_configs          -> /workspace/lidar_configs:ro
$DATASET_DIR              -> /dataset:ro
$FRANKA_ASSETS_DIR       -> /assets:ro
```

Set asset locations explicitly for a portable checkout:

```bash
export DATASET_DIR=/path/to/dataset
export FRANKA_ASSETS_DIR=/path/to/models/isaac_franka_62
```

---

## 2. One-click WebUI workflow (recommended)

### Start the console

```bash
cd /path/to/MT-Real2Sim
python3 webui/server.py --port 8766
```

Open:

```text
http://127.0.0.1:8766/#rua
```

### Run the stack

1. Click **Start RUA Stack**. The console starts:
   - SAM3 on `:18300` as `${RUA_PYTHON:-python3} r2s2r/rua/sam3_hf_server.py --port 18300`
   - Fast-RUA VLM on `:18080` as `${RUA_PYTHON:-python3} r2s2r/rua/vlm_server.py --port 18080`
   - Arm Sim on `:18400` through `docker compose -p arm62 -f docker/compose.arm62.yml up -d`
2. Wait for all three service badges to become healthy. Model loading and Isaac startup can take minutes on a cold cache.
3. Choose camera mode:
   - `single_odin` — external Odin1 only;
   - `odin_plus_wrist` — external + wrist Odin1.
4. Choose depth mode:
   - `mesh_depth` — dense mesh depth;
   - `lidar_depth` — LiDAR depth mode.
5. Choose or reset a task: `pick_place`, `color_sort`, `drawer_sort`, or `real_table`.
6. Enter an instruction and click **Run RUA Task**.
7. Inspect:
   - three live channels: external RGB, external depth, wrist RGB;
   - turn-by-turn reasoning/code/stdout trace;
   - history, comparison, benchmark export, and HD recording panels.

Use **Stop RUA** to stop the compose stack and terminate the SAM3/VLM processes.

---

## 3. Manual CLI startup

Run commands from the repository root unless noted otherwise.

### 3.1 Arm Sim (`:18400`)

Headless:

```bash
export DATASET_DIR=/path/to/dataset
docker compose -p arm62 -f docker/compose.arm62.yml up -d
docker compose -p arm62 -f docker/compose.arm62.yml logs -f
```

The compose default is already `RUN_ARGS=--headless`. For GUI mode on the workstation:

```bash
xhost +local:docker
RUN_ARGS= DISPLAY=:1 docker compose -p arm62 -f docker/compose.arm62.yml up -d --force-recreate
```

Stop:

```bash
docker compose -p arm62 -f docker/compose.arm62.yml down
```

Health check:

```bash
curl -s http://127.0.0.1:18400/health
```

### 3.2 SAM3 (`:18300`)

```bash
${RUA_PYTHON:-python3} r2s2r/rua/sam3_hf_server.py \
  --host 127.0.0.1 --port 18300 \
  --checkpoint models/sam3/sam3 \
  --cache-images 64
```

Health check:

```bash
curl -s http://127.0.0.1:18300/health
```

### 3.3 Fast-RUA VLM (`:18080`)

```bash
${RUA_PYTHON:-python3} r2s2r/rua/vlm_server.py \
  --host 127.0.0.1 --port 18080 \
  --checkpoint models/Fast-RUA-4B-SFT
```

Use `--no-quantize` for full precision if desired. Health/model checks:

```bash
curl -s http://127.0.0.1:18080/health
curl -s http://127.0.0.1:18080/v1/models
```

### 3.4 Run one autonomous episode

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

Useful options:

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

`--reset` resets the simulator before the episode. Without `--reset`, the current simulator state is reused, which is useful for controlled multi-step experiments.

---

## 4. Task scenarios

| Task | Scene contents | Example instruction | Notes |
|---|---|---|---|
| `pick_place` | red/blue/green cubes + black tray | `Put the red cube into the black tray` | Basic measurement, grasp, transport, release. |
| `color_sort` | red/blue cubes + red/blue bins | `Sort the red and blue cubes into matching bins` | Multi-object sequential manipulation. |
| `drawer_sort` | cubes + cabinet/drawer | `Open the drawer and put the red cube inside` | Harder articulated interaction; current benchmark snapshot is 0/4 successful and is a regression target. |
| `real_table` | scanned tabletop `rua_table_gaussroot.usdz`, red box, blue/green cubes | `Put the blue cube into the red box` | Photorealistic scanned scene; supports container, stacking, and compound tasks. |

For a custom Q9000 scanned tabletop, convert it with `tools/convert_q9000_scene.py --mode tabletop` and set `task: real_table` plus `scene_usdz: /dataset/<name>_gaussroot.usdz` in `r2s2r/configs/franka_rua_62.yaml`; `scene_position` is optional alignment. The converter prints this snippet and does not overwrite the config.

---

## 5. Clean tabletop pick-and-place walkthrough

This is the shortest end-to-end validation of the open-source tabletop pipeline:

1. Start the full stack and select `real_table` + `odin_plus_wrist` + `mesh_depth`.
2. Reset the task so the scanned tabletop, red box, and cubes return to their initial poses.
3. Run a standard container placement instruction:
   ```bash
   ${RUA_PYTHON:-python3} -m r2s2r.rua.runner \
  --task real_table \
  --instruction "Put the blue cube into the red box" \
  --camera-mode odin_plus_wrist --depth-mode mesh_depth --reset
   ```
4. In the Web Console, watch the external RGB, external depth, wrist RGB, and the turn-by-turn reasoning/code/stdout trace.
5. After completion, inspect `turns.jsonl`, `states.jsonl`, `summary.json`, and `final_snapshot.jpg` in the episode directory.
6. Repeat the same instruction in `single_odin` mode to compare external-only behavior with dual-Odin behavior. Keep the same task seed/reset procedure for a fair comparison.
7. For a harder multi-step check, use an instruction such as `Put the blue cube into the red box and then put the green cube above the red cube` and increase `--max-turns` if needed.

Expected behavior: the agent measures the relevant cube/container, approaches from above, verifies holding before transfer, releases inside the target container or on the requested support, and inspects the final scene before finishing.

---

## 6. Single vs dual Odin1 comparison

Run the quantitative benchmark after all three services are healthy:

```bash
${RUA_PYTHON:-python3} -m r2s2r.rua.benchmark_odin \
  --output webui/runtime/rua_records/odin_comparison.json
```

What it does:

- Part A compares `single_odin+mesh_depth`, `single_odin+lidar_depth`, and `odin_plus_wrist+mesh_depth` in unoccluded home and occluded hover poses, measuring red/blue/green cubes and the black tray against simulator ground truth.
- Part B optionally runs full Fast-RUA episodes for the same modes.
- `--part-a-only` skips full episodes; `--skip-part-a` skips localization.

Current local Part A snapshot:

| Mode / pose | Mean center error | Mean absolute Z error | Found |
|---|---:|---:|---:|
| `single_odin+mesh_depth`, unoccluded home | 1.32 cm | 1.05 cm | 4/4 |
| `single_odin+mesh_depth`, occluded hover | 1.27 cm | 1.03 cm | 4/4 |
| `single_odin+lidar_depth`, unoccluded home | 1.13 cm | 0.92 cm | 4/4 |
| `single_odin+lidar_depth`, occluded hover | 1.10 cm | 0.86 cm | 4/4 |
| `odin_plus_wrist+mesh_depth`, unoccluded home | 1.31 cm | 1.05 cm | 4/4 |
| `odin_plus_wrist+mesh_depth`, occluded hover | 1.64 cm | 1.45 cm | 4/4 |

Raw static localization is centimeter-level in all modes. Dual Odin1 primarily improves close inspection, occlusion resolution, and grasp/release verification rather than static mean error.

---

## 7. Outputs and where to look

| Artifact | Location |
|---|---|
| Episode directory | `webui/runtime/rua_records/<run_id>/` |
| Runner stdout/stderr | `webui/runtime/rua_records/<run_id>/runner.log` when started from WebUI |
| RGB/depth frames | `webui/runtime/rua_records/<run_id>/frames/` |
| Final frame | `webui/runtime/rua_records/<run_id>/final_snapshot.jpg` |
| Model turns | `webui/runtime/rua_records/<run_id>/turns.jsonl` |
| State/action stream | `webui/runtime/rua_records/<run_id>/states.jsonl` |
| Run summary | `webui/runtime/rua_records/<run_id>/summary.json` |
| Aggregate benchmark | `webui/runtime/rua_records/benchmark_stats.json/csv/md` |
| SAM3 service log from WebUI | `/tmp/rua_sam3_hf_server.log` |
| VLM service log from WebUI | `/tmp/rua_vlm_server.log` |
| Arm Sim log in container | `/tmp/arm_sim.log` and compose logs |

---

## 8. Troubleshooting

### Arm Sim never becomes healthy

- Check `docker compose -p arm62 -f docker/compose.arm62.yml logs --tail=200 isaac-rua-arm62`.
- Verify the image exists: `docker image inspect r2s2r-isaac:6.2.0`.
- Verify `models/isaac_franka_62` contains Franka/Odin assets.
- Verify `$DATASET_DIR/rua_table_gaussroot.usdz` exists before using `real_table`.
- Cold Isaac shader/cache startup can take minutes; do not repeatedly recreate the container while it is compiling.

### SAM3 or VLM does not start

- Read `/tmp/rua_sam3_hf_server.log` or `/tmp/rua_vlm_server.log` when launched from WebUI.
- Confirm `${RUA_PYTHON:-python3}` exists and can import `torch`, `transformers`, `fastapi`, `uvicorn`.
- Confirm checkpoint paths exist and are complete.
- If CUDA OOM occurs, keep VLM quantization enabled, close unrelated GPU processes, or restart services after Isaac has finished cache compilation.

### `/api/rua/status` shows degraded or starting

A transient `starting` or `degraded` state during model/Isaac startup is normal. If it persists, probe the service directly with `curl` and inspect its log.

### The wrist camera is unavailable

- Check that the mode is `odin_plus_wrist`, not `single_odin`.
- `single_odin` does not support wrist-camera calls.
- If the container was started with `ARM_SKIP_WRIST=1`, recreate it without that override.

### Depth looks sparse or invalid

- `mesh_depth` is dense mesh depth; `lidar_depth` emulates LiDAR depth characteristics.
- In `real_table`, invalid mesh-depth pixels are repaired from valid LiDAR returns where possible.
- Ensure pose tracking is calibrated; use the WebUI recalibration/reset flow or `POST /recalibrate_pose`.

### Grasp misses or hits the table

- Use the validated cube grasp plane `z=0.048 m`, not `z=0.040 m`.
- Approach vertically above the object first (`z≈0.16 m`), then descend straight.
- Close the gripper in its own call and verify `holding` before lateral transfer.

### Measurements or detections are inconsistent

- Verify the correct camera mode is active; `single_odin` does not support wrist-camera calls.
- Re-run `measure_test` after the simulator and pose pipeline have settled.
- If objects were moved manually outside an episode, reset the task before benchmarking.

### Episode stops at turn or step limit

- Increase `--max-turns` or `--step-limit` for complex multi-step instructions.
- Inspect `turns.jsonl` for repeated failed measurements or API refusals.
- Current aggregate failure categories are visible in `benchmark_stats.md`; `turn_or_step_limit` is the largest category in the 2026-12-19 snapshot.

### Port conflicts

Check listeners:

```bash
ss -ltnp | grep -E ':(18400|18300|18080|8766)\b'
```

Stop the WebUI-managed stack with **Stop RUA**, or manually stop compose and terminate stray `sam3_hf_server.py` / `vlm_server.py` processes.
