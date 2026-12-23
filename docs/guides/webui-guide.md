English | [简体中文](webui-guide.zh-CN.md)

# Web Console Visual Guide

This beginner-friendly guide explains every visible panel in the MT-Real2Sim Web Console. Use it as the visual companion to the deployment and interface references.

---

## 1. Launching & Top Bar Overview

Start the console from the repository root:

```bash
python3 webui/server.py --port 8766
```

Open:

```text
http://127.0.0.1:8766
```

The top bar contains:

| Element | What it means | How to use it |
|---|---|---|
| Product title | `Simulation Robot Console` / localized console title | Confirms that the correct local server is open. |
| Version badge | Current MT-Real2Sim console version, such as `v0.2.1` | Useful when comparing screenshots or reporting issues. |
| Launch summary | Active scene, robot, and mode when available | Quickly confirms which simulation configuration is running. |
| Clock | Local console time | Helps correlate UI actions with event-log entries. |
| Language button | `EN` / `ZH` | Switches the console between English and Chinese. The translation table can also be extended with your own language. |
| Workspace tabs | `Navigation Sim (ONS2)` and `RUA Arm (Odin1)` | Switch between mobile navigation and tabletop manipulation without opening a second server. |

The two workspace tabs are independent views over the same local console server:

- **Tab 1 — Navigation Sim (`ONS2`)**: scanned-scene mobile robot simulation, waypoint missions, recording, batch scene conversion, logs, and diagnostics.
- **Tab 2 — RUA Arm (`Odin1`)**: Franka tabletop manipulation, dual-Odin1 perception, autonomous Fast-RUA episodes, recording, and benchmark inspection.

---

## 2. Workspace 1 — Navigation Sim (`ONS2`)

![Navigation Sim workspace](../../asset/display/webui_ons2_en.png)

### 2.1 Zone-by-zone panel reference

| # | Panel | Content | Main operations |
|---|---|---|---|
| 1 | **GPU Status** | GPU model, utilization, VRAM use, temperature, power draw, clocks, and throttle flags | Use it to distinguish a slow first-time NuRec/shader load from a real GPU-memory or thermal problem. |
| 2 | **Sim Status** | Simulator frame counter, sensor heartbeat (`pc`, `img`, `imu`), ROS bridge status, current launch config, and the red freeze banner when frames stop advancing | Confirm that the simulator and ROS bridge are alive before starting navigation or recording. |
| 3 | **Launch Control** | Scene selector, robot selector, mode selector, spawn `(X, Y, Yaw)`, `Use Last Waypoint`, `Clear`, and launch-state notes | Choose the scene/robot/mode, optionally choose a custom spawn, then use `Launch`, `Stop`, `Restart`, or `Teleport to Spawn`. |
| 4 | **Recording** | ROS 2 bag status and viewport-video status; bag/video names and save directories | Record `.mcap` ROS 2 bags or `.mp4` Isaac viewport videos. Use clean output folders such as `./recordings/bags` and `./recordings/videos`. |
| 5 | **Waypoint Missions (Interactive Map)** | Occupancy map, robot arrow, waypoint arrows, waypoint table, pick-mode controls, and mission-state pill | Load or refresh the map, enable `+ Pick mode`, left-click and drag a heading to add waypoints, drag arrows to adjust them, then run or control a mission. |
| 6 | **Batch Scene Conversion (Q9000 → Sim)** | Root scan folder, discovered dataset rows, editable scene names, and conversion controls | Point to a `map-pack` folder, click `Scan`, verify names/files, then click `Start Batch Conversion`. |
| 7 | **Task Progress** | Active and completed conversion or background-task entries | Use it to monitor long-running conversion jobs without reading terminal logs. |
| 8 | **Event Log & Freeze Diagnostics** | Timestamped launch/stop/recording/freeze events and diagnostic evidence paths | Use it as the audit trail when reporting or diagnosing an issue. |
| 9 | **Logs** | Selectable simulator, ROS 2 bridge, or ONS2 log target | Choose a log source and click `Refresh` when deeper debugging is needed. |

### 2.2 Launch Control details

1. **Scene** — choose a built-in or converted scene, such as the RM arena or a Q9000-derived scene.
2. **Robot** — choose `Go2`, `RoboMaster`, `kinematic_car`, or `Spot`.
3. **Mode**:
   - `teleop`: manual keyboard / `/cmd_vel` operation. ONS2 autonomy is not launched, but sensor topics remain available.
   - `ons2`: starts the navigation stack and map server for waypoint missions.
4. **Spawn `(X, Y, Yaw)`** — leave empty for the scene default, or copy the last map pick using `Use Last Waypoint`.
5. **Buttons**:
   - `Launch`: stop the old stack, start simulation, wait for sensors, start the bridge, and optionally start ONS2;
   - `Stop`: stop the running simulation stack;
   - `Restart`: relaunch with the currently selected configuration;
   - `Teleport to Spawn`: move the robot back to the configured spawn in a running simulation.

The first launch can take **3–5 minutes** because NuRec assets and shaders are warming up. Later launches are usually faster.

### 2.3 Waypoint mission workflow

1. In `ons2` mode, click **Load/Refresh Map**.
2. Keep **+ Pick mode** enabled.
3. Left-click the map and drag in the desired direction. The yellow arrow is the waypoint; the cyan arrow is the robot.
4. Adjust the dwell time if needed.
5. Repeat for additional waypoints; use the table to inspect or delete entries.
6. Use:
   - `Start Continuous Mission` for all waypoints in order;
   - `Run Last Point Only` for a single target;
   - `Pause`, `Resume`, `Cancel`, `Return Home`, or `Reset` for mission control.

### 2.4 First-time 3-step workflow

1. **Teleop smoke test** — choose the RM arena, `Go2`, and `teleop`; click `Launch`; confirm frame and sensor counters advance, then drive with the documented keyboard controls or send `/cmd_vel`.
2. **Record a short demo** — in the Recording card, choose clean output directories and record a short `.mcap` or `.mp4` clip.
3. **Run one autonomous waypoint** — restart in `ons2` mode, load the map, add one waypoint, and click `Run Last Point Only`.

---

## 3. Workspace 2 — RUA Arm (`Odin1`)

![RUA Arm workspace](../../asset/display/webui_rua_en.png)

### 3.1 Zone-by-zone panel reference

| # | Panel | Content | Main operations |
|---|---|---|---|
| 1 | **RUA Stack Orchestration & Mode Bar** | Arm Sim `:18400`, SAM3 `:18300`, VLM `:18080`, GPU status, start/stop controls, Isaac GUI control, camera mode, depth mode, pose source, scene/task selector, and reset control | Start or stop the manipulation services, compare single- and dual-Odin1 modes, choose Odin1 depth/pose behavior, and reset the tabletop scene. |
| 2 | **3-Channel Live Video Wall** | `Odin1 Primary RGB`, `Odin1 Depth`, and `Wrist Odin1 RGB`, each with a live FPS/status badge | Visually inspect the scene before manual or autonomous operation; compare external and wrist viewpoints. |
| 3 | **Live Turns Strip** | Compact turn-by-turn status while an episode is running | Follow progress without opening the full turn trace. |
| 4 | **Manual Arm Control & Single-Odin Data Capture** | TCP/joint/gripper state, `Home`, gripper open/close, XYZ jog buttons, measurement check, snapshot, and continuous RGB-D recording controls | Use manual control for safe inspection, calibration checks, and dataset capture. |
| 5 | **Autonomous Episode Runner & Live Turn Trace** | Natural-language instruction input, quick presets, `max_turns`, VLM endpoint/model, run/stop controls, and detailed reasoning/code/stdout trace | Run Fast-RUA episodes and inspect exactly what the model planned and executed. |
| 6 | **HD Video Recording (Isaac MP4 & Browser WebM)** | Isaac window crop mode, FPS selector, background MP4 recorder, recent MP4 list, and browser screen-recording controls | Capture clean simulator videos or operator-facing Web Console videos. |
| 7 | **Quantitative Comparison** | Success/failure statistics, failure causes, camera/depth comparison, and export controls | Compare single-Odin and dual-Odin configurations and export CSV/Markdown benchmark reports. |
| 8 | **Episode Records** | Run IDs, mode, success, turns/steps, duration, frames, and log/final-frame actions | Reopen previous turn logs, inspect final frames, and compare repeated experiments. |

### 3.2 Starting and configuring the stack

Click **Start RUA Stack** to launch three services:

| Service | Port | Role |
|---|---:|---|
| Arm Sim | `:18400` | Isaac Sim 6.2 Franka tabletop physics, RGB-D sensing, motion, reset, and state. |
| SAM3 | `:18300` | Segmentation masks used by the Fast-RUA geometric perception pipeline. |
| VLM | `:18080` | Local OpenAI-compatible Fast-RUA vision-language model endpoint. |

Wait until all three badges become healthy. The first startup can take several minutes while model weights and Isaac Sim assets load.

The mode bar provides:

- **Single Odin1 (external only)** for the minimal-camera baseline;
- **Dual Odin1 (external + wrist Odin1)** for close inspection and occlusion handling;
- **Odin Depth** mode display;
- **Odin1 Pose driven** pose source display;
- scene/task reset controls when a clean tabletop state is needed.

### 3.3 Manual arm and data-capture workflow

1. Click `Home` to move to a safe home posture.
2. Open or close the gripper only when the scene is clear.
3. Use small `X/Y/Z` jog steps for careful local motion.
4. Run **Measure Accuracy (SAM3 vs GT)** to validate camera/depth/pose alignment.
5. Use **Snapshot** for one synchronized RGB-D/state sample or **Start Continuous Recording** for a dataset sequence.

Manual operations are intended for controlled debugging. Keep the workspace clear and reset the scene when object positions become inconsistent.

### 3.4 Autonomous episode workflow

1. Confirm the three service badges are healthy.
2. Choose single or dual Odin1 mode.
3. Reset the desired scene/task if needed.
4. Enter a natural-language instruction such as:
   ```text
   Put the red cube into the red box
   ```
5. Click **Run RUA Task**.
6. Watch:
   - the compact live-turn strip;
   - the detailed turn trace;
   - generated Python tool calls;
   - stdout/error feedback;
   - the external and wrist camera views.
7. Use **Stop** if the episode must be interrupted.

Only the preset buttons reset the tabletop automatically. Editing the instruction and pressing **Run RUA Task** continues from the current scene state; this behavior is designed for multi-stage experiments that continue from the current state.

### 3.5 Recording and evaluation workflow

- Use the Isaac MP4 controls for clean background capture of the simulator window.
- Use browser WebM recording when you need the operator-facing Web Console itself.
- Open run history to inspect final frames and turn logs.
- Export benchmark tables as CSV or Markdown for reports.

Recorded autonomous episodes are stored under the local runtime records directory with metadata, frames, state logs, turn logs, and summary files.

### 3.6 First-time 3-step workflow

1. **Start the stack** — open the RUA workspace, click **Start RUA Stack**, and wait for Arm Sim, SAM3, and VLM to become healthy.
2. **Run one simple instruction** — choose dual Odin1, reset the scene, enter `Put the red cube into the red box`, and click **Run RUA Task**.
3. **Inspect the evidence** — review the turn trace, final frame, episode record, and any MP4/WebM recording before trying longer multi-step tasks.

---

## 4. Quick FAQ for First-Time Users

### Should I use the Web Console or the CLI?

Use the **Web Console** first. It is the primary interface and invokes the same Docker Compose and Python commands documented in the deployment guide. Use the CLI when you are on a headless SSH server, scripting batch experiments, or restarting one service independently.

### Why does the launch take 3–5 minutes?

The launch may need to load NuRec/3DGS assets, compile or warm shaders, initialize Isaac Sim, and load model weights. During startup, monitor the Sim Status panel and service badges and avoid triggering launch repeatedly.

### Where are outputs saved?

- Navigation bag/video output uses the directories shown in the Recording card.
- Batch conversion writes converted scenes, maps, configs, intermediates, and logs into the documented dataset/config locations.
- RUA autonomous episodes are written under the local runtime records directory.
- Isaac MP4 and browser WebM outputs use their respective configured or browser-selected destinations.

### How do I diagnose a frozen simulation?

1. Whether the simulator frame counter still increases;
2. whether `pc`, `img`, and `imu` heartbeats are alive;
3. GPU memory/utilization in the GPU card;
4. the red freeze banner and Event Log diagnostics;
5. service badges in the RUA workspace.

### Can I extend the UI language?

Yes. The console uses a local translation table in `webui/static/index.html`. Copy the English or Chinese key structure and add another language using the same keys.
