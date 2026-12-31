#!/usr/bin/env python3
"""MT-Real2Sim 一站式仿真管理网页（零三方依赖，Python 标准库实现）。

用法:
    python3 webui/server.py [--port 8766] [--host 127.0.0.1]

提供:
  - 状态体检（GPU / 仿真帧率 / 传感器 / 桥接 / ONS2），冻结自动取证（SIGUSR1 + 日志包）
  - 场景选择 + 机器人 + 模式（遥控 / ONS2 导航）一键启动 / 停止 / 重启
  - 3DGS + mesh + pcd 一键转换为 Isaac USDZ + 栅格导航地图，转换后可一键加载
  - bag 与窗口视频一键录制 / 停止，文件导出与下载
  - 全事件留痕（webui/runtime/events.jsonl + 冻结证据包）

仅监听本机回环地址；命令均通过 docker CLI 与仓库内既有脚本执行。
"""
import argparse
import base64
import copy
import http.client
import csv
import struct
import zlib
import faulthandler
import io
import json
import math
import os
import re
import shlex
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.parse
import urllib.request
import zipfile

import numpy as np
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

WEBUI_DIR = Path(__file__).resolve().parent
REPO = WEBUI_DIR.parent
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
RUNTIME = WEBUI_DIR / "runtime"
RUNTIME.mkdir(exist_ok=True)
EVENTS_FILE = RUNTIME / "events.jsonl"
LAST_FILE = RUNTIME / "last_launch.json"
RECORDS_FILE = RUNTIME / "recordings.json"
TASKS_FILE = RUNTIME / "tasks.json"
_DEFAULT_DATASET_DIR = REPO.parent / "base_inspection" / "MT-Real2Sim-Tutorial" / "dataset"
DATASET_DIR = Path(os.environ["DATASET_DIR"]) if os.environ.get("DATASET_DIR") else (
    _DEFAULT_DATASET_DIR if _DEFAULT_DATASET_DIR.exists() else REPO / "dataset"
)
_DEFAULT_COMPOSE_RUN62 = Path.home() / "isaac62_prep" / "docker" / "compose.run62.yml"
COMPOSE_RUN62 = os.environ.get("COMPOSE_RUN62") or (
    str(_DEFAULT_COMPOSE_RUN62) if _DEFAULT_COMPOSE_RUN62.exists() else str(REPO / "docker" / "compose.isaac62.yml")
)
COMPOSE_ROS2 = REPO / "docker" / "docker-compose.yml"
SIM_CONTAINER = "isaac_nav_isaac62"
ROS2_CONTAINER = "isaac_nav_ros2"
def _detect_ons2_root():
    env_root = os.environ.get("ONS2_ROOT")
    if env_root and env_root.strip():
        return env_root
    candidates = [REPO.parent / "Odin-Nav-Stack2", REPO.parent / "base_inspection", REPO.parent / "nav_sim_wt"]
    for cand in candidates:
        if (cand / "ros2_ws" / "install" / "setup.bash").is_file():
            return str(cand)
    for cand in candidates:
        if (cand / "ros2_ws" / "src").is_dir():
            return str(cand)
    return str(REPO.parent / "Odin-Nav-Stack2")


ONS2_ROOT = _detect_ons2_root()
APP_VERSION = (REPO / "VERSION").read_text().strip() if (REPO / "VERSION").exists() else "0.2.1"
ALLOWED_FILE_ROOTS = [REPO, DATASET_DIR, Path.home(), Path.home() / "视频", Path.home() / "下载"]
NAME_RE = re.compile(r"^[a-z0-9_]{2,40}$")

STATE = {
    "sim_state": "stopped",      # stopped | starting | normal | frozen | error
    "diag_frame": -1,
    "diag_text": "",
    "sensors": {},
    "conn": "NONE",
    "last_change": 0.0,
    "frozen_since": None,
    "launch": {},
}
STATE_LOCK = threading.Lock()
TASKS = {}
TASKS_LOCK = threading.Lock()
MONITOR_STOP = threading.Event()
MONITOR_TS = 0.0
MONITOR_GEN = 0
LAST_CAPTURE_TS = 0.0


def log_event(kind, message, extra=None):
    rec = {"ts": time.strftime("%Y-%m-%d %H:%M:%S"), "kind": kind, "msg": message}
    if extra:
        rec.update(extra)
    with STATE_LOCK:
        with EVENTS_FILE.open("a") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
    print(f"[event] {kind}: {message}", flush=True)


def run_cmd(args, timeout=20, env=None, check=False):
    full_env = dict(os.environ)
    if env:
        full_env.update(env)
    p = subprocess.run(args, capture_output=True, text=True, timeout=timeout, env=full_env)
    if check and p.returncode != 0:
        raise RuntimeError(f"{' '.join(map(str, args))} failed: {p.stderr.strip()[:400]}")
    return p.returncode, p.stdout, p.stderr


def read_records(path, default):
    if path.exists():
        try:
            return json.loads(path.read_text())
        except Exception:
            pass
    return default


def write_records(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2))
    tmp.replace(path)


def save_last_launch(cfg):
    write_records(LAST_FILE, cfg)


def get_last_launch():
    return read_records(LAST_FILE, {})


# ------------------------------------------------------------------ scenes / files

def list_scenes():
    scenes = []
    cfg_dir = REPO / "r2s2r" / "configs"
    for cfg in sorted(cfg_dir.glob("*_62.yaml")):
        name = cfg.stem
        usdz = None
        scene_pos = [0, 0, 0]
        try:
            import yaml
            data = yaml.safe_load(cfg.read_text())
            usdz = (data.get("scene", {}).get("environment", {}) or {}).get("usdz_path")
            scene_pos = (data.get("scene", {}).get("environment", {}) or {}).get("position", scene_pos)
        except Exception:
            pass
        base = name.replace("go2_", "").replace("robomaster_", "").replace("_62", "")
        map_yaml = REPO / "integrations" / "ons2" / "maps" / f"{base}_sim.yaml"
        wp_yaml = REPO / "integrations" / "ons2" / "waypoints" / f"{base}_sim.yaml"
        lut = REPO / "integrations" / "ons2" / "color_luts" / f"{base}_sim.npz"
        scenes.append({
            "name": name,
            "base": base,
            "config": str(cfg),
            "container_config": f"/workspace/r2s2r/configs/{cfg.name}",
            "usdz": usdz,
            "map_yaml": str(map_yaml) if map_yaml.exists() else None,
            "waypoints_yaml": str(wp_yaml) if wp_yaml.exists() else None,
            "lut": str(lut) if lut.exists() else None,
            "source": "generated" if (DATASET_DIR / f"{base}_gaussroot.usdz").exists() else "builtin",
        })
    return scenes


def safe_path(raw, must_exist=True):
    p = Path(os.path.expanduser(str(raw))).resolve()
    if not any(str(p).startswith(str(root)) for root in ALLOWED_FILE_ROOTS):
        raise ValueError(f"路径不在允许目录内: {p}")
    if must_exist and not p.exists():
        raise ValueError(f"文件不存在: {p}")
    return p


def list_dir(raw_dir, exts):
    import urllib.parse as _up

    if not raw_dir:
        roots = [
            {"label": "下载 / inspectionMap", "path": str(Path.home() / "下载" / "inspectionMap")},
            {"label": "bags (~/下载/inspectionMap/bags)", "path": str(Path.home() / "下载" / "inspectionMap" / "bags")},
            {"label": "视频 (~/视频)", "path": str(Path.home() / "视频")},
            {"label": "下载 / 地图包", "path": str(Path.home() / "下载" / "inspectionMap" / "地图包")},
            {"label": "数据集 (dataset)", "path": str(DATASET_DIR)},
            {"label": "仓库 (r2s2r)", "path": str(REPO)},
        ]
        return {"roots": roots}
    d = safe_path(_up.unquote(raw_dir))
    if not d.is_dir():
        raise ValueError("不是目录")
    exts = {("." + e.lstrip(".")).lower() for e in exts}
    out = {"dir": str(d), "parent": str(d.parent), "dirs": [], "files": []}
    for child in sorted(d.iterdir(), key=lambda c: (not c.is_dir(), c.name.lower())):
        if child.is_dir():
            out["dirs"].append(child.name)
        elif child.suffix.lower() in exts:
            out["files"].append({"name": child.name, "size_mb": round(child.stat().st_size / 1e6, 1)})
    return out


# ------------------------------------------------------------------ tasks

def start_task(kind, payload, worker):
    with TASKS_LOCK:
        tid = f"{kind}_{int(time.time() * 1000)}"
        task = {"id": tid, "kind": kind, "state": "running", "log": [],
                "done": False, "ok": None, "result": None,
                "started": time.strftime("%H:%M:%S")}
        TASKS[tid] = task
    thread = threading.Thread(target=worker, args=(task, payload), daemon=True)
    thread.start()
    log_event("task", f"{kind} 开始: {payload.get('scene', payload.get('name', ''))}")
    return tid


def task_log(task, text):
    with TASKS_LOCK:
        task["log"].append(f"{time.strftime('%H:%M:%S')} {text}")
        if len(task["log"]) > 400:
            task["log"] = task["log"][-400:]
    print(f"[task {task['id']}] {text}", flush=True)


def task_finish(task, ok, result=None):
    with TASKS_LOCK:
        task["done"] = True
        task["ok"] = ok
        task["result"] = result
        task["state"] = "done" if ok else "failed"
    log_event("task", f"{task['id']} {'完成' if ok else '失败'}", {"result": result})


# ------------------------------------------------------------------ GPU / sim status

def gpu_status():
    try:
        rc, out, _ = run_cmd([
            "nvidia-smi",
            "--query-gpu=name,driver_version,pstate,temperature.gpu,power.draw,"
            "clocks.current.graphics,utilization.gpu,memory.used,memory.total,"
            "clocks_event_reasons.active",
            "--format=csv,noheader,nounits"], timeout=5)
        row = next(csv.reader(io.StringIO(out)))
        fields = ["name", "driver", "pstate", "temp_c", "power_w", "clock_mhz",
                  "util_pct", "mem_used_mb", "mem_total_mb", "throttle"]
        data = dict(zip(fields, row))
        return {
            "name": data["name"],
            "driver": data["driver"],
            "pstate": data["pstate"],
            "temp_c": float(data["temp_c"]),
            "power_w": float(data["power_w"]),
            "clock_mhz": float(data["clock_mhz"]),
            "util_pct": float(data["util_pct"]),
            "mem_used_mb": float(data["mem_used_mb"]),
            "mem_total_mb": float(data["mem_total_mb"]),
            "throttle": data["throttle"],
        }
    except Exception as exc:
        return {"error": str(exc)}


DIAG_RE = re.compile(r"\[diag\] frame=(\d+) conn=(\w+) kb=\w+(?: pc=(\d+))?(?: img=(\d+))?(?: imu=(\d+))?")


def read_sim_diag():
    try:
        # 只取最后一条 [diag]（冻结后 SIGUSR1 堆栈会刷屏，不能只看 tail 窗口的末尾）
        rc, out, _ = run_cmd(["bash", "-lc",
                              f"docker logs --tail 6000 {SIM_CONTAINER} 2>&1 | grep '\\[diag\\]' | tail -1"],
                             timeout=10)
        frames = [m for m in DIAG_RE.finditer(out)]
        if not frames:
            return None
        m = frames[-1]
        return {
            "frame": int(m.group(1)),
            "conn": m.group(2),
            "pc": int(m.group(3) or 0),
            "img": int(m.group(4) or 0),
            "imu": int(m.group(5) or 0),
        }
    except Exception:
        return None


def container_running(name):
    rc, out, _ = run_cmd(["docker", "inspect", "-f", "{{.State.Running}}", name], timeout=5)
    return out.strip() == "true"


def capture_freeze_evidence(frame, diag):
    ts = time.strftime("%Y%m%d_%H%M%S")
    outdir = RUNTIME / "evidence" / ts
    outdir.mkdir(parents=True, exist_ok=True)
    summary = [
        "# Isaac Sim 主循环冻结证据包",
        "",
        f"- 时间: {time.strftime('%Y-%m-%d %H:%M:%S')}",
        f"- 场景/机器人: {STATE['launch']}",
        f"- 冻结帧计数: {frame}（持续 ≥30s 不增长）",
        f"- 传感器最近读数: {diag}",
        "",
        "## 判别依据（指向引擎内部冻结，而非桥接/导航代码）",
        "1. [diag] 帧计数停止增长 = run_sim 主循环不再执行 world.step。",
        "2. TCP 桥接 IO 线程仍可 accept 新连接（客户端日志 connected 正常），但没有任何数据可发，",
        "   因为 send_clock/send_pose 等在渲染循环内调用 —— 循环冻结导致无下行数据。",
        "3. 桥接 “no data for 5s; reconnecting” 是表症；冻结期间没有业务侧异常被抛出。",
        "",
        "## 文件",
        "- sim_diag.log: 容器日志尾部",
        "- gpu.txt: nvidia-smi -q 快照",
        "- python_stacks.txt: SIGUSR1 触发的 faulthandler 全线程堆栈（若可获取）",
        "- kitlogs/: Kit 内部日志（omni.kit.app.log 等，供 NVIDIA 分析）",
        "- bridge.log: ROS2 桥接日志尾部",
    ]
    (outdir / "README.md").write_text("\n".join(summary))
    run_cmd(["docker", "logs", "--tail", "600", SIM_CONTAINER], timeout=15)
    rc, out, _ = run_cmd(["docker", "logs", "--tail", "600", SIM_CONTAINER], timeout=15)
    (outdir / "sim_diag.log").write_text(out)
    rc, out, _ = run_cmd(["nvidia-smi", "-q"], timeout=8)
    (outdir / "gpu.txt").write_text(out)
    run_cmd(["docker", "exec", SIM_CONTAINER, "bash", "-lc",
             "pkill -USR1 -f 'run_sim.py' || true"], timeout=6)
    time.sleep(1.0)
    rc, out, _ = run_cmd(["docker", "logs", "--tail", "120", SIM_CONTAINER], timeout=10)
    (outdir / "python_stacks.txt").write_text(out)
    run_cmd(["docker", "cp", f"{SIM_CONTAINER}:/root/.nvidia-omniverse/logs",
             str(outdir / "kitlogs")], timeout=20)
    run_cmd(["docker", "cp", f"{SIM_CONTAINER}:/isaac-sim/.nvidia-omniverse/logs",
             str(outdir / "kitlogs_docker")], timeout=20)
    rc, out, _ = run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc",
                          "tail -120 /tmp/bridge.log"], timeout=10)
    (outdir / "bridge.log").write_text(out)
    log_event("freeze", f"仿真主循环冻结（frame={frame}），已取证", {"evidence_dir": str(outdir)})
    return outdir


def monitor_loop(gen=0):
    global MONITOR_TS, LAST_CAPTURE_TS
    last_frame = -1
    last_change = time.time()
    while not MONITOR_STOP.is_set():
        if gen != MONITOR_GEN:
            return
        try:
            MONITOR_TS = time.time()
            running = container_running(SIM_CONTAINER)
            with STATE_LOCK:
                if not running and STATE["sim_state"] != "starting":
                    STATE["sim_state"] = "stopped"
                    STATE["sensors"] = {}
                    STATE["conn"] = "NONE"
            diag = read_sim_diag() if running else None
            now = time.time()
            with STATE_LOCK:
                if running:
                    if diag:
                        if diag["frame"] != last_frame:
                            last_frame = diag["frame"]
                            last_change = now
                            global LAST_CAPTURE_TS
                            LAST_CAPTURE_TS = 0.0  # 恢复运行后重置，冻结仅取证一次/回合
                        STATE["diag_frame"] = diag["frame"]
                        STATE["sensors"] = diag
                        STATE["conn"] = diag["conn"]
                        STATE["last_change"] = last_change
                        if STATE["sim_state"] not in ("starting", "frozen"):
                            STATE["sim_state"] = "normal"
                    else:
                        if last_frame < 0:
                            # 启动阶段尚无首帧：宽限，不判冻结
                            last_change = now
                            if STATE["sim_state"] != "frozen":
                                STATE["sim_state"] = "starting"
                        STATE["last_change"] = last_change
                    # 仅在拿到过基线帧之后才允许判冻结（避免启动期误发 SIGUSR1）
                    if last_frame >= 0 and now - last_change > 30 and STATE["sim_state"] != "starting":
                        STATE["sim_state"] = "frozen"
                        STATE["frozen_since"] = STATE["frozen_since"] or now
                        if now - LAST_CAPTURE_TS > 300:
                            LAST_CAPTURE_TS = now
                            threading.Thread(
                                target=capture_freeze_evidence,
                                args=(last_frame, diag or STATE["sensors"]), daemon=True).start()
                elif diag:
                    STATE["sensors"] = diag
                    STATE["conn"] = diag["conn"]
            time.sleep(3)
        except Exception as exc:
            print(f"[monitor] {exc}", flush=True)
            time.sleep(5)


def ensure_monitor():
    global MONITOR_GEN
    MONITOR_GEN += 1
    threading.Thread(target=monitor_loop, args=(MONITOR_GEN,), daemon=True).start()


# ------------------------------------------------------------------ launch / stop

def launch_worker(task, payload):
    scene_name = payload["scene"]
    robot = payload["robot"]
    mode = payload["mode"]
    scenes = {s["name"]: s for s in list_scenes()}
    scene = scenes.get(scene_name)
    if scene is None:
        task_finish(task, False, "场景不存在")
        return
    with STATE_LOCK:
        STATE["sim_state"] = "starting"
        STATE["launch"] = {"scene": scene_name, "robot": robot, "mode": mode,
                           "ts": time.strftime("%Y-%m-%d %H:%M:%S")}
    spawn = {}
    for key, envkey in (("spawn_x", "SIM_SPAWN_X"), ("spawn_y", "SIM_SPAWN_Y"), ("spawn_yaw_deg", "SIM_SPAWN_YAW_DEG")):
        val = payload.get(key)
        if val is not None and val != "":
            try:
                spawn[key] = float(val)
            except (TypeError, ValueError):
                pass
    save_last_launch({"scene": scene_name, "robot": robot, "mode": mode, **spawn})
    log_event("launch", f"启动 {scene_name} / {robot} / {mode}" + (f" spawn={spawn}" if spawn else ""))
    try:
        task_log(task, "停止旧栈（ONS2/桥接 + 仿真）")
        run_cmd(["docker", "stop", ROS2_CONTAINER], timeout=30)
        run_cmd(["docker", "compose", "-f", COMPOSE_RUN62, "-p", "isaac62", "down"], timeout=60)
        task_log(task, "放行 X11 访问并启动仿真")
        run_cmd(["xhost", "+local:docker"], timeout=5)
        env = {
            "SIM_CONFIG62": scene["container_config"],
            "ROBOT_TYPE": robot,
            "DATASET_DIR": str(DATASET_DIR),
        }
        for key, envkey in (("spawn_x", "SIM_SPAWN_X"), ("spawn_y", "SIM_SPAWN_Y"), ("spawn_yaw_deg", "SIM_SPAWN_YAW_DEG")):
            if key in spawn:
                env[envkey] = str(spawn[key])
        rc, out, err = run_cmd(
            ["docker", "compose", "-f", COMPOSE_RUN62, "-p", "isaac62", "up", "-d"],
            timeout=90, env=env)
        task_log(task, f"compose up: {out.strip()} {err.strip()}")
        deadline = time.time() + 600
        ready = False
        while time.time() < deadline and not MONITOR_STOP.is_set():
            diag = read_sim_diag()
            if diag and diag["pc"] > 0 and diag["img"] > 0:
                ready = True
                break
            time.sleep(6)
        if not ready:
            task_finish(task, False, "等待传感器超时（10 分钟）。检查 sim 日志")
            return
        task_log(task, "传感器就绪（点云/图像/IMU 在线）")
        with STATE_LOCK:
            STATE["sim_state"] = "normal"

        task_log(task, "启动 ROS2 桥接容器")
        rc_insp, mount_src, _ = run_cmd(
            ["docker", "inspect", ROS2_CONTAINER, "--format",
             "{{range .Mounts}}{{if eq .Destination \"/ons2\"}}{{.Source}}{{end}}{{end}}"], timeout=10)
        if rc_insp == 0 and mount_src.strip() and mount_src.strip() != ONS2_ROOT:
            task_log(task, f"ONS2 挂载源过期（{mount_src.strip()} ≠ {ONS2_ROOT}），重建 ROS2 容器")
            run_cmd(["docker", "rm", "-f", ROS2_CONTAINER], timeout=20)
        else:
            run_cmd(["docker", "start", ROS2_CONTAINER], timeout=30)
            time.sleep(2)
        if not container_running(ROS2_CONTAINER):
            run_cmd(["docker", "compose", "-p", "isaac62ros2", "-f", str(COMPOSE_ROS2),
                     "up", "-d", "ros2"], timeout=60,
                    env={"ONS2_ROOT": ONS2_ROOT, "DATASET_DIR": str(DATASET_DIR)})
        if not ons2_install_present():
            task_log(task, "❌ " + ONS2_INSTALL_ERR)
            task_finish(task, False, ONS2_INSTALL_ERR)
            return
        lut = scene.get("lut")
        # 容器内只有 /integrations 挂载点，必须传容器路径而非宿主机路径
        lut_container = f"/integrations/ons2/color_luts/{os.path.basename(lut)}" if lut else None
        lut_arg = f" color_lut_path:={lut_container} lut_gamma:=0.5" if lut_container else ""
        bridge_cmd = (
            "export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 && "
            "export FASTRTPS_DEFAULT_PROFILES_FILE=/ons2/ros2_ws/src/sim_bridge_ros2/config/fastdds_large_msg.xml && "
            "source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && "
            "ros2 launch sim_bridge_ros2 bridge.launch.py "
            "bridge_config:=/ons2/ros2_ws/src/sim_bridge_ros2/config/go2_sim.yaml"
            f"{lut_arg} >/tmp/bridge.log 2>&1")
        run_cmd(["docker", "exec", "-d", ROS2_CONTAINER, "bash", "-lc", bridge_cmd], timeout=10)
        task_log(task, "ROS2 桥接已启动" + (f"（LUT: {os.path.basename(lut)}）" if lut else ""))
        # 常驻状态发布器（odom/任务状态 → /tmp/ros_state.json，网页快速可靠读取）
        run_cmd(["docker", "cp", str(WEBUI_DIR / "ros_state_pub.py"),
                 f"{ROS2_CONTAINER}:/tmp/ros_state_pub.py"], timeout=10)
        run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc",
                 "pkill -f 'ros_state_pu[b].py' || true"], timeout=10)
        run_cmd(["docker", "exec", "-d", ROS2_CONTAINER, "bash", "-lc",
                 "source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && "
                 "python3 /tmp/ros_state_pub.py >/tmp/ros_state_pub.log 2>&1"], timeout=10)
        task_log(task, "状态发布器已启动")
        # foxglove_bridge 独立于 ONS2 导航栈：按 8765 监听端口检测，避免命中 defunct 僵尸进程
        run_cmd(["docker", "exec", "-d", ROS2_CONTAINER, "bash", "-lc",
                 "python3 -c \"import socket; s=socket.socket(); s.settimeout(0.3); "
                 "exit(0 if s.connect_ex(('127.0.0.1',8765))==0 else 1)\" >/dev/null 2>&1 || ("
                 "source /opt/ros/jazzy/setup.bash && "
                 "ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765 "
                 "-p send_buffer_limit:=200000000 >/tmp/foxglove.log 2>&1)"], timeout=10)

        if mode == "ons2":
            map_yaml = scene.get("map_yaml")
            if not map_yaml:
                task_log(task, "⚠ 场景无栅格地图，跳过 ONS2 启动（遥控/桥接仍可用）")
                task_finish(task, True, "仿真+桥接已运行；该场景暂无导航地图")
                return
            map_container = f"/integrations/ons2/maps/{os.path.basename(map_yaml)}"
            # 清理残留 ONS2 节点, 防止多套 neupan_node 在 /cmd_vel 上互殴
            run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc",
                     "tmux kill-session -t ons2_sim 2>/dev/null || true; "
                     "pkill -f '[n]eupan_action_node|[m]ission_manager_node|[m]ap_planner_node|"
                     "[s]liding_map_node|[s]can_temporal_filter|[p]ointcloud_to_laserscan|"
                     "[a]tomic_move_node' 2>/dev/null || true"], timeout=10)
            ons2_cmd = ("export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 && "
                        "export FASTRTPS_DEFAULT_PROFILES_FILE=/ons2/ros2_ws/src/sim_bridge_ros2/config/fastdds_large_msg.xml && "
                        f"bash /ons2/scripts/ons2_sim_ros2.sh --map {map_container} "
                        ">/tmp/ons2_sim.log 2>&1")
            run_cmd(["docker", "exec", "-d", ROS2_CONTAINER, "bash", "-lc", ons2_cmd], timeout=10)
            task_log(task, "ONS2 导航栈启动中（map_server/planner/console）")
            time.sleep(15)
            # 地图服务启动竞态自愈：/map 未出图时重启 map_server 并激活
            rc, map_out, _ = run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc",
                                      "source /opt/ros/jazzy/setup.bash && "
                                      "timeout 6 ros2 topic echo /map --once"], timeout=12)
            if "header:" not in map_out:
                task_log(task, "⚠ /map 未出图，重启 map_server（启动竞态）")
                run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc",
                         "pkill -f 'nav2_map_server/map_server' || true"], timeout=10)
                run_cmd(["docker", "exec", "-d", ROS2_CONTAINER, "bash", "-lc",
                         "export FASTRTPS_DEFAULT_PROFILES_FILE=/ons2/ros2_ws/src/sim_bridge_ros2/config/fastdds_large_msg.xml && "
                         "source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && "
                         f"ros2 run nav2_map_server map_server --ros-args -p yaml_filename:={map_container} "
                         "-p topic_name:=map -p frame_id:=map -p use_sim_time:=true "
                         ">/tmp/map_server_recovery.log 2>&1"], timeout=10)
                time.sleep(3)
                run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc",
                         "source /opt/ros/jazzy/setup.bash && "
                         "ros2 lifecycle set /map_server configure && "
                         "ros2 lifecycle set /map_server activate"], timeout=25)
                task_log(task, "map_server 已重启并激活")
        task_finish(task, True, {"scene": scene_name, "robot": robot, "mode": mode})
    except Exception as exc:
        with STATE_LOCK:
            STATE["sim_state"] = "error"
        task_finish(task, False, str(exc))


def stop_stack():
    run_cmd(["docker", "stop", ROS2_CONTAINER], timeout=30)
    rc, out, err = run_cmd(["docker", "compose", "-f", COMPOSE_RUN62, "-p", "isaac62", "down"],
                           timeout=60)
    with STATE_LOCK:
        STATE["sim_state"] = "stopped"
    log_event("stop", "停止仿真与 ROS2 栈")
    return out + err


def teleport_worker(task, payload):
    try:
        pose = payload.get("pose")
        if pose:
            x, y, yaw = float(pose["x"]), float(pose["y"]), float(pose.get("yaw", 0.0))
            msg = ("{header: {frame_id: map}, pose: {position: {x: %.4f, y: %.4f, z: 0.94}, "
                   "orientation: {z: %.6f, w: %.6f}}" % (x, y, __import__('math').sin(yaw / 2),
                                                          __import__('math').cos(yaw / 2)))
            topic = "/sim_set_pose"
            body = f"geometry_msgs/msg/PoseStamped '{msg}'"
        else:
            topic = "/sim_reset"
            body = "std_msgs/msg/Empty '{}'"
        if pose:
            args = f"pose {x} {y} {yaw}"
        else:
            args = "home"
        run_cmd(["docker", "cp", str(WEBUI_DIR / "teleport_pub.py"),
                 f"{ROS2_CONTAINER}:/tmp/teleport_pub.py"], timeout=10)
        cmd = ("source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && "
               f"timeout 20 python3 /tmp/teleport_pub.py {args}")
        actual = None
        for attempt in range(3):
            rc, out, err = run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc", cmd],
                                   timeout=30)
            task_log(task, f"teleport attempt {attempt + 1} rc={rc}")
            if rc != 0:
                continue
            time.sleep(1.0)
            actual = get_odom()
            if not pose:
                if actual:
                    break
                continue
            if actual and abs(actual["x"] - pose["x"]) < 1.0 and abs(actual["y"] - pose["y"]) < 1.0:
                break
        log_event("teleport", f"传送机器人: {pose or 'home'} -> {actual}")
        ok = bool(actual) and (not pose or (abs(actual["x"] - pose["x"]) < 1.5
                                           and abs(actual["y"] - pose["y"]) < 1.5))
        task_finish(task, ok, {"requested": pose or "home", "actual": actual})
    except Exception as exc:
        task_finish(task, False, str(exc))


# ------------------------------------------------------------------ recording

def _pid_alive(pid):
    try:
        with open(f"/proc/{int(pid)}/stat") as f:
            return f.read().rsplit(")", 1)[-1].split()[0] != "Z"
    except Exception:
        return False


def live_recordings():
    """读取录制状态并校验 pid 真实存活且非僵尸, 僵死/退出立即清理写回。"""
    recs = read_records(RECORDS_FILE, {})
    dirty = False
    for kind in ("bag", "video"):
        entry = recs.get(kind) or {}
        if entry.get("pid") and not _pid_alive(entry["pid"]):
            recs[kind] = {}
            dirty = True
    if dirty:
        write_records(RECORDS_FILE, recs)
    return recs


RECORD_LOCK = threading.Lock()


def record_bag(action, payload):
    with RECORD_LOCK:
        return _record_bag_locked(action, payload)


def _record_bag_locked(action, payload):
    recs = live_recordings()
    bag = recs.get("bag", {})
    if action == "start":
        if bag.get("pid"):
            return False, "bag 已在录制中"
        name = payload.get("name") or time.strftime("bag_%Y%m%d_%H%M%S")
        if not NAME_RE.match(name):
            return False, "名称仅限小写字母/数字/下划线"
        outdir = payload.get("out") or str(Path.home() / "下载" / "inspectionMap" / "bags")
        try:
            outdir = str(safe_path(outdir, must_exist=False))
        except ValueError as e:
            return False, str(e)
        Path(outdir).mkdir(parents=True, exist_ok=True)
        args = ["bash", str(REPO / "tools" / "record_sim_bag.sh"),
                "--name", name, "--out", outdir]
        proc = subprocess.Popen(args, cwd=REPO, start_new_session=True,
                                stdout=open(RUNTIME / "bag_stdout.log", "a"),
                                stderr=subprocess.STDOUT)
        recs["bag"] = {"pid": proc.pid, "name": name, "out": outdir,
                       "started": time.strftime("%Y-%m-%d %H:%M:%S")}
        write_records(RECORDS_FILE, recs)
        log_event("record", f"开始录制 bag: {name} → {outdir}")
        return True, {"pid": proc.pid, "name": name, "out": outdir}
    pid = bag.get("pid")
    if not pid:
        return False, "当前没有正在录制的 bag"
    # docker exec（无 TTY）不会转发 SIGINT；只给录制器本体（bin/ros2 bag record）
    # 发 SIGINT，让它写完 metadata.yaml 后自然退出，record_sim_bag.sh 随后自动导出。
    run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc",
             "pkill -INT -f '[b]in/ros2 bag record' || true"], timeout=15)
    deadline = time.time() + 60
    alive = False
    while time.time() < deadline:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            alive = False
            break
        alive = True
        time.sleep(1.0)
    if alive:
        try:
            os.kill(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass
        time.sleep(2)
    recs["bag"] = {}
    write_records(RECORDS_FILE, recs)
    log_event("record", f"停止录制 bag: {bag.get('name')}（文件在 {bag.get('out')}）")
    return True, {"stopped": bag.get("name"), "out": bag.get("out")}


VIDEO_DIR = Path.home() / "视频"


def video_file_info(path):
    path = Path(path)
    info = {"path": str(path), "exists": path.exists()}
    if not path.exists():
        return info
    info["size_bytes"] = path.stat().st_size
    info["size_mb"] = round(path.stat().st_size / (1024 * 1024), 2)
    try:
        rc, out, _ = run_cmd([
            "ffprobe", "-v", "error", "-show_entries", "format=duration",
            "-of", "default=noprint_wrappers=1:nokey=1", str(path)
        ], timeout=8)
        if rc == 0 and out.strip():
            info["duration_s"] = round(float(out.strip().splitlines()[0]), 3)
    except Exception:
        pass
    return info


def rua_videos_list(limit=30):
    VIDEO_DIR.mkdir(parents=True, exist_ok=True)
    rows = []
    for path in sorted(VIDEO_DIR.glob("*.mp4"), key=lambda x: x.stat().st_mtime, reverse=True)[:limit]:
        st = path.stat()
        rows.append({"name": path.name, "path": str(path), "size_mb": round(st.st_size / (1024 * 1024), 2),
                     "mtime": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(st.st_mtime))})
    return {"ok": True, "videos": rows, "dir": str(VIDEO_DIR)}


def rua_export_crash_log():
    lines = []
    lines.append("=" * 72)
    lines.append("Isaac RUA Crash / Diagnostic Log Export")
    lines.append("exported_at: " + time.strftime("%Y-%m-%d %H:%M:%S %z"))
    try:
        import socket
        lines.append("host: " + socket.gethostname())
    except Exception:
        pass
    lines.append("=" * 72)

    def run(cmd, timeout=15):
        try:
            r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)
            return (r.stdout or "") + (("\n[stderr]\n" + r.stderr) if r.stderr else "")
        except Exception as e:
            return f"[error running `{cmd}`]: {e}"

    lines.append("\n## docker inspect isaac_rua_arm62")
    out = run("docker inspect isaac_rua_arm62 --format 'Status={{.State.Status}} ExitCode={{.State.ExitCode}} OOMKilled={{.State.OOMKilled}} Error={{.State.Error}} StartedAt={{.State.StartedAt}} FinishedAt={{.State.FinishedAt}}'")
    lines.append(out.strip() or "(no output)")

    lines.append("\n## nvidia-smi snapshot")
    lines.append(run("nvidia-smi").rstrip() or "(no output)")
    lines.append("\n## nvidia-smi per-process VRAM")
    lines.append(run("nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv").rstrip() or "(no output)")

    lines.append("\n## docker logs isaac_rua_arm62 (last 400 lines)")
    lines.append(run("docker logs --tail 400 isaac_rua_arm62 2>&1", timeout=25).rstrip() or "(no output)")

    def tail_file(path, n):
        pth = Path(path)
        if not pth.exists():
            return f"(missing: {path})"
        try:
            data = pth.read_text(errors="replace").splitlines()
            return "\n".join(data[-n:]) or "(empty)"
        except Exception as e:
            return f"[error reading {path}]: {e}"

    lines.append("\n## /tmp/rua_logs/arm_sim.log (last 400 lines)")
    lines.append(tail_file("/tmp/rua_logs/arm_sim.log", 400))
    for f in ("/tmp/rua_sam3_hf_server.log", "/tmp/rua_vlm_server.log", "/tmp/rua_webui_8766.log"):
        lines.append(f"\n## {f} (last 120 lines)")
        lines.append(tail_file(f, 120))
    lines.append("\n" + "=" * 72 + "\nend of export\n")
    return "\n".join(lines)


def rua_video_file(filename):
    VIDEO_DIR.mkdir(parents=True, exist_ok=True)
    name = str(filename or "")
    if not name or name != os.path.basename(name) or ".." in name or not name.lower().endswith(".mp4"):
        raise ValueError("invalid video filename")
    root = VIDEO_DIR.resolve()
    path = (root / name).resolve()
    if path.parent != root:
        raise ValueError("invalid video path")
    if not path.is_file():
        raise FileNotFoundError(name)
    return path.read_bytes()


def record_video(action, payload):
    with RECORD_LOCK:
        return _record_video_locked(action, payload)


def _record_video_locked(action, payload):
    recs = live_recordings()
    vid = recs.get("video", {})
    if action == "start":
        if vid.get("pid"):
            return False, "视频已在录制中"
        name = payload.get("name") or time.strftime("rua_isaac_%Y%m%d_%H%M%S")
        if not NAME_RE.match(name):
            return False, "名称仅限小写字母/数字/下划线"
        outdir = payload.get("out") or str(VIDEO_DIR)
        try:
            outdir = str(safe_path(outdir, must_exist=False))
        except ValueError as e:
            return False, str(e)
        Path(outdir).mkdir(parents=True, exist_ok=True)
        try:
            fps = min(30.0, max(10.0, float(payload.get("fps", 24))))
        except Exception:
            fps = 24.0
        try:
            crf = min(35, max(0, int(payload.get("crf", 14))))
        except Exception:
            crf = 14
        crop = str(payload.get("crop") or "full").lower()
        if crop not in ("full", "viewport"):
            return False, "crop must be full or viewport"
        outfile = os.path.join(outdir, name + ".mp4")
        args = ["python3", str(REPO / "tools" / "record_window.py"),
                "--out", outfile, "--fps", str(fps), "--crf", str(crf),
                "--preset", str(payload.get("preset") or "fast"), "--crop", crop]
        env = dict(os.environ)
        env["DISPLAY"] = os.environ.get("DISPLAY", ":1")
        env["XAUTHORITY"] = os.environ.get("XAUTHORITY", "/run/user/1000/gdm/Xauthority")
        proc = subprocess.Popen(args, cwd=REPO, start_new_session=True, env=env,
                                stdout=open(RUNTIME / "video_stdout.log", "a"),
                                stderr=subprocess.STDOUT)
        recs["video"] = {"pid": proc.pid, "name": name, "out": outfile,
                         "started": time.strftime("%Y-%m-%d %H:%M:%S"), "started_ts": time.time(),
                         "fps": fps, "crf": crf, "crop": crop}
        write_records(RECORDS_FILE, recs)
        log_event("record", f"开始高清录制视频: {outfile} ({fps:g}fps crf{crf} {crop})")
        return True, {"pid": proc.pid, "out": outfile, "fps": fps, "crf": crf, "crop": crop}
    pid = vid.get("pid")
    if not pid:
        return False, "当前没有正在录制的视频"
    try:
        os.kill(pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    deadline = time.time() + 8
    while time.time() < deadline and _pid_alive(pid):
        time.sleep(0.25)
    if _pid_alive(pid):
        try:
            os.killpg(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass
        time.sleep(0.5)
    info = video_file_info(vid.get("out", ""))
    elapsed = round(time.time() - float(vid.get("started_ts") or time.time()), 3)
    result = {"stopped": vid.get("out"), "elapsed_s": elapsed,
              "fps": vid.get("fps"), "crf": vid.get("crf"), "crop": vid.get("crop")}
    result.update(info)
    recs["video"] = {}
    write_records(RECORDS_FILE, recs)
    log_event("record", f"停止录制视频: {vid.get('out')}")
    return True, result


# ------------------------------------------------------------------ conversion

SCENE_NAME_HINTS = {
    "5号楼 5f": "bldg5_5f", "5号楼 8-9f": "bldg5_8_9f",
    "大众车": "car", "凉亭": "pavilion",
}


def suggest_scene_name(title, index=1):
    t = title.strip().lower()
    if t in SCENE_NAME_HINTS:
        return SCENE_NAME_HINTS[t]
    slug = re.sub(r"[^a-z0-9]+", "_", t).strip("_")
    if 2 <= len(slug) <= 40:
        return slug
    return f"scene_{index}"


def scan_convert_sets(raw_root):
    """扫描根目录，识别 (3dgs ply, mesh ply, pcd) 数据组。支持扁平前缀命名与子目录两种布局。"""
    root = safe_path(raw_root)
    if not root.is_dir():
        raise ValueError("不是目录")
    children = list(root.iterdir())
    plies = [c for c in children if c.is_file() and c.suffix.lower() == ".ply"]
    pcds = [c for c in children if c.is_file() and c.suffix.lower() == ".pcd"]
    groups = []

    def add(title, gauss, mesh, pcd):
        groups.append({
            "title": title,
            "suggested": suggest_scene_name(title, len(groups) + 1),
            "gauss": str(gauss), "mesh": str(mesh), "pcd": str(pcd),
            "sizes_mb": [round(gauss.stat().st_size / 1e6), round(mesh.stat().st_size / 1e6),
                          round(pcd.stat().st_size / 1e6)],
        })

    used = set()
    for pcd in pcds:
        base = pcd.stem
        lb = base.lower()
        gauss = next((p for p in plies if lb in p.stem.lower() and "3dgs" in p.stem.lower()), None)
        mesh = next((p for p in plies if lb in p.stem.lower() and "mesh" in p.stem.lower() and p != gauss), None)
        if gauss and mesh:
            add(base, gauss, mesh, pcd)
            used.update({gauss, mesh, pcd})
    # 子目录布局: 目录内各有一个 3dgs ply / mesh ply / pcd
    for d in [c for c in children if c.is_dir()]:
        files = [f for f in d.rglob("*") if f.is_file()]
        gauss = next((f for f in files if f.suffix.lower() == ".ply" and "3dgs" in f.name.lower()), None)
        mesh = next((f for f in files if f.suffix.lower() == ".ply" and "mesh" in f.name.lower() and f != gauss), None)
        pcd = next((f for f in files if f.suffix.lower() == ".pcd"), None)
        if gauss and mesh and pcd:
            add(d.name, gauss, mesh, pcd)
    return {"root": str(root), "groups": groups}


def open_path(raw_path):
    p = safe_path(raw_path)
    subprocess.Popen(["xdg-open", str(p)], start_new_session=True,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    log_event("open", f"打开文件位置: {p}")
    return str(p)


def _wire_mesh_into_gauss_usda(gauss_text: str) -> str:
    """把 mesh.usd 以 invisible Xform 引用进 gauss.usda, 并接上 proxy rel。"""
    import re as _re
    out = _re.sub(r"custom rel proxy(?!\s*=)", "custom rel proxy = </World/mesh>", gauss_text)
    if "mesh.usd" not in out:
        idx = out.rstrip().rfind("}")
        inject = """
    def Xform "mesh" (
        prepend references = @./mesh.usd@
    )
    {
        token visibility = "invisible"
    }
"""
        out = out[:idx] + inject + out[idx:]
    return out


def convert_one_scene(task, name, gauss, mesh, pcd):
    """单场景完整转换: 3DGS→NuRec, mesh+pcd→碰撞+地图, 打包 gaussroot USDZ, 生成配置。"""
    if not NAME_RE.match(name):
        raise ValueError(f"场景名不合法: {name}（仅小写字母/数字/下划线）")
    gauss_p = safe_path(gauss)
    mesh_p = safe_path(mesh)
    pcd_p = safe_path(pcd)
    build_dir = DATASET_DIR / f"{name}_build"
    build_dir.mkdir(parents=True, exist_ok=True)

    task_log(task, f"[{name}] 1/5 3DGS PLY → NuRec USDZ")
    nurec_usdz = build_dir / f"{name}_nurec.usdz"
    module_dir = REPO / "docs" / "mt-r2s" / "mindx2isaacsim"
    code = (
        "import sys; sys.path.insert(0, " + repr(str(module_dir)) + "); "
        "from ply_to_usdz import convert_ply_to_usdz; "
        "convert_ply_to_usdz(" + repr(str(gauss_p)) + ", " + repr(str(nurec_usdz)) + ")"
    )
    rc, out, err = run_cmd(["python3", "-c", code], timeout=7200)
    (RUNTIME / f"convert_{name}_nurec.log").write_text(out + err)
    if rc != 0 or not nurec_usdz.exists():
        raise RuntimeError(f"3DGS 转换失败，详见 runtime/convert_{name}_nurec.log: {err[-300:]}")
    task_log(task, f"[{name}]   完成 {nurec_usdz.name} ({nurec_usdz.stat().st_size / 1e6:.0f} MB)")

    task_log(task, f"[{name}] 2/5 mesh + pcd → 碰撞网格 + 栅格地图")
    rc, out, err = run_cmd(["python3", str(REPO / "tools" / "build_scan_scene.py"),
                            "--name", name, "--mesh", str(mesh_p), "--pcd", str(pcd_p),
                            "--out-dir", str(build_dir)], timeout=7200)
    (RUNTIME / f"convert_{name}_scene.log").write_text(out + err)
    scene_usdz = build_dir / f"{name}.usdz"
    if rc != 0 or not scene_usdz.exists():
        raise RuntimeError(f"场景/地图转换失败，详见 runtime/convert_{name}_scene.log: {err[-300:]}")
    task_log(task, f"[{name}]   完成 {scene_usdz.name} + {name}_sim.pgm/yaml")

    task_log(task, f"[{name}] 3/5 打包 gaussroot USDZ")
    final_usdz = DATASET_DIR / f"{name}_gaussroot.usdz"
    with zipfile.ZipFile(nurec_usdz) as zn, zipfile.ZipFile(scene_usdz) as zm, \
            zipfile.ZipFile(final_usdz, "w", zipfile.ZIP_STORED) as zo:
        gauss_bytes = zn.read("gauss.usda")
        nurec_name = next(n for n in zn.namelist() if n.endswith(".nurec"))
        nurec_bytes = zn.read(nurec_name)
        mesh_inner = next((n for n in zm.namelist()
                           if n.endswith((".usdc", ".usd", ".usda"))), None)
        if mesh_inner is None:
            raise RuntimeError("场景 USDZ 中找不到 mesh USD 文件")
        zo.writestr("gauss.usda", _wire_mesh_into_gauss_usda(gauss_bytes.decode("utf-8")))
        zo.writestr(nurec_name, nurec_bytes)
        zo.writestr("mesh.usd", zm.read(mesh_inner))
    task_log(task, f"[{name}]   完成 {final_usdz.name} ({final_usdz.stat().st_size / 1e6:.0f} MB)")

    task_log(task, f"[{name}] 4/5 安装导航地图与场景配置")
    meta_file = build_dir / f"{name}_meta.json"
    meta = json.loads(meta_file.read_text()) if meta_file.exists() else {}
    maps_dir = REPO / "integrations" / "ons2" / "maps"
    map_yaml_out = None
    for suffix in (".pgm", ".yaml"):
        src = build_dir / f"{name}_sim{suffix}"
        if src.exists():
            (maps_dir / src.name).write_bytes(src.read_bytes())
            if suffix == ".yaml":
                map_yaml_out = str(maps_dir / src.name)
    spawn = meta.get("spawn_xy", [0.0, 0.0])
    pos_z = float(meta.get("scene_position_z", 0.0))
    cfg_path = REPO / "r2s2r" / "configs" / f"go2_{name}_62.yaml"
    cfg_path.write_text(render_scene_config(name, final_usdz.name, pos_z, spawn))
    task_log(task, f"[{name}]   配置 {cfg_path.name}（z 偏移 {pos_z:.3f}，出生 {spawn}）")
    task_log(task, f"[{name}] 5/5 场景就绪")
    log_event("convert", f"场景 {name} 转换完成", {"usdz": str(final_usdz), "config": str(cfg_path)})
    return {
        "scene": f"go2_{name}_62",
        "name": name,
        "usdz": str(final_usdz),
        "config": str(cfg_path),
        "map_yaml": map_yaml_out,
        "map_pgm": str(maps_dir / f"{name}_sim.pgm"),
        "build_dir": str(build_dir),
        "dataset_dir": str(DATASET_DIR),
        "maps_dir": str(maps_dir),
        "configs_dir": str(cfg_path.parent),
    }


def convert_worker(task, payload):
    try:
        result = convert_one_scene(task, payload["name"], payload["gauss"],
                                   payload["mesh"], payload["pcd"])
        task_finish(task, True, result)
    except Exception as exc:
        task_log(task, f"失败: {exc}")
        task_finish(task, False, str(exc))


def batch_worker(task, payload):
    try:
        items = payload.get("items") or []
        if not items:
            task_finish(task, False, "批量列表为空")
            return
        results, failures = [], []
        for i, it in enumerate(items):
            name = it.get("name") or it.get("suggested") or f"scene_{i + 1}"
            title = it.get("title") or name
            task_log(task, f"===== [{i + 1}/{len(items)}] {title}（场景名 {name}）")
            try:
                results.append(convert_one_scene(task, name, it["gauss"], it["mesh"], it["pcd"]))
            except Exception as exc:
                task_log(task, f"❌ {name} 失败: {exc}")
                failures.append({"name": name, "error": str(exc)})
        task_finish(task, len(failures) == 0, {"scenes": results, "failures": failures})
    except Exception as exc:
        task_log(task, f"批量任务异常: {exc}")
        task_finish(task, False, str(exc))


def render_scene_config(name, usdz_name, pos_z, spawn):
    sx, sy = float(spawn[0]), float(spawn[1])
    return f"""# 由 webui 生成 — Isaac Sim 6.2 场景配置（内部实验分支）
simulation:
  headless: false
  auto_play: true
  dlss: false
  aa_mode: 4
  view_cam: true
  render_hz: 25
  window_width: 1280
  window_height: 720
scene:
  environment:
    enabled: true
    usdz_path: "/dataset/{usdz_name}"
    position: [0.0, 0.0, {pos_z:.6f}]
    orientation: [0.0, 0.0, 0.0]
    scale: [1.0, 1.0, 1.0]
    add_collision: true
    keep_invisible_collision_meshes: true
  use_default_ground: true
  ground_z_offset: -0.02
  physics:
    collision_approximation: none
    contact_offset: 0.08
    rest_offset: 0.01
quadruped:
  robot_type: "go2"
  prim_path: "/World/Quadruped"
  position: [{sx:.4f}, {sy:.4f}, 0.8]
lighting:
  dome_intensity: 1000.0
  distant_intensity: 800.0
sensor_suite:
  enabled: true
  calibration_dir: "calibration/odin1_go2"
  camera_render_scale: 0.5
  camera_depth: true
bridge:
  host: "0.0.0.0"
  port: 9090
  pose_rate: 50
  pointcloud_rate: 10
  image_rate: 10
  image_quality: 50
  depth_rate: 5
  depth_max_mm: 20000
control:
  linear_speed: 3.0
  lateral_speed: 3.0
  yaw_speed: 3.0
"""


def ons2_install_present():
    try:
        rc, _, _ = run_cmd(["docker", "exec", ROS2_CONTAINER, "test", "-f",
                            "/ons2/ros2_ws/install/setup.bash"], timeout=8)
        return rc == 0
    except Exception:
        return False


ONS2_INSTALL_ERR = ("ONS2 工作空间未正确挂载/编译：容器内缺少 /ons2/ros2_ws/install/setup.bash。"
                    "请确认 ONS2_ROOT 指向已 colcon build 的 Odin-Nav-Stack2/base_inspection 后重新启动。"
                    " / ONS2 workspace not mounted/built: /ons2/ros2_ws/install/setup.bash missing in container. "
                    "Point ONS2_ROOT at a colcon-built Odin-Nav-Stack2/base_inspection checkout and relaunch.")


# ------------------------------------------------------------------ map / mission

def ros2_once(topic, timeout=6):
    cmd = ("source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && "
           f"timeout -k 1 {timeout} ros2 topic echo {topic} --once")
    _, out, _ = run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc", cmd], timeout=timeout + 6)
    return out


def _ros_state_file():
    try:
        rc, out, _ = run_cmd(["docker", "exec", ROS2_CONTAINER, "cat", "/tmp/ros_state.json"], timeout=5)
        if rc == 0 and out.strip():
            return json.loads(out)
    except Exception:
        pass
    return None


def get_odom():
    st = _ros_state_file()
    if st and time.time() - float(st.get("ts", 0)) < 10:
        return st.get("odom")
    out = ros2_once("/odin1/odometry", timeout=5)
    if not out.strip():
        return None
    try:
        import yaml
        data = next(yaml.safe_load_all(out), None)
        pos = data["pose"]["pose"]["position"]
        ori = data["pose"]["pose"]["orientation"]
        import math
        yaw = math.atan2(2.0 * (ori["w"] * ori["z"] + ori["x"] * ori["y"]),
                         1.0 - 2.0 * (ori["y"] ** 2 + ori["z"] ** 2))
        return {"x": float(pos["x"]), "y": float(pos["y"]), "z": float(pos["z"]), "yaw": yaw}
    except Exception:
        return None


def get_mission_status():
    st = _ros_state_file()
    if st and time.time() - float(st.get("ts", 0)) < 10:
        if st.get("mission"):
            m = dict(st["mission"])
            m.setdefault("state", "UNKNOWN")
            return m
        return {"state": "OFF"}
    out = ros2_once("/waypoint_manager/status", timeout=4)
    if not out.strip():
        return {"state": "UNKNOWN"}
    try:
        import yaml
        data = next(yaml.safe_load_all(out), None)
        target = data.get("current_target", {}).get("position", {})
        return {
            "state": data.get("state"),
            "idx": data.get("current_waypoint_idx"),
            "total": data.get("total_waypoints"),
            "mission_id": data.get("mission_id"),
            "target": {"x": target.get("x"), "y": target.get("y")},
        }
    except Exception:
        return {"state": "UNKNOWN", "raw": out[-200:]}


def start_mission_api(payload):
    wps = payload.get("waypoints") or []
    if not wps:
        raise ValueError("航点为空")
    loop = "true" if payload.get("loop") else "false"
    temporary = "true" if payload.get("temporary") else "false"
    items = []
    for i, w in enumerate(wps):
        name = w.get("name") or f"W{i + 1}"
        items.append(
            "{x: %.5f, y: %.5f, yaw: %.5f, dwell_sec: %.2f, name: '%s'}" % (
                float(w["x"]), float(w["y"]), float(w.get("yaw", 0.0)),
                float(w.get("dwell_sec", 2.0)), name))
    body = "{waypoints: [%s], loop: %s, temporary: %s}" % (", ".join(items), loop, temporary)
    if not ons2_install_present():
        return False, ONS2_INSTALL_ERR
    cmd = ("source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && "
           "ros2 service call /waypoint_manager/start_mission "
           f"nav_interfaces/srv/StartMission \"{body}\"")
    rc, out, err = run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc", cmd], timeout=30)
    ok = "success=True" in out
    log_event("mission", f"下发航点任务: {len(wps)} 点, loop={loop}, temporary={temporary}")
    return ok, out.strip()[-500:] or err.strip()[-300:]


def mission_control(action):
    services = {
        "pause": "pause", "resume": "resume", "cancel": "cancel",
        "return_home": "return_home", "reset": "reset",
    }
    if action not in services:
        raise ValueError("未知任务控制动作")
    cmd = ("source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && "
           f"ros2 service call /waypoint_manager/{services[action]} std_srvs/srv/Trigger '{{}}'")
    rc, out, err = run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc", cmd], timeout=20)
    log_event("mission", f"任务控制: {action}")
    return rc == 0, out.strip()[-300:] or err.strip()[-200:]


def load_map_image(map_yaml_path):
    import base64
    import numpy as np
    import yaml
    from PIL import Image

    meta = yaml.safe_load(Path(map_yaml_path).read_text())
    image_path = Path(map_yaml_path).parent / meta["image"]
    raw = image_path.read_bytes()
    if not raw.startswith(b"P5"):
        raise ValueError("仅支持二进制 PGM (P5)")
    # tokenize header: P5, width, height, maxval, then binary raster
    tokens = []
    idx = 0
    while len(tokens) < 3:
        end = raw.index(b"\n", idx)
        tokens.append(raw[idx:end])
        idx = end + 1
    width = int(tokens[1].split()[0])
    height = int(tokens[1].split()[1])
    data = np.frombuffer(raw, dtype=np.uint8, offset=idx, count=width * height)
    grid = data.reshape(height, width)
    png_io = io.BytesIO()
    Image.fromarray(grid, mode="L").save(png_io, format="PNG")
    return {
        "width": width,
        "height": height,
        "resolution": float(meta["resolution"]),
        "origin": [float(v) for v in meta["origin"]],
        "image": meta["image"],
        "png_base64": base64.b64encode(png_io.getvalue()).decode(),
    }


def scene_map_yaml(scene_name):
    scenes = {s["name"]: s for s in list_scenes()}
    if not scene_name:
        scene_name = (get_last_launch() or {}).get("scene") or STATE["launch"].get("scene")
    scene = scenes.get(scene_name or "")
    if not scene or not scene.get("map_yaml"):
        raise ValueError(f"场景没有栅格地图: {scene_name}")
    return scene["map_yaml"]


# ------------------------------------------------------------------ RUA arm / Odin1 API helpers

RUA_RECORDS_DIR = RUNTIME / "rua_records"
RUA_RECORDS_DIR.mkdir(parents=True, exist_ok=True)
RUA_COMPOSE = REPO / "docker" / "compose.arm62.yml"
_DEFAULT_MHM_PYTHON = Path.home() / "miniconda3" / "envs" / "mhm" / "bin" / "python"
MHM_PYTHON = os.environ.get("RUA_PYTHON") or (
    str(_DEFAULT_MHM_PYTHON) if _DEFAULT_MHM_PYTHON.exists() else sys.executable
)
RUA_XAUTH = os.environ.get("XAUTHORITY") or ("/run/user/1000/gdm/Xauthority" if Path("/run/user/1000/gdm/Xauthority").is_file() else "")
RUA_ARM = "http://127.0.0.1:18400"
RUA_SAM3 = "http://127.0.0.1:18300"
RUA_VLM = "http://127.0.0.1:18080"
RUA_EPISODE = {"proc": None, "run_id": None, "task": None, "instruction": None,
               "camera_mode": None, "depth_mode": None, "started": None}
RUA_EPISODE_LOCK = threading.Lock()
RUA_MANUAL = {"active": False, "run_id": None, "dir": None, "frames": 0,
              "stop": threading.Event(), "thread": None, "started": None}
RUA_MANUAL_LOCK = threading.Lock()


def _rua_opener():
    return urllib.request.build_opener(urllib.request.ProxyHandler({}))


def rua_http(url, payload=None, timeout=1.5):
    data = None
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode()
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers)
    with _rua_opener().open(req, timeout=timeout) as resp:
        return resp.status, resp.read(), resp.headers.get("Content-Type", "")


def rua_json(url, payload=None, timeout=1.5):
    _status, body, _ctype = rua_http(url, payload=payload, timeout=timeout)
    return json.loads(body.decode())


_RUA_STATE_LOCK = threading.Lock()
_RUA_STATE_INFLIGHT = {"on": False}
_RUA_STATE_EVT = threading.Event()
_RUA_LAST_STATE = {"data": None}
_RUA_LAST_STATE_T = {"t": 0.0}
_RUA_STATE_ERR = {"err": None}
_RUA_FRAME_LOCK = threading.Lock()
_RUA_LAST_JPEG = {}
_RUA_LAST_JPEG_T = {}
_RUA_FRAME_CAM_LOCKS = {}
_RUA_LAST_FRAME_OK = [0.0]


def _rua_state_fetcher():
    try:
        st = rua_json(RUA_ARM + "/state", timeout=15.0)
        with _RUA_STATE_LOCK:
            _RUA_LAST_STATE["data"] = st
            _RUA_LAST_STATE_T["t"] = time.time()
            _RUA_STATE_ERR["err"] = None
    except Exception as exc:
        with _RUA_STATE_LOCK:
            _RUA_STATE_ERR["err"] = str(exc)[:180]
    finally:
        with _RUA_STATE_LOCK:
            _RUA_STATE_INFLIGHT["on"] = False
            _RUA_STATE_EVT.set()


def _rua_get_arm_state(max_age=0.8, timeout=1.5):
    """Single-flighted /state read: at most ONE upstream request in flight at any time;
    callers share or receive the most recent cached copy instead of piling onto :18400."""
    now = time.time()
    with _RUA_STATE_LOCK:
        last = _RUA_LAST_STATE["data"]
        if last is not None and (now - _RUA_LAST_STATE_T["t"]) <= max_age:
            return copy.deepcopy(last)
        if not _RUA_STATE_INFLIGHT["on"]:
            _RUA_STATE_INFLIGHT["on"] = True
            _RUA_STATE_EVT.clear()
            threading.Thread(target=_rua_state_fetcher, daemon=True).start()
    if timeout and timeout > 0:
        _RUA_STATE_EVT.wait(timeout)
    with _RUA_STATE_LOCK:
        if _RUA_LAST_STATE["data"] is not None:
            return copy.deepcopy(_RUA_LAST_STATE["data"])
    raise RuntimeError("arm state unavailable: %s" % (_RUA_STATE_ERR["err"] or "no data yet"))


def _rua_get_frame(cam):
    """65ms merge window per camera + stale-frame fallback (<10s) so transient upstream
    stalls never surface as broken streams to the browser."""
    now = time.time()
    with _RUA_FRAME_LOCK:
        j = _RUA_LAST_JPEG.get(cam)
        t = _RUA_LAST_JPEG_T.get(cam, 0.0)
        if j is not None and (now - t) <= 0.065:
            return j
        camlock = _RUA_FRAME_CAM_LOCKS.setdefault(cam, threading.Lock())
    if camlock.acquire(blocking=False):
        try:
            try:
                _st, body, _ct = rua_http(RUA_ARM + "/frame.jpg?cam=" + cam, timeout=8)
                with _RUA_FRAME_LOCK:
                    _RUA_LAST_JPEG[cam] = body
                    _RUA_LAST_JPEG_T[cam] = time.time()
                    _RUA_LAST_FRAME_OK[0] = time.time()
                return body
            except Exception:
                with _RUA_FRAME_LOCK:
                    j = _RUA_LAST_JPEG.get(cam)
                    t = _RUA_LAST_JPEG_T.get(cam, 0.0)
                    if j is not None and (time.time() - t) < 10:
                        return j
                raise
        finally:
            camlock.release()
    deadline = time.time() + 0.5
    while time.time() < deadline:
        time.sleep(0.02)
        with _RUA_FRAME_LOCK:
            j = _RUA_LAST_JPEG.get(cam)
            t = _RUA_LAST_JPEG_T.get(cam, 0.0)
            if j is not None and (time.time() - t) <= 0.3:
                return j
    with _RUA_FRAME_LOCK:
        j = _RUA_LAST_JPEG.get(cam)
        t = _RUA_LAST_JPEG_T.get(cam, 0.0)
        if j is not None and (time.time() - t) < 10:
            return j
    raise RuntimeError("frame unavailable")


_RUA_LAST_PROBE_OK = {}


def rua_probe(url, timeout=1.5):
    try:
        data = rua_json(url, timeout=timeout)
        healthy = bool(data.get("ok", True))
        if healthy:
            _RUA_LAST_PROBE_OK[url] = time.time()
        return {"ok": healthy, "health": data, "starting": bool(data.get("ok") is False)}
    except Exception as exc:
        last = _RUA_LAST_PROBE_OK.get(url, 0.0)
        if last and (time.time() - last) < 8:
            return {"ok": True, "starting": False, "degraded": True, "error": str(exc)[:180]}
        return {"ok": False, "starting": False, "error": str(exc)[:180]}


def rua_service_status():
    arm_health = rua_probe(RUA_ARM + "/health", timeout=3.0)
    if not arm_health.get("ok") and (time.time() - _RUA_LAST_FRAME_OK[0]) < 6:
        arm_health["ok"] = True
        arm_health["degraded"] = True
        arm_health.pop("error", None)
    state = None
    if arm_health.get("ok"):
        try:
            state = _rua_get_arm_state(max_age=0.8, timeout=1.5)
            state["gt_objects"] = state.get("object_positions") or {}
        except Exception as exc:
            state = {"error": str(exc)[:180]}
    return {
        "services": {
            "arm_sim": arm_health,
            "sam3": rua_probe(RUA_SAM3 + "/health"),
            "vlm": rua_probe(RUA_VLM + "/health"),
        },
        "state": state,
    }


def rua_run_dir(run_id):
    if not run_id or not re.match(r"^[A-Za-z0-9_.-]+$", str(run_id)):
        raise ValueError("invalid run_id")
    return (RUA_RECORDS_DIR / str(run_id)).resolve()


def rua_tail(path, lines=80):
    try:
        text = Path(path).read_text(errors="replace")
        return "\n".join(text.splitlines()[-lines:])
    except Exception:
        return ""


def rua_episode_info():
    with RUA_EPISODE_LOCK:
        info = dict(RUA_EPISODE)
        proc = info.get("proc")
    running = bool(proc is not None and proc.poll() is None)
    run_id = info.get("run_id")
    turns_count = 0
    success = None
    end_reason = None
    if run_id:
        turns_file = RUA_RECORDS_DIR / run_id / "turns.jsonl"
        summary_file = RUA_RECORDS_DIR / run_id / "summary.json"
        try:
            turns_count = len(turns_file.read_text().strip().splitlines()) if turns_file.exists() else 0
        except Exception:
            pass
        try:
            if summary_file.exists():
                summary = json.loads(summary_file.read_text())
                success = summary.get("success")
                end_reason = summary.get("end_reason")
        except Exception:
            pass
    return {"running": running, "run_id": run_id, "task": info.get("task"),
            "instruction": info.get("instruction"), "camera_mode": info.get("camera_mode"),
            "depth_mode": info.get("depth_mode"), "turns_count": turns_count,
            "success": success, "end_reason": end_reason, "started": info.get("started")}


def rua_status_payload():
    base = rua_service_status()
    arm = base.get("services", {}).get("arm_sim") or {}
    if (arm.get("health") or {}).get("ok") is False:
        arm["starting"] = True
    with RUA_MANUAL_LOCK:
        manual = {"active": bool(RUA_MANUAL["active"]), "run_id": RUA_MANUAL["run_id"],
                  "frames": RUA_MANUAL["frames"], "dir": RUA_MANUAL["dir"]}
    base["gpu"] = gpu_status()
    base["episode"] = rua_episode_info()
    base["manual_record"] = manual
    return base


def rua_find_pids(fragment):
    rc, out, _ = run_cmd(["ps", "-eo", "pid=,args="], timeout=5)
    pids = []
    for line in out.splitlines():
        parts = line.strip().split(None, 1)
        if len(parts) != 2 or fragment not in parts[1] or "ps -eo" in parts[1]:
            continue
        cmd = parts[1]
        if cmd.startswith("bash ") or "bash -c" in cmd:
            continue
        if "python" not in cmd.split()[0]:
            continue
        try:
            pids.append(int(parts[0]))
        except Exception:
            pass
    return pids


def rua_wait_health(url, timeout_s=90):
    end = time.time() + timeout_s
    while time.time() < end:
        try:
            data = rua_json(url, timeout=1.5)
            if data.get("ok"):
                return True
        except Exception:
            pass
        time.sleep(1.0)
    return False


def rua_arm_container_gui():
    rc, out, _err = run_cmd(["docker", "inspect", "isaac_rua_arm62", "--format", "{{range .Config.Env}}{{println .}}{{end}}"], timeout=5)
    if rc != 0:
        return None
    for line in out.splitlines():
        if line == "RUN_ARGS=" or line == 'RUN_ARGS=""':
            return True
        if line.startswith("RUN_ARGS="):
            return "--headless" not in line
    return None


def rua_stack(payload):
    action = payload.get("action")
    service = payload.get("service", "all")
    if action not in ("start", "stop"):
        raise ValueError("action must be start or stop")
    if service not in ("all", "arm_sim", "sam3", "vlm"):
        raise ValueError("unknown service")
    result = {}
    if action == "start":
        # Launch all three service groups immediately and in parallel from the user's point of
        # view: model servers are detached processes, compose returns after container creation,
        # and readiness is reported by the normal 2s status poller rather than blocking here.
        if service in ("all", "sam3"):
            if rua_probe(RUA_SAM3 + "/health").get("ok") or rua_find_pids("sam3_hf_server.py"):
                result["sam3"] = {"already": True, "pids": rua_find_pids("sam3_hf_server.py")}
            else:
                log = open("/tmp/rua_sam3_hf_server.log", "ab")
                proc = subprocess.Popen([MHM_PYTHON, str(REPO / "r2s2r" / "rua" / "sam3_hf_server.py"), "--port", "18300"],
                                        stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                        cwd=str(REPO), start_new_session=True,
                                        env={**os.environ, "PYTORCH_CUDA_ALLOC_CONF": "expandable_segments:True"})
                result["sam3"] = {"starting": True, "pid": proc.pid}
        if service in ("all", "vlm"):
            if rua_probe(RUA_VLM + "/health").get("ok") or rua_find_pids("vlm_server.py"):
                result["vlm"] = {"already": True, "pids": rua_find_pids("vlm_server.py")}
            else:
                log = open("/tmp/rua_vlm_server.log", "ab")
                proc = subprocess.Popen([MHM_PYTHON, str(REPO / "r2s2r" / "rua" / "vlm_server.py"), "--port", "18080"],
                                        stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                        cwd=str(REPO), start_new_session=True,
                                        env={**os.environ, "PYTORCH_CUDA_ALLOC_CONF": "expandable_segments:True"})
                result["vlm"] = {"starting": True, "pid": proc.pid}
        if service in ("all", "arm_sim"):
            subprocess.run(["docker", "stop", SIM_CONTAINER], capture_output=True, timeout=5)
            gui = bool(payload.get("gui"))
            arm_probe = rua_probe(RUA_ARM + "/health")
            current_gui = rua_arm_container_gui()
            if arm_probe.get("ok") and current_gui is gui:
                result["arm_sim"] = {"already": True, "gui": gui, "starting": False}
            else:
                env = {"RUN_ARGS": "" if gui else "--headless", "DISPLAY": ":1", "DATASET_DIR": str(DATASET_DIR)}
                if RUA_XAUTH:
                    env["XAUTHORITY"] = RUA_XAUTH
                    env["XAUTH_FILE"] = RUA_XAUTH
                if gui:
                    subprocess.run(["xhost", "+local:docker"], capture_output=True, timeout=5,
                                   env={**os.environ, "DISPLAY": ":1", "XAUTHORITY": RUA_XAUTH})
                cmd = ["docker", "compose", "-p", "arm62", "-f", str(RUA_COMPOSE), "up", "-d"]
                if gui or current_gui is not gui:
                    cmd.append("--force-recreate")
                rc, out, err = run_cmd(cmd, timeout=30, env=env)
                result["arm_sim"] = {"rc": rc, "output": (out + err)[-500:], "gui": gui,
                                     "starting": rc == 0}
        # Give detached services only a very short chance to report ready; never hold the HTTP
        # request open for model loading or Isaac startup.
        all_ready = False
        deadline = time.time() + 3.0
        while time.time() < deadline:
            checks = []
            if service in ("all", "arm_sim"):
                checks.append(rua_probe(RUA_ARM + "/health", timeout=0.6).get("ok"))
            if service in ("all", "sam3"):
                checks.append(rua_probe(RUA_SAM3 + "/health", timeout=0.6).get("ok"))
            if service in ("all", "vlm"):
                checks.append(rua_probe(RUA_VLM + "/health", timeout=0.6).get("ok"))
            if checks and all(checks):
                all_ready = True
                break
            time.sleep(0.25)
        result["starting"] = not all_ready
    else:
        if service in ("all", "arm_sim"):
            rc, out, err = run_cmd(["docker", "compose", "-p", "arm62", "-f", str(RUA_COMPOSE), "down"], timeout=40)
            result["arm_sim"] = {"rc": rc, "output": (out + err)[-500:]}
        if service in ("all", "sam3"):
            pids = rua_find_pids("sam3_hf_server.py")
            for pid in pids:
                os.kill(pid, signal.SIGTERM)
            result["sam3"] = {"stopped": pids}
        if service in ("all", "vlm"):
            pids = rua_find_pids("vlm_server.py")
            for pid in pids:
                os.kill(pid, signal.SIGTERM)
            result["vlm"] = {"stopped": pids}
    log_event("rua_stack", f"RUA {action} {service}", {"result": result})
    return {"ok": True, "result": result, "status": rua_status_payload()}


def rua_config(payload):
    body = {}
    if payload.get("camera_mode") is not None:
        if payload["camera_mode"] not in ("single_odin", "odin_plus_wrist", "dual_odin"):
            raise ValueError("invalid camera_mode")
        body["camera_mode"] = payload["camera_mode"]
    if payload.get("depth_mode") is not None:
        if payload["depth_mode"] not in ("mesh_depth", "lidar_depth"):
            raise ValueError("invalid depth_mode")
        body["depth_mode"] = payload["depth_mode"]
    if payload.get("pose_source") is not None:
        if payload["pose_source"] not in ("odin_pose", "arm_fk"):
            raise ValueError("invalid pose_source")
        body["pose_source"] = payload["pose_source"]
    if not body:
        raise ValueError("empty config")
    out = rua_json(RUA_ARM + "/config", payload=body, timeout=5)
    log_event("rua_config", f"RUA 配置 {body}")
    return {"ok": True, "config": out}


def rua_arm(payload):
    op = payload.get("op")
    if op == "home":
        return {"ok": True, "result": rua_json(RUA_ARM + "/home", payload={}, timeout=180)}
    if op == "reset":
        task = payload.get("task", "pick_place")
        if task not in ("pick_place", "color_sort", "drawer_sort", "real_table", "real_table_apple", "real_table_hanoi"):
            raise ValueError("invalid task")
        out = rua_json(RUA_ARM + "/reset", payload={"task": task}, timeout=60)
        home = rua_json(RUA_ARM + "/home", payload={}, timeout=180)
        with RUA_EPISODE_LOCK:
            _proc = RUA_EPISODE.get("proc")
            if not (_proc is not None and _proc.poll() is None):
                RUA_EPISODE["run_id"] = None
                RUA_EPISODE["instruction"] = None
        out["home"] = home.get("result", home)
        out["state"] = (home.get("result") or {}).get("state") or out.get("state")
        return {"ok": True, "result": out}
    if op == "gripper":
        opening = payload.get("opening", "open")
        return {"ok": True, "result": rua_json(RUA_ARM + "/gripper", payload={"opening": opening}, timeout=60)}
    if op == "nudge":
        st = rua_json(RUA_ARM + "/state", timeout=3)
        xyz = list(st["tcp_xyz"])
        dxyz = [float(payload.get("dx", 0.0)), float(payload.get("dy", 0.0)), float(payload.get("dz", 0.0))]
        xyz = [xyz[i] + dxyz[i] for i in range(3)]
        xyz[0] = min(max(xyz[0], 0.18), 0.75)
        xyz[1] = min(max(xyz[1], -0.40), 0.40)
        xyz[2] = min(max(xyz[2], 0.04), 0.65)
        out = rua_json(RUA_ARM + "/goto", payload={"xyz": xyz, "pitch": 90, "yaw": 180, "roll": 0}, timeout=120)
        return {"ok": True, "result": out, "target": xyz}
    if op == "measure_test":
        return rua_measure_test()
    raise ValueError("unknown arm op")


def rua_measure_test():
    st = rua_json(RUA_ARM + "/state", timeout=3)
    camera_mode = st.get("camera_mode", "single_odin")
    depth_mode = st.get("depth_mode", "mesh_depth")
    pose_source = st.get("pose_source", "odin_pose")
    script = r'''
import json, sys
sys.path.insert(0, r''' + repr(str(REPO)) + r''')
import numpy as np
from r2s2r.rua.adapter import Real2SimHost
from r2s2r.rua.benchmark_odin import measure_one, OBJECTS
st = json.loads(open("/tmp/rua_measure_state.json").read())
host = Real2SimHost("http://127.0.0.1:18400", "http://127.0.0.1:18300", "measure test",
                    camera_mode=st["camera_mode"], depth_mode=st["depth_mode"], pose_source=st.get("pose_source", "odin_pose"), step_limit=200)
rows = {}
try:
    gt = st.get("object_positions") or {}
    for text, key in st.get("measure_objects", OBJECTS):
        meas = measure_one(host, text)
        row = dict(meas)
        if meas.get("found") and meas.get("center") and key in gt:
            err = np.asarray(meas["center"], dtype=float) - np.asarray(gt[key], dtype=float)
            row["error_cm"] = round(float(np.linalg.norm(err) * 100.0), 2)
            row["z_error_cm"] = round(float(err[2] * 100.0), 2)
            row["gt"] = gt[key]
        else:
            row["error_cm"] = None; row["z_error_cm"] = None; row["gt"] = gt.get(key)
        rows[key] = row
finally:
    host.close()
print(json.dumps({"objects": rows}))
'''
    measure_objects = (("blue cube", "blue_cube"), ("green cube", "green_cube"), ("red box", "real_red_box")) \
        if st.get("task") == "real_table" else (("red cube", "red_cube"), ("blue cube", "blue_cube"),
                                                   ("green cube", "green_cube"), ("black tray", "tray"))
    tmp = Path("/tmp/rua_measure_state.json")
    tmp.write_text(json.dumps({"camera_mode": camera_mode, "depth_mode": depth_mode, "pose_source": pose_source,
                               "measure_objects": measure_objects,
                               "object_positions": st.get("object_positions") or {}}))
    env = dict(os.environ)
    env["PYTHONPATH"] = str(REPO) + os.pathsep + env.get("PYTHONPATH", "")
    p = subprocess.run([MHM_PYTHON, "-c", script], capture_output=True, text=True,
                       timeout=150, cwd=str(REPO), env=env)
    if p.returncode != 0:
        raise RuntimeError("measure_test failed: " + (p.stderr or p.stdout)[-500:])
    data = json.loads(p.stdout.strip().splitlines()[-1])
    errors = [r["error_cm"] for r in data["objects"].values() if r.get("error_cm") is not None]
    data["mean_error_cm"] = round(sum(errors) / len(errors), 2) if errors else None
    data["camera_mode"] = camera_mode
    data["depth_mode"] = depth_mode
    data["pose_source"] = pose_source
    log_event("rua_measure", f"测距检验 mean={data['mean_error_cm']}cm")
    return {"ok": True, "result": data}


def write_npy_float32(path, raw, width, height):
    header = "{'descr': '<f4', 'fortran_order': False, 'shape': (%d, %d), }" % (int(height), int(width))
    pad = 16 - ((10 + len(header) + 1) % 16)
    header = header + " " * pad + "\n"
    with open(path, "wb") as f:
        f.write(b"\x93NUMPY\x01\x00")
        f.write(struct.pack("<H", len(header)))
        f.write(header.encode())
        f.write(raw)


def rua_decode_observation(obs, run_dir):
    import base64 as _b64
    import zlib as _zlib
    idx = 1
    states_file = run_dir / "states.jsonl"
    if states_file.exists() and states_file.stat().st_size:
        idx = len(states_file.read_text().strip().splitlines()) + 1
    frames = run_dir / "frames"
    frames.mkdir(exist_ok=True)
    state = obs.get("state") or {}
    row = {"step": idx, "ts": time.time(), "tcp_xyz": state.get("tcp_xyz"),
           "joints": state.get("joints"), "gripper": state.get("gripper"),
           "gt_objects": obs.get("gt_objects"), "task_success": state.get("success"),
           "sim_step": state.get("step")}
    for cam, pack in (("odin", obs), ("wrist", obs.get("wrist"))):
        if not pack or not pack.get("jpeg_b64"):
            continue
        rgb_name = f"step_{idx:04d}_{cam}_rgb.jpg"
        (frames / rgb_name).write_bytes(_b64.b64decode(pack["jpeg_b64"]))
        if cam == "odin":
            raw = _zlib.decompress(_b64.b64decode(pack["depth_zlib_b64"]))
            depth_name = f"step_{idx:04d}_odin_depth.npy"
            write_npy_float32(frames / depth_name, raw, int(pack["w"]), int(pack["h"]))
            row["odin_rgb"] = "frames/" + rgb_name
            row["odin_depth"] = "frames/" + depth_name
            if idx == 1:
                (run_dir / "odin_rgb.jpg").write_bytes(_b64.b64decode(pack["jpeg_b64"]))
                write_npy_float32(run_dir / "odin_depth.npy", raw, int(pack["w"]), int(pack["h"]))
        else:
            row["wrist_rgb"] = "frames/" + rgb_name
            if idx == 1:
                (run_dir / "wrist_rgb.jpg").write_bytes(_b64.b64decode(pack["jpeg_b64"]))
    with states_file.open("a") as f:
        f.write(json.dumps(row, ensure_ascii=False) + "\n")
    return idx


def rua_observe_current():
    st = rua_json(RUA_ARM + "/state", timeout=3)
    camera_mode = st.get("camera_mode", "single_odin")
    depth_mode = st.get("depth_mode", "mesh_depth")
    obs = rua_json(RUA_ARM + f"/observe?camera_mode={camera_mode}&depth_mode={depth_mode}", timeout=20)
    return obs, camera_mode, depth_mode


def rua_prepare_manual_dir(prefix="manual"):
    ts = time.strftime("%Y%m%d_%H%M%S")
    run_id = f"{prefix}_{ts}"
    run_dir = RUA_RECORDS_DIR / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "states.jsonl").touch()
    return run_id, run_dir


def rua_write_manual_meta(run_dir, run_id, obs, camera_mode, depth_mode, continuous=False):
    meta = {"run_id": run_id, "created_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "task": (obs.get("state") or {}).get("task"), "instruction": "manual recording",
            "camera_mode": camera_mode, "depth_mode": depth_mode, "model": "manual",
            "continuous": continuous,
            "odin_intrinsics": {"K": obs.get("K"), "w": obs.get("w"), "h": obs.get("h")},
            "odin_extrinsics": {"T_base_cam_cv": obs.get("T_base_cam_cv")}}
    (run_dir / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2))


def rua_manual_snapshot():
    run_id, run_dir = rua_prepare_manual_dir()
    obs, camera_mode, depth_mode = rua_observe_current()
    rua_write_manual_meta(run_dir, run_id, obs, camera_mode, depth_mode, continuous=False)
    idx = rua_decode_observation(obs, run_dir)
    summary = {"run_id": run_id, "success": None, "frames_recorded": idx,
               "camera_mode": camera_mode, "depth_mode": depth_mode,
               "end_reason": "snapshot", "duration_s": 0.0,
               "final_snapshot": str(run_dir / "odin_rgb.jpg")}
    (run_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    log_event("rua_record", f"单帧抓拍 {run_id}")
    return {"ok": True, "run_id": run_id, "frames": idx, "dir": str(run_dir)}


def rua_manual_worker(run_dir):
    while not RUA_MANUAL["stop"].is_set():
        try:
            obs, camera_mode, depth_mode = rua_observe_current()
            idx = rua_decode_observation(obs, run_dir)
            with RUA_MANUAL_LOCK:
                RUA_MANUAL["frames"] = idx
                if idx == 1:
                    rua_write_manual_meta(run_dir, RUA_MANUAL["run_id"], obs, camera_mode, depth_mode, continuous=True)
        except Exception as exc:
            print(f"[rua manual record] {exc}", flush=True)
        RUA_MANUAL["stop"].wait(0.5)


def rua_manual_start():
    with RUA_MANUAL_LOCK:
        if RUA_MANUAL["active"]:
            return {"ok": True, "run_id": RUA_MANUAL["run_id"], "frames": RUA_MANUAL["frames"],
                    "dir": RUA_MANUAL["dir"], "already": True}
        run_id, run_dir = rua_prepare_manual_dir()
        RUA_MANUAL.update({"active": True, "run_id": run_id, "dir": str(run_dir), "frames": 0,
                           "started": time.time()})
        RUA_MANUAL["stop"].clear()
        thread = threading.Thread(target=rua_manual_worker, args=(run_dir,), daemon=True)
        RUA_MANUAL["thread"] = thread
        thread.start()
    log_event("rua_record", f"开始连续录制 {run_id}")
    return {"ok": True, "run_id": run_id, "frames": 0, "dir": str(run_dir)}


def rua_manual_stop():
    with RUA_MANUAL_LOCK:
        run_id = RUA_MANUAL["run_id"]
        run_dir = Path(RUA_MANUAL["dir"]) if RUA_MANUAL["dir"] else None
        frames = RUA_MANUAL["frames"]
        started = RUA_MANUAL["started"] or time.time()
        RUA_MANUAL["stop"].set()
        thread = RUA_MANUAL["thread"]
    if thread:
        thread.join(timeout=3)
    with RUA_MANUAL_LOCK:
        active = RUA_MANUAL["active"]
        RUA_MANUAL["active"] = False
    if not run_id or run_dir is None:
        return {"ok": False, "error": "no active manual recording"}
    duration = round(time.time() - started, 3)
    summary = {"run_id": run_id, "success": None, "frames_recorded": frames,
               "end_reason": "manual_stop", "duration_s": duration,
               "final_snapshot": str(run_dir / "odin_rgb.jpg") if (run_dir / "odin_rgb.jpg").exists() else None}
    (run_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    log_event("rua_record", f"停止连续录制 {run_id} frames={frames}")
    return {"ok": True, "run_id": run_id, "frames": frames, "dir": str(run_dir), "was_active": active}


def rua_record(payload):
    action = payload.get("action")
    if action == "snapshot":
        return rua_manual_snapshot()
    if action == "start":
        return rua_manual_start()
    if action == "stop":
        return rua_manual_stop()
    raise ValueError("action must be snapshot/start/stop")


def rua_episode_start(payload):
    with RUA_EPISODE_LOCK:
        proc = RUA_EPISODE.get("proc")
        if proc is not None and proc.poll() is None:
            raise ValueError("episode already running")
        instruction = str(payload.get("instruction") or "Put the red cube into the black tray")
        task = str(payload.get("task") or "pick_place")
        camera_mode = str(payload.get("camera_mode") or "single_odin")
        depth_mode = str(payload.get("depth_mode") or "mesh_depth")
        pose_source = str(payload.get("pose_source") or "odin_pose")
        if camera_mode == "dual_odin":
            camera_mode = "odin_plus_wrist"
        if camera_mode not in ("single_odin", "odin_plus_wrist"):
            raise ValueError("invalid camera_mode")
        if depth_mode not in ("mesh_depth", "lidar_depth"):
            raise ValueError("invalid depth_mode")
        if pose_source not in ("odin_pose", "arm_fk"):
            raise ValueError("invalid pose_source")
        run_id = str(payload.get("run_id") or time.strftime(f"%Y%m%d_%H%M%S_webui_{camera_mode}_{depth_mode}"))
        run_dir = RUA_RECORDS_DIR / run_id
        run_dir.mkdir(parents=True, exist_ok=True)
        log_path = run_dir / "runner.log"
        cmd = [MHM_PYTHON, "-m", "r2s2r.rua.runner", "--task", task, "--instruction", instruction,
               "--camera-mode", camera_mode, "--depth-mode", depth_mode, "--pose-source", pose_source,
               "--max-turns", str(int(payload.get("max_turns", 10))),
               "--vlm-url", str(payload.get("vlm_url") or RUA_VLM + "/v1"),
               "--model", str(payload.get("model") or "fast-rua-4b"),
               "--api-key", str(payload.get("api_key") or "dummy"),
               "--records-dir", str(RUA_RECORDS_DIR), "--run-id", run_id]
        if bool(payload.get("reset")):
            cmd.append("--reset")
        logf = open(log_path, "ab")
        proc = subprocess.Popen(cmd, cwd=str(REPO), stdin=subprocess.DEVNULL, stdout=logf,
                                stderr=subprocess.STDOUT, start_new_session=True)
        RUA_EPISODE.update({"proc": proc, "run_id": run_id, "task": task, "instruction": instruction,
                            "camera_mode": camera_mode, "depth_mode": depth_mode, "pose_source": pose_source, "started": time.time()})
    log_event("rua_episode", f"启动 RUA episode {run_id}")
    return {"ok": True, "run_id": run_id, "pid": proc.pid}


def rua_episode_stop():
    with RUA_EPISODE_LOCK:
        proc = RUA_EPISODE.get("proc")
    if proc is None or proc.poll() is not None:
        return {"ok": True, "stopped": False}
    proc.send_signal(signal.SIGTERM)
    log_event("rua_episode", "停止 RUA episode")
    return {"ok": True, "stopped": True}


def rua_episode_log(run_id=None):
    info = rua_episode_info()
    run_id = run_id or info.get("run_id")
    if not run_id:
        return {"run_id": None, "running": False, "turns": [], "summary": None, "log_tail": ""}
    run_dir = rua_run_dir(run_id)
    turns = []
    tf = run_dir / "turns.jsonl"
    if tf.exists():
        for line in tf.read_text(errors="replace").splitlines():
            try:
                turns.append(json.loads(line))
            except Exception:
                pass
    summary = None
    sf = run_dir / "summary.json"
    if sf.exists():
        try:
            summary = json.loads(sf.read_text())
        except Exception:
            pass
    instruction = (summary or {}).get("instruction") or ""
    mf = run_dir / "meta.json"
    if mf.exists():
        try:
            instruction = instruction or str(json.loads(mf.read_text()).get("instruction") or "")
        except Exception:
            pass
    return {"run_id": run_id, "running": bool(info.get("run_id") == run_id and info.get("running")),
            "instruction": instruction,
            "turns": turns, "summary": summary, "log_tail": rua_tail(run_dir / "runner.log", 80)}


def rua_records_list():
    rows = []
    for d in RUA_RECORDS_DIR.iterdir() if RUA_RECORDS_DIR.exists() else []:
        if not d.is_dir():
            continue
        meta = {}
        summary = {}
        try:
            if (d / "meta.json").exists():
                meta = json.loads((d / "meta.json").read_text())
            if (d / "summary.json").exists():
                summary = json.loads((d / "summary.json").read_text())
        except Exception:
            pass
        frames_dir = d / "frames"
        frames = len(list(frames_dir.glob("step_*_odin_rgb.jpg"))) if frames_dir.exists() else 0
        rows.append({"run_id": d.name, "meta": meta, "summary": summary,
                     "frames": frames or summary.get("frames_recorded") or 0,
                     "has_final_snapshot": (d / "final_snapshot.jpg").exists(),
                     "mtime": d.stat().st_mtime})
    rows.sort(key=lambda r: r.get("mtime", 0), reverse=True)
    return {"records": rows}


def rua_compare_payload():
    out = {"comparison": None, "aggregate": {}}
    comp_file = RUA_RECORDS_DIR / "odin_comparison.json"
    if comp_file.exists():
        try:
            out["comparison"] = json.loads(comp_file.read_text())
        except Exception:
            pass
    groups = {}
    for rec in rua_records_list()["records"]:
        summary = rec.get("summary") or {}
        if not summary or summary.get("success") is None:
            continue
        key = f"{summary.get('camera_mode') or (rec.get('meta') or {}).get('camera_mode')}+{(summary.get('depth_mode') or (rec.get('meta') or {}).get('depth_mode'))}"
        g = groups.setdefault(key, {"runs": 0, "successes": 0, "turns": [], "durations": [], "latencies": []})
        g["runs"] += 1
        g["successes"] += 1 if summary.get("success") else 0
        for dst, src in (("turns", "turns"), ("durations", "duration_s"), ("latencies", "avg_turn_latency_s")):
            if summary.get(src) is not None:
                g[dst].append(float(summary[src]))
    for key, g in groups.items():
        g["success_rate"] = round(g["successes"] / g["runs"], 3) if g["runs"] else None
        for name in ("turns", "durations", "latencies"):
            g["avg_" + name] = round(sum(g[name]) / len(g[name]), 3) if g[name] else None
        g.pop("turns", None); g.pop("durations", None); g.pop("latencies", None)
    out["aggregate"] = groups
    try:
        from r2s2r.rua.stats import write_benchmark_stats
        out["benchmark_stats"] = write_benchmark_stats(RUA_RECORDS_DIR)
    except Exception:
        out["benchmark_stats"] = None
    return out


def rua_record_image(query):
    run_id = query.get("run_id", "")
    filename = query.get("file", "")
    if not filename or ".." in filename or filename.startswith("/"):
        raise PermissionError("invalid file")
    run_dir = rua_run_dir(run_id)
    if not str(run_dir).startswith(str(RUA_RECORDS_DIR.resolve())):
        raise PermissionError("invalid run")
    path = (run_dir / filename).resolve()
    if not str(path).startswith(str(run_dir)) or not path.exists() or not path.is_file():
        raise PermissionError("file outside record")
    if path.suffix.lower() not in (".jpg", ".jpeg", ".png"):
        raise PermissionError("only jpg/png")
    ctype = "image/png" if path.suffix.lower() == ".png" else "image/jpeg"
    return path.read_bytes(), ctype


# ------------------------------------------------------------------ HTTP API

class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        pass

    def _send(self, obj, code=200, ctype="application/json; charset=utf-8", headers=None):
        body = obj if isinstance(obj, bytes) else json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        for hk, hv in (headers or {}).items():
            self.send_header(hk, hv)
        self.end_headers()
        self.wfile.write(body)

    def _send_error(self, message, code=400):
        self._send({"ok": False, "error": str(message)}, code)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", 0))
        if length == 0:
            return {}
        return json.loads(self.rfile.read(length).decode())

    def do_HEAD(self):
        from urllib.parse import urlparse
        if urlparse(self.path).path == "/api/rua/logs/export":
            fname = time.strftime("isaac_rua_crash_log_%Y%m%d_%H%M%S.log")
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Disposition", f'attachment; filename="{fname}"')
            self.end_headers()
        else:
            self.send_error(501)

    def do_GET(self):
        _parsed = urllib.parse.urlparse(self.path)
        path = _parsed.path
        query = {k: v[0] for k, v in urllib.parse.parse_qs(_parsed.query).items()}
        try:
            if path == "/":
                self._send((WEBUI_DIR / "static" / "index.html").read_bytes(),
                           ctype="text/html; charset=utf-8")
            elif path == "/api/status":
                self._send(self.status_payload())
            elif path == "/api/scenes":
                self._send({"scenes": list_scenes(), "last": get_last_launch()})
            elif path == "/api/files":
                self._send(list_dir(query.get("dir", ""),
                                    set(query.get("ext", "ply,pcd").split(","))))
            elif path == "/api/events":
                n = int(query.get("n", "50"))
                events = []
                if EVENTS_FILE.exists():
                    lines = EVENTS_FILE.read_text().strip().splitlines()
                    for line in lines[-n:]:
                        events.append(json.loads(line))
                self._send({"events": list(reversed(events))})
            elif path == "/api/tasks":
                with TASKS_LOCK:
                    tasks = sorted(TASKS.values(), key=lambda t: t["id"], reverse=True)
                    self._send({"tasks": tasks[:12]})
            elif path == "/api/logs":
                target = query.get("target", "sim")
                tail = int(query.get("tail", "120"))
                if target == "sim":
                    _, out, _ = run_cmd(["docker", "logs", "--tail", str(tail), SIM_CONTAINER], timeout=10)
                elif target == "bridge":
                    _, out, _ = run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc",
                                         f"tail -{tail} /tmp/bridge.log"], timeout=10)
                else:
                    _, out, _ = run_cmd(["docker", "exec", ROS2_CONTAINER, "bash", "-lc",
                                         f"tail -{tail} /tmp/ons2_sim.log"], timeout=10)
                self._send(out.encode(), ctype="text/plain; charset=utf-8")
            elif path == "/asset/logo.jpg":
                logo = REPO / "asset" / "display" / "mt_r2st_logo.jpg"
                if logo.exists():
                    self._send(logo.read_bytes(), ctype="image/jpeg")
                else:
                    self.send_error(404)
            elif path == "/api/recordings":
                self._send(live_recordings())
            elif path == "/api/map":
                self._send(load_map_image(scene_map_yaml(query.get("scene"))))
            elif path == "/api/odom":
                self._send(get_odom() or {})
            elif path == "/api/mission/status":
                self._send(get_mission_status())
            elif path == "/api/rua/status":
                self._send(rua_status_payload())
            elif path == "/api/rua/frame":
                cam = query.get("cam", "odin_rgb")
                if cam not in ("odin_rgb", "odin_depth", "wrist_rgb"):
                    raise ValueError("invalid cam")
                body = _rua_get_frame(cam)
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif path == "/api/rua/stream":
                cam = query.get("cam", "odin_rgb")
                if cam not in ("odin_rgb", "odin_depth", "wrist_rgb"):
                    raise ValueError("invalid cam")
                conn = None
                try:
                    conn = http.client.HTTPConnection("127.0.0.1", 18400, timeout=30)
                    conn.request("GET", "/stream.mjpeg?cam=" + cam)
                    resp = conn.getresponse()
                    if resp.status != 200:
                        raise RuntimeError("upstream stream status %s" % resp.status)
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Connection", "close")
                    self.end_headers()
                    while True:
                        chunk = resp.read1(8192) if hasattr(resp, "read1") else resp.read(8192)
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, socket.error, http.client.HTTPException):
                    pass
                finally:
                    self.close_connection = True
                    if conn is not None:
                        try:
                            conn.close()
                        except Exception:
                            pass
            elif path == "/api/rua/episode/log":
                self._send(rua_episode_log(query.get("run_id")))
            elif path == "/api/rua/records":
                self._send(rua_records_list())
            elif path == "/api/rua/compare":
                self._send(rua_compare_payload())
            elif path == "/api/rua/stats":
                from r2s2r.rua.stats import write_benchmark_stats
                self._send(write_benchmark_stats(RUA_RECORDS_DIR))
            elif path == "/api/rua/stats/export":
                from r2s2r.rua.stats import write_benchmark_stats
                write_benchmark_stats(RUA_RECORDS_DIR)
                fmt = query.get("fmt", "json")
                names = {"csv": ("benchmark_stats.csv", "text/csv; charset=utf-8", "csv"),
                         "md": ("benchmark_stats.md", "text/markdown; charset=utf-8", "md"),
                         "json": ("benchmark_stats.json", "application/json; charset=utf-8", "json")}
                if fmt not in names:
                    self._send_error("fmt must be csv, md or json")
                else:
                    fname, ctype, ext = names[fmt]
                    fpath = RUA_RECORDS_DIR / fname
                    if not fpath.exists():
                        self._send_error("stats file missing", 404)
                    else:
                        self._send(fpath.read_bytes(), ctype=ctype,
                                   headers={"Content-Disposition": f'attachment; filename="rua_benchmark_stats.{ext}"'})
            elif path == "/api/rua/logs/export":
                body = rua_export_crash_log()
                fname = time.strftime("isaac_rua_crash_log_%Y%m%d_%H%M%S.log")
                self._send(body.encode("utf-8"), ctype="text/plain; charset=utf-8",
                           headers={"Content-Disposition": f'attachment; filename="{fname}"'})
            elif path == "/api/rua/videos":
                self._send(rua_videos_list())
            elif path == "/api/rua/video":
                self._send(rua_video_file(query.get("file", "")), ctype="video/mp4")
            elif path == "/api/rua/record_image":
                body, ctype = rua_record_image(query)
                self._send(body, ctype=ctype)
            elif path == "/api/scan":
                self._send(scan_convert_sets(query.get("root", "")))
            else:
                self._send_error("not found", 404)
        except Exception as exc:
            self._send_error(exc)

    def do_POST(self):
        path = self.path.split("?")[0]
        try:
            payload = self._read_json()
            if path == "/api/launch":
                scene = payload.get("scene")
                robot = payload.get("robot", "go2")
                mode = payload.get("mode", "teleop")
                if robot not in ("go2", "kinematic_car", "robomaster", "spot"):
                    raise ValueError("未知机器人")
                if mode not in ("teleop", "ons2"):
                    raise ValueError("未知模式")
                tid = start_task("launch", {"scene": scene, "robot": robot, "mode": mode},
                                 launch_worker)
                self._send({"ok": True, "task": tid})
            elif path == "/api/stop":
                out = stop_stack()
                self._send({"ok": True, "output": out[-400:]})
            elif path == "/api/restart":
                last = get_last_launch()
                if not last:
                    raise ValueError("还没有启动记录")
                tid = start_task("launch", last, launch_worker)
                self._send({"ok": True, "task": tid, "config": last})
            elif path == "/api/teleport":
                tid = start_task("teleport", payload, teleport_worker)
                self._send({"ok": True, "task": tid})
            elif path == "/api/record/bag":
                ok, result = record_bag(payload.get("action", "start"), payload)
                self._send({"ok": bool(ok), "result": result}, 200 if ok else 409)
            elif path == "/api/record/video":
                ok, result = record_video(payload.get("action", "start"), payload)
                self._send({"ok": bool(ok), "result": result}, 200 if ok else 409)
            elif path == "/api/convert":
                tid = start_task("convert", payload, convert_worker)
                self._send({"ok": True, "task": tid})
            elif path == "/api/convert/batch":
                tid = start_task("batch", payload, batch_worker)
                self._send({"ok": True, "task": tid})
            elif path == "/api/open":
                target = open_path(payload.get("path", ""))
                self._send({"ok": True, "path": target})
            elif path == "/api/rua/stack":
                self._send(rua_stack(payload))
            elif path == "/api/rua/config":
                self._send(rua_config(payload))
            elif path == "/api/rua/arm":
                self._send(rua_arm(payload))
            elif path == "/api/rua/record":
                self._send(rua_record(payload))
            elif path == "/api/rua/episode/start":
                self._send(rua_episode_start(payload))
            elif path == "/api/rua/episode/stop":
                self._send(rua_episode_stop())
            elif path == "/api/mission/start":
                wps = payload.get("waypoints") or []
                log_event("mission_start",
                          f"航点数={len(wps)} 坐标=" +
                          ";".join(f"({w.get('x'):.2f},{w.get('y'):.2f},yaw={w.get('yaw', 0):.2f})"
                                   for w in wps if isinstance(w, dict) and 'x' in w)[:500])
                ok, out = start_mission_api(payload)
                self._send({"ok": ok, "output": out}, 200 if ok else 500)
            elif path == "/api/mission/control":
                ok, out = mission_control(payload.get("action", ""))
                self._send({"ok": ok, "output": out})
            else:
                self._send_error("not found", 404)
        except Exception as exc:
            self._send_error(exc)

    def status_payload(self):
        monitor_age = round(time.time() - MONITOR_TS, 1)
        if monitor_age > 30 and not MONITOR_STOP.is_set():
            log_event("monitor", f"监控心跳超时({monitor_age}s)，已自动重启监控线程")
            ensure_monitor()
        with STATE_LOCK:
            state = dict(STATE)
        launch = get_last_launch()
        return {
            "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
            "gpu": gpu_status(),
            "sim": {
                "state": state["sim_state"],
                "diag_frame": state["diag_frame"],
                "sensors": state["sensors"],
                "conn": state["conn"],
                "frozen_since": state["frozen_since"],
                "launch": launch or state["launch"],
            },
            "version": APP_VERSION,
            "recordings": live_recordings(),
            "default_bag_dir": str(Path.home() / "下载" / "inspectionMap" / "bags"),
            "default_video_dir": str(Path.home() / "视频"),
            "monitor_age": monitor_age,
        }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--host", default="127.0.0.1")
    args = ap.parse_args()
    faulthandler.register(signal.SIGUSR1, all_threads=True)
    ensure_monitor()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"Sim WebUI v{APP_VERSION}: http://{args.host}:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        MONITOR_STOP.set()
        server.shutdown()


if __name__ == "__main__":
    main()
