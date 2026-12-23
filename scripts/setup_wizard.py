#!/usr/bin/env python3
"""MT-Real2Sim Browser Setup Wizard — zero-dependency local installer server.

Pure Python 3 standard library. Serves a bilingual (EN/ZH) single-page setup
wizard on 127.0.0.1 that probes the host, plans the installation, executes it
in a background worker, and launches the MT-Real2Sim Web Console.
"""
import argparse
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import urllib.request
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
STATE_DIR = Path.home() / ".config" / "mt-real2sim"
STATE_FILE = STATE_DIR / "setup_state.json"
DESKTOP_FILE = Path.home() / ".local" / "share" / "applications" / "mt-real2sim.desktop"
LAUNCHER_FILE = Path.home() / ".local" / "bin" / "mt-real2sim-launch"
WEBUI_URL = "http://127.0.0.1:8766"
MIN_DRIVER = (570, 169)

# ---------------------------------------------------------------- helpers

def _run(cmd, timeout=8, env=None):
    """Run a command with a hard timeout; return (rc, stdout+stderr). Never raises."""
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env)
        return p.returncode, (p.stdout or "") + (p.stderr or "")
    except Exception as exc:
        return -1, str(exc)


def _driver_tuple(text):
    """Parse a driver version string into a numeric tuple, e.g. '575.51.03' -> (575, 51, 3)."""
    nums = re.findall(r"\d+", text or "")
    if len(nums) < 2:
        return None
    return tuple(int(n) for n in nums[:3])


def driver_meets_minimum(version_text, minimum=MIN_DRIVER):
    """True when the driver version string is >= minimum (numeric tuple compare)."""
    tup = _driver_tuple(version_text)
    if tup is None:
        return False
    return tup >= minimum


def _read_state():
    try:
        return json.loads(STATE_FILE.read_text())
    except Exception:
        return {}


def _write_state(data):
    try:
        STATE_DIR.mkdir(parents=True, exist_ok=True)
        merged = _read_state()
        merged.update(data)
        merged.pop("hf_token", None)  # never persist tokens
        tmp = STATE_FILE.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(merged, ensure_ascii=False, indent=2))
        tmp.replace(STATE_FILE)
    except Exception:
        pass


def _probe_json(cmd, timeout=6):
    rc, out = _run(cmd, timeout=timeout)
    if rc != 0:
        return None
    try:
        return json.loads(out)
    except Exception:
        return None

# ---------------------------------------------------------------- preflight

def probe_preflight():
    pf = {}

    # os
    pretty = "Linux"
    try:
        for line in Path("/etc/os-release").read_text().splitlines():
            if line.startswith("PRETTY_NAME="):
                pretty = line.split("=", 1)[1].strip().strip('"')
                break
    except Exception:
        pass
    rc, kernel = _run(["uname", "-r"])
    rc2, machine = _run(["uname", "-m"])
    pf["os"] = {
        "distro": pretty,
        "kernel": kernel.strip(),
        "arch": machine.strip(),
        "cpu_cores": os.cpu_count() or 0,
        "ram_gb": round((os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES")) / 1e9, 1) if hasattr(os, "sysconf") else 0,
    }

    # gpu
    rc, out = _run(["nvidia-smi", "--query-gpu=name,memory.total,driver_version", "--format=csv,noheader"], timeout=8)
    gpu = {"detected": False, "name": "", "vram_gb": 0.0, "driver_version": "", "driver_ok": False, "hint": ""}
    if rc == 0 and out.strip():
        parts = [x.strip() for x in out.strip().splitlines()[0].split(",")]
        if len(parts) >= 3:
            gpu["detected"] = True
            gpu["name"] = parts[0]
            m = re.search(r"[\d.]+", parts[1])
            gpu["vram_gb"] = round(float(m.group(0)) / 1024, 1) if m else 0.0
            gpu["driver_version"] = parts[2]
            gpu["driver_ok"] = driver_meets_minimum(parts[2])
    if not gpu["detected"]:
        gpu["hint"] = "Install the NVIDIA driver (>= %s): sudo apt install nvidia-driver-570" % ".".join(str(x) for x in MIN_DRIVER)
    elif not gpu["driver_ok"]:
        gpu["hint"] = "Driver %s is too old; Isaac Sim 6.2 requires >= %s" % (gpu["driver_version"], ".".join(str(x) for x in MIN_DRIVER))
    pf["gpu"] = gpu

    # disk
    def _free_gb(path):
        try:
            usage = shutil.disk_usage(str(path))
            return round(usage.free / 1e9, 1)
        except Exception:
            return 0.0
    docker_root = Path("/var/lib/docker")
    pf["disk"] = {
        "repo_free_gb": _free_gb(REPO),
        "docker_free_gb": _free_gb(docker_root if docker_root.exists() else Path("/")),
        "recommended_gb": 60,
    }

    # docker
    docker = {"installed": False, "daemon_accessible": False, "permission_issue": "", "compose_v2": False, "nvidia_toolkit": False}
    if shutil.which("docker"):
        docker["installed"] = True
        rc, out = _run(["docker", "info"], timeout=8)
        if rc == 0:
            docker["daemon_accessible"] = True
            docker["nvidia_toolkit"] = "nvidia" in out.lower()
        else:
            low = out.lower()
            if "permission denied" in low:
                docker["permission_issue"] = "permission_denied"
            elif "cannot connect" in low or "is the docker daemon running" in low:
                docker["permission_issue"] = "daemon_stopped"
            else:
                docker["permission_issue"] = "error"
        rc, out = _run(["docker", "compose", "version"], timeout=6)
        docker["compose_v2"] = rc == 0 and "v2" in out
    pf["docker"] = docker

    # display
    disp = os.environ.get("DISPLAY", "")
    way = os.environ.get("WAYLAND_DISPLAY", "")
    pf["display"] = {
        "has_display": bool(disp or way),
        "display_var": disp or way,
        "wayland": bool(way),
        "mode": "gui" if (disp or way) else "headless",
    }

    # images
    images = {"r2s2r_isaac_62": False, "isaac_nav_ros2_jazzy": False}
    if docker["daemon_accessible"]:
        rc, out = _run(["docker", "images", "--format", "{{.Repository}}:{{.Tag}}"], timeout=8)
        if rc == 0:
            lines = out.splitlines()
            images["r2s2r_isaac_62"] = any(l.startswith("r2s2r-isaac:6.2") for l in lines)
            images["isaac_nav_ros2_jazzy"] = any(l.startswith("isaac_nav_ros2:jazzy") for l in lines)
    pf["images"] = images

    # assets
    state = _read_state()
    dataset_dir = Path(os.environ.get("DATASET_DIR", str(REPO / "dataset")))
    models_dir = Path(os.environ.get("FRANKA_ASSETS_DIR", str(REPO / "models" / "isaac_franka_62")))
    if state.get("assets_dir"):
        dataset_dir = Path(state["assets_dir"])
    assets = {
        "inspection_rm_v2_gaussroot": (dataset_dir / "inspection_rm_v2_gaussroot.usdz").exists(),
        "robomaster_visual": (dataset_dir / "robomaster_visual.usdz").exists(),
        "rua_table_gaussroot": (dataset_dir / "rua_table_gaussroot.usdz").exists(),
        "franka_62": models_dir.exists() and any(models_dir.iterdir()) if models_dir.exists() else False,
        "fast_rua_4b": _hf_cache_has("Haodong082399/Fast-RUA-4B-SFT"),
        "sam3": _hf_cache_has("facebook/sam3"),
    }
    pf["assets"] = assets

    # python
    py = {"version": "%d.%d.%d" % sys.version_info[:3], "pyyaml": False, "converter_deps": False, "missing": [], "hf_cli": False}
    try:
        import yaml  # noqa
        py["pyyaml"] = True
    except Exception:
        py["missing"].append("pyyaml")
    conv_missing = []
    for mod in ("numpy", "plyfile", "PIL"):
        try:
            __import__(mod if mod != "PIL" else "PIL")
        except Exception:
            conv_missing.append(mod)
    py["converter_deps"] = not conv_missing
    py["missing"] += conv_missing
    try:
        import huggingface_hub  # noqa
        py["hf_cli"] = True
    except Exception:
        pass
    pf["python"] = py

    # webui
    pf["webui"] = {"running": _http_alive(WEBUI_URL, timeout=2), "url": WEBUI_URL}

    # desktop shortcut
    pf["desktop_shortcut"] = {"exists": DESKTOP_FILE.exists()}

    # saved state
    pf["saved_state"] = state

    # summary
    fails, warns, passes = 0, 0, 0
    def tally(okflag, warn=False):
        nonlocal fails, warns, passes
        if okflag:
            passes += 1
        elif warn:
            warns += 1
        else:
            fails += 1
    tally(True)  # os always passes
    tally(gpu["detected"] and gpu["driver_ok"])
    tally(pf["disk"]["repo_free_gb"] >= pf["disk"]["recommended_gb"], warn=True)
    tally(docker["installed"] and docker["daemon_accessible"])
    tally(images["r2s2r_isaac_62"], warn=True)
    tally(images["isaac_nav_ros2_jazzy"], warn=True)
    tally(any(assets.values()), warn=True)
    ready = bool(gpu["detected"] and gpu["driver_ok"] and docker["installed"] and docker["daemon_accessible"])
    pf["summary"] = {"pass": passes, "warn": warns, "fail": fails, "ready_to_launch": ready}
    return pf


def _hf_cache_has(repo_id):
    cache = Path.home() / ".cache" / "huggingface" / "hub" / ("models--" + repo_id.replace("/", "--"))
    if not cache.exists():
        return False
    try:
        blobs = cache / "blobs"
        if blobs.exists() and any(blobs.glob("*.incomplete")):
            return False
        snaps_dir = cache / "snapshots"
        if not snaps_dir.exists():
            return False
        for snap in snaps_dir.iterdir():
            if not snap.is_dir():
                continue
            idx = snap / "model.safetensors.index.json"
            if idx.exists():
                weight_map = json.loads(idx.read_text()).get("weight_map") or {}
                shards = set(weight_map.values())
                if shards and all((snap / sh).exists() for sh in shards):
                    return True
                continue
            has_weights = (
                any(snap.rglob("*.safetensors"))
                or any(snap.rglob("*.bin"))
                or any(snap.rglob("*.onnx"))
                or any(snap.rglob("*.pt"))
            )
            if has_weights and (snap / "config.json").exists():
                return True
        return False
    except Exception:
        return False


def _http_alive(url, timeout=2):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return r.status < 500
    except Exception:
        return False

# ---------------------------------------------------------------- asset manifest & downloader

MANIFEST_FILE = Path(__file__).resolve().parent / "assets_manifest.json"


def load_asset_manifest():
    try:
        data = json.loads(MANIFEST_FILE.read_text())
        return data.get("assets", [])
    except Exception:
        return []


def download_with_resume_and_verify(urls, dest_path, expected_sha256, log_fn, cancel_event):
    """Download the first reachable URL to dest_path with HTTP Range resume and SHA-256 verification.

    Writes to <dest>.part, resumes partial downloads when the server answers 206,
    logs progress every ~10%, honors cancel_event, verifies SHA-256, and renames
    atomically on success. Raises RuntimeError with a clear message on failure.
    """
    import hashlib

    dest_path = Path(dest_path)
    part = Path(str(dest_path) + ".part")
    attempts = []
    for url in urls:
        try:
            existing = part.stat().st_size if part.exists() else 0
            headers = {}
            if existing:
                headers["Range"] = "bytes=%d-" % existing
            req = urllib.request.Request(url, headers=headers)
            with urllib.request.urlopen(req, timeout=30) as resp:
                status = getattr(resp, "status", 200)
                if existing and status == 206:
                    mode = "ab"
                    downloaded = existing
                    log_fn("resuming %s at %.1f MB" % (dest_path.name, existing / 1e6))
                elif status == 200:
                    mode = "wb"
                    downloaded = 0
                    if existing:
                        log_fn("server does not support resume; restarting %s" % dest_path.name)
                else:
                    raise RuntimeError("unexpected HTTP status %s" % status)
                chunk_len = int(resp.headers.get("Content-Length") or 0)
                total = downloaded + chunk_len
                t0 = time.time()
                last_pct = -10
                with open(part, mode) as fh:
                    while True:
                        if cancel_event.is_set():
                            raise InterruptedError("download cancelled")
                        chunk = resp.read(256 * 1024)
                        if not chunk:
                            break
                        fh.write(chunk)
                        downloaded += len(chunk)
                        if total:
                            pct = int(100 * downloaded / total)
                            if pct >= last_pct + 10:
                                last_pct = pct
                                mb = downloaded / 1e6
                                speed = (downloaded - (existing if mode == "ab" else 0)) / 1e6 / max(time.time() - t0, 0.01)
                                log_fn("%s: %d%% (%.0f/%.0f MB, %.1f MB/s)" % (dest_path.name, pct, mb, total / 1e6, speed))
            import hashlib as _hl
            digest = _hl.sha256()
            with open(part, "rb") as fh:
                for block in iter(lambda: fh.read(1024 * 1024), b""):
                    digest.update(block)
            actual = digest.hexdigest()
            if expected_sha256 and actual != expected_sha256:
                try:
                    part.unlink()
                except OSError:
                    pass
                raise RuntimeError(
                    "SHA-256 checksum mismatch for %s (got %s, expected %s); partial file deleted, please retry"
                    % (dest_path.name, actual, expected_sha256)
                )
            dest_path.parent.mkdir(parents=True, exist_ok=True)
            os.replace(part, dest_path)
            log_fn("verified sha256 and installed %s" % dest_path.name)
            return str(dest_path)
        except InterruptedError:
            raise
        except RuntimeError:
            raise
        except Exception as exc:
            code = getattr(exc, "code", None)
            attempts.append("%s -> %s" % (url, ("HTTP %s" % code) if code else str(exc)[:200]))
            continue
    raise RuntimeError("all download candidates failed: " + "; ".join(attempts))


def _dir_size_gb(path):
    total = 0
    try:
        for entry in Path(path).rglob("*"):
            try:
                if entry.is_file() and not entry.is_symlink():
                    total += entry.stat().st_size
            except OSError:
                pass
    except OSError:
        pass
    return round(total / 1e9, 2)


# strictly whitelisted MT-Real2Sim resources — nothing else may ever be removed
CLEANUP_CONTAINERS = ["isaac_nav_isaac62", "isaac_rua_arm62", "isaac_nav_ros2"]
CLEANUP_IMAGES = ["r2s2r-isaac:6.2.0", "isaac_nav_ros2:jazzy"]
CLEANUP_VOLUME_PREFIXES = ("isaac62-", "isaac62_")


def _docker_lines(args, timeout=10):
    rc, out = _run(["docker"] + args, timeout=timeout)
    if rc != 0:
        return []
    return [ln for ln in out.splitlines() if ln.strip()]


def disk_usage_report():
    images = []
    for img in CLEANUP_IMAGES:
        lines = _docker_lines(["images", "--format", "{{.Repository}}:{{.Tag}} {{.Size}}", "--filter", "reference=%s" % img])
        present = any(ln.split(" ", 1)[0] == img for ln in lines)
        size_str = ""
        for ln in lines:
            if ln.split(" ", 1)[0] == img:
                size_str = ln.split(" ", 1)[1] if " " in ln else ""
        images.append({"name": img, "present": present, "size": size_str})
    volumes = []
    for vol in _docker_lines(["volume", "ls", "--format", "{{.Name}}"]):
        if vol.startswith(CLEANUP_VOLUME_PREFIXES):
            volumes.append(vol)
    dataset_gb = _dir_size_gb(REPO / "dataset") if (REPO / "dataset").is_dir() else 0.0
    models_gb = _dir_size_gb(REPO / "models") if (REPO / "models").is_dir() else 0.0
    return {
        "images": images,
        "volumes": volumes,
        "volume_count": len(volumes),
        "dataset_gb": dataset_gb,
        "models_gb": models_gb,
        "reclaimable_caches_gb": None if not volumes else 0.0,
        "reclaimable_uninstall_gb": None,
        "note": "exact byte sizes for docker images/volumes are reported by docker; dataset/models measured directly",
    }


def run_cleanup(mode):
    """Remove strictly whitelisted MT-Real2Sim docker resources. Never touches repo code,
    dataset/, models/, or any non-whitelisted docker object. Returns list of action lines."""
    actions = []
    if mode not in ("caches", "uninstall"):
        raise ValueError("invalid cleanup mode")

    def dock(args, label):
        rc, out = _run(["docker"] + args, timeout=60)
        actions.append("%s -> rc=%s" % (label, rc))
        return rc

    if mode == "caches":
        for name in CLEANUP_CONTAINERS:
            rc, out = _run(["docker", "inspect", "-f", "{{.State.Status}}", name], timeout=8)
            if rc == 0 and out.strip() in ("exited", "created", "dead"):
                dock(["rm", name], "remove stopped container " + name)
        for vol in _docker_lines(["volume", "ls", "--format", "{{.Name}}"]):
            if vol.startswith(CLEANUP_VOLUME_PREFIXES):
                dock(["volume", "rm", vol], "remove cache volume " + vol)
        actions.append("caches cleaned; images, dataset/ and models/ preserved")
        return actions

    # uninstall
    for name in CLEANUP_CONTAINERS:
        rc, _out = _run(["docker", "inspect", name], timeout=8)
        if rc == 0:
            dock(["rm", "-f", name], "remove container " + name)
    for img in CLEANUP_IMAGES:
        rc, _out = _run(["docker", "image", "inspect", img], timeout=8)
        if rc == 0:
            dock(["rmi", img], "remove image " + img)
    for vol in _docker_lines(["volume", "ls", "--format", "{{.Name}}"]):
        if vol.startswith(CLEANUP_VOLUME_PREFIXES):
            dock(["volume", "rm", vol], "remove volume " + vol)
    for f in (DESKTOP_FILE, LAUNCHER_FILE):
        try:
            if f.exists():
                f.unlink()
                actions.append("removed " + str(f))
        except OSError as exc:
            actions.append("could not remove %s: %s" % (f, exc))
    actions.append("uninstall complete; repo code, dataset/ and models/ preserved")
    return actions


# ---------------------------------------------------------------- install planner

def compute_plan(sel, pf):
    tracks = sel.get("tracks", {})
    ons2 = bool(tracks.get("ons2"))
    rua = bool(tracks.get("rua"))
    converter = bool(tracks.get("converter"))
    force = bool(sel.get("force_rebuild"))
    steps = []
    blockers = []

    def add(sid, en, zh, already, gb):
        steps.append({"id": sid, "title_en": en, "title_zh": zh,
                      "status": "already_ready" if already else "will_run",
                      "est_download_gb": 0 if already else gb})

    py_missing = bool(pf["python"]["missing"]) or (converter and not pf["python"]["converter_deps"])
    add("python_deps", "Host Python packages", "主机 Python 依赖", not py_missing, 0.05)

    assets_missing = not pf["assets"]["inspection_rm_v2_gaussroot"]
    add("init_assets", "Dataset & asset directories", "数据集与资产目录", not assets_missing, 0.8)

    isaac_ready = pf["images"]["r2s2r_isaac_62"] and not force
    add("build_isaac", "Isaac Sim 6.2 image (r2s2r-isaac:6.2.0)", "Isaac Sim 6.2 镜像（r2s2r-isaac:6.2.0）", isaac_ready, 12.0)

    if ons2:
        ros2_ready = pf["images"]["isaac_nav_ros2_jazzy"] and not force
        add("build_ros2", "ROS 2 Jazzy image (isaac_nav_ros2:jazzy)", "ROS 2 Jazzy 镜像（isaac_nav_ros2:jazzy）", ros2_ready, 3.0)

    if rua:
        models_ready = pf["assets"]["fast_rua_4b"] and pf["assets"]["sam3"]
        add("download_rua_models", "Fast-RUA-4B-SFT + SAM3 model weights", "Fast-RUA-4B-SFT 与 SAM3 模型权重", models_ready, 10.0)

    add("x11_and_shortcut", "X11 access & desktop shortcut", "X11 授权与桌面快捷方式", False, 0.0)

    total_gb = round(sum(st["est_download_gb"] for st in steps if st["status"] == "will_run"), 2)
    docker = pf["docker"]
    if not docker["installed"]:
        blockers.append({"id": "docker_missing", "en": "Docker is not installed.", "zh": "未安装 Docker。"})
    elif not docker["daemon_accessible"]:
        blockers.append({"id": "docker_access", "en": "Docker daemon is not accessible (check permissions or start the service).", "zh": "无法访问 Docker 守护进程（检查权限或启动服务）。"})
    if not (pf["gpu"]["detected"] and pf["gpu"]["driver_ok"]):
        blockers.append({"id": "driver", "en": "NVIDIA driver >= %s is required." % ".".join(str(x) for x in MIN_DRIVER), "zh": "需要 NVIDIA 驱动 >= %s。" % ".".join(str(x) for x in MIN_DRIVER)})
    if ons2 and not sel.get("accept_data_license"):
        blockers.append({"id": "license", "en": "The CC BY-NC-SA 4.0 data license must be accepted for ONS2 scene assets.", "zh": "使用 ONS2 场景资产前需同意 CC BY-NC-SA 4.0 数据授权。"})
    disk_ok = pf["disk"]["repo_free_gb"] >= max(10.0, total_gb * 1.3)
    return {"steps": steps, "total_download_gb": total_gb, "disk_ok": disk_ok, "blockers": blockers}

# ---------------------------------------------------------------- install worker

class InstallWorker:
    def __init__(self):
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        self.running = False
        self.cancelled = False
        self.cancel_event = threading.Event()
        self.error = ""
        self.current_step = ""
        self.steps = []
        self.logs = deque(maxlen=1000)
        self.proc = None
        self.done = False

    def log(self, line):
        ts = time.strftime("%H:%M:%S")
        with self.lock:
            self.logs.append("[%s] %s" % (ts, line.rstrip()))

    def start(self, sel, plan, hf_token):
        with self.lock:
            if self.running:
                return False
            self.reset()
            self.running = True
        t = threading.Thread(target=self._run_all, args=(sel, plan, hf_token), daemon=True)
        t.start()
        return True

    def cancel(self):
        with self.lock:
            self.cancelled = True
            self.cancel_event.set()
            proc = self.proc
        if proc and proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        self.log("cancel requested")

    def _spawn(self, cmd, env=None, cwd=None):
        self.log("$ " + " ".join(str(c) for c in cmd))
        proc = subprocess.Popen(
            [str(c) for c in cmd],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            cwd=str(cwd or REPO), env=env, start_new_session=True,
        )
        with self.lock:
            self.proc = proc
        assert proc.stdout is not None
        for line in proc.stdout:
            self.log(line)
            if self.cancelled:
                break
        rc = proc.wait()
        return rc

    def _run_all(self, sel, plan, hf_token):
        mirror = sel.get("mirror", "global")
        env = dict(os.environ)
        if mirror == "china":
            env["PIP_INDEX_URL"] = "https://pypi.tuna.tsinghua.edu.cn/simple"
            env["HF_ENDPOINT"] = "https://hf-mirror.com"
        if hf_token:
            env["HF_TOKEN"] = hf_token  # memory only — never written to disk or logs
        try:
            for st in plan["steps"]:
                if self.cancelled:
                    break
                with self.lock:
                    self.current_step = st["id"]
                    for s in self.steps:
                        if s["id"] == st["id"]:
                            s["state"] = "running"
                if st["status"] == "already_ready":
                    self.log("skip (already ready): " + st["title_en"])
                    self._mark(st["id"], "skipped")
                    continue
                rc = self._run_step(st["id"], sel, env)
                if self.cancelled:
                    self._mark(st["id"], "cancelled")
                    break
                if rc != 0:
                    self.error = "step failed: %s (exit %s)" % (st["id"], rc)
                    self._mark(st["id"], "failed")
                    self.log(self.error)
                    break
                self._mark(st["id"], "done")
        except Exception as exc:
            self.error = str(exc)
            self.log("worker error: " + self.error)
        finally:
            with self.lock:
                self.running = False
                self.done = True
                self.current_step = ""
            _write_state({"last_install": {"done": self.done, "error": self.error, "ts": int(time.time())}})

    def _download_release_assets(self, sel, env):
        tracks = sel.get("tracks", {})
        wanted = set()
        if tracks.get("ons2"):
            wanted.add("ons2")
        if tracks.get("rua"):
            wanted.add("rua")
        mirror = sel.get("mirror", "global")
        custom_base = (sel.get("asset_mirror_base") or os.environ.get("MT_ASSET_MIRROR_BASE") or "").strip().rstrip("/")
        failures = 0
        saw_404_only = True
        for asset in load_asset_manifest():
            if asset.get("track") not in wanted:
                continue
            dest = REPO / "dataset" / asset["name"]
            if dest.exists():
                continue
            urls = []
            if custom_base:
                urls.append(custom_base + "/" + asset["name"])
            if mirror == "china":
                urls.append(asset.get("china_mirror_url", ""))
                urls.append(asset.get("github_url", ""))
            else:
                urls.append(asset.get("github_url", ""))
            urls = [u for u in urls if u]
            self.log("auto-downloading %s (%s MB, %s)" % (asset["name"], asset.get("size_mb", "?"), asset.get("license", "")))
            try:
                download_with_resume_and_verify(urls, dest, asset.get("sha256", ""), self.log, self.cancel_event)
            except InterruptedError:
                self.log("asset download cancelled")
                return 1
            except Exception as exc:
                msg = str(exc)
                failures += 1
                if "HTTP 404" not in msg:
                    saw_404_only = False
                self.log("WARN: could not auto-download %s: %s" % (asset["name"], msg[:300]))
        if failures:
            if saw_404_only:
                self.log("WARN: release assets are not yet uploaded to GitHub Releases (HTTP 404). "
                         "Download them manually when published, or drop the .usdz files into dataset/ and rerun this step.")
            else:
                self.log("WARN: some assets could not be downloaded automatically; you can drop the .usdz files into dataset/ and rerun this step.")
        return 0

    def _mark(self, sid, state):
        with self.lock:
            for s in self.steps:
                if s["id"] == sid:
                    s["state"] = state

    def _run_step(self, sid, sel, env):
        if sid == "python_deps":
            pkgs = []
            try:
                import yaml  # noqa
            except Exception:
                pkgs.append("pyyaml")
            if sel.get("tracks", {}).get("converter"):
                for mod, pkg in (("numpy", "numpy"), ("plyfile", "plyfile"), ("PIL", "pillow"), ("opencv-python", "opencv-python-headless")):
                    try:
                        __import__(mod if mod != "opencv-python" else "cv2")
                    except Exception:
                        pkgs.append(pkg)
            if not pkgs:
                self.log("python deps already present")
                return 0
            return self._spawn([sys.executable, "-m", "pip", "install", "--user"] + pkgs, env=env)

        if sid == "init_assets":
            cmd = ["bash", "scripts/setup.sh", "--init-assets"]
            adir = (sel.get("assets_dir") or "").strip()
            if adir:
                cmd += ["--assets-dir", adir]
            rc = self._spawn(cmd, env=env)
            if rc != 0 or self.cancelled:
                return rc
            return self._download_release_assets(sel, env)

        if sid == "build_isaac":
            return self._spawn(["bash", "scripts/setup.sh", "--build-isaac"], env=env)

        if sid == "build_ros2":
            cmd = ["bash", "scripts/setup.sh", "--build-ros2"]
            if sel.get("force_rebuild"):
                cmd.append("--no-pull")
            return self._spawn(cmd, env=env)

        if sid == "download_rua_models":
            try:
                import huggingface_hub  # noqa
            except Exception:
                rc = self._spawn([sys.executable, "-m", "pip", "install", "--user", "huggingface_hub"], env=env)
                if rc != 0:
                    return rc
            script = (
                "import sys\n"
                "from huggingface_hub import snapshot_download\n"
                "ok = True\n"
                "for repo in ['Haodong082399/Fast-RUA-4B-SFT', 'facebook/sam3']:\n"
                "    try:\n"
                "        p = snapshot_download(repo)\n"
                "        print('downloaded', repo, '->', p, flush=True)\n"
                "    except Exception as e:\n"
                "        msg = str(e)\n"
                "        if 'sam3' in repo and ('401' in msg or '403' in msg or 'gated' in msg.lower() or 'Unauthorized' in msg):\n"
                "            print('SAM3_ACCESS_NEEDED: facebook/sam3 is a gated model. Request access at https://huggingface.co/facebook/sam3 and rerun with an HF token.', flush=True)\n"
                "        else:\n"
                "            print('download failed for %s: %s' % (repo, msg[:400]), flush=True)\n"
                "            ok = False\n"
                "sys.exit(0 if ok else 1)\n"
            )
            return self._spawn([sys.executable, "-c", script], env=env)

        if sid == "x11_and_shortcut":
            if os.environ.get("DISPLAY"):
                rc, out = _run(["xhost", "+local:docker"], timeout=5)
                self.log("xhost +local:docker -> rc=%s" % rc)
            else:
                self.log("headless session — skipping xhost (use X forwarding or run on the desktop)")
            if sel.get("create_shortcut"):
                msg = create_desktop_shortcut()
                self.log(msg)
            return 0

        self.log("unknown step: " + sid)
        return 1

    def status(self):
        with self.lock:
            total = len(self.steps) or 1
            terminal = sum(1 for s in self.steps if s.get("state") in ("done", "skipped", "failed", "cancelled"))
            return {
                "running": self.running,
                "cancelled": self.cancelled,
                "done": self.done,
                "current_step": self.current_step,
                "steps": list(self.steps),
                "progress_pct": round(100 * terminal / total),
                "logs": list(self.logs)[-300:],
                "error": self.error,
            }


def create_desktop_shortcut():
    """Write the .desktop entry and helper launcher. Returns a status message."""
    try:
        LAUNCHER_FILE.parent.mkdir(parents=True, exist_ok=True)
        LAUNCHER_FILE.write_text(
            "#!/usr/bin/env bash\n"
            "# MT-Real2Sim Web Console launcher\n"
            "cd \"%s\" || exit 1\n"
            "if ! curl -fsS -o /dev/null --max-time 2 http://127.0.0.1:8766/; then\n"
            "  nohup python3 webui/server.py --port 8766 >/tmp/mt_real2sim_webui.log 2>&1 &\n"
            "  sleep 3\n"
            "fi\n"
            "xdg-open http://127.0.0.1:8766/ 2>/dev/null || true\n" % REPO
        )
        LAUNCHER_FILE.chmod(0o755)
        DESKTOP_FILE.parent.mkdir(parents=True, exist_ok=True)
        DESKTOP_FILE.write_text(
            "[Desktop Entry]\n"
            "Type=Application\n"
            "Name=MT-Real2Sim Web Console\n"
            "Comment=Launch the MT-Real2Sim ONS2 + Fast-RUA Web Console\n"
            "Exec=%s\n"
            "Icon=%s\n"
            "Terminal=false\n"
            "Categories=Development;Science;\n" % (LAUNCHER_FILE, REPO / "asset" / "display" / "mt_r2st_logo.jpg")
        )
        return "desktop shortcut created: %s" % DESKTOP_FILE
    except Exception as exc:
        return "desktop shortcut failed: %s" % exc

WORKER = InstallWorker()

# ---------------------------------------------------------------- embedded SPA

PAGE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>MT-Real2Sim Setup Wizard</title>
<style>
:root{--ink:#0b1220;--muted:#526074;--line:#dbe4ef;--blue:#2563eb;--wash:#f5f8fc;--green:#11845b;--amber:#b98500;--red:#cf3f4f}
*{box-sizing:border-box}body{margin:0;background:var(--wash);color:var(--ink);font-family:Inter,ui-sans-serif,system-ui,-apple-system,"Segoe UI",Arial,"PingFang SC","Microsoft YaHei",sans-serif;line-height:1.55}
.container{width:min(980px,calc(100% - 36px));margin:0 auto}
.topbar{position:sticky;top:0;z-index:10;background:rgba(255,255,255,.9);backdrop-filter:blur(14px);border-bottom:1px solid var(--line)}
.topbar-inner{display:flex;align-items:center;gap:14px;height:60px}
.brand{font-weight:850;letter-spacing:-.02em}.brand b{color:var(--blue);font-size:11px;border:1px solid #bcd0f6;background:#eff5ff;border-radius:999px;padding:2px 8px;margin-left:6px;vertical-align:2px}
.spacer{flex:1}
button{font-family:inherit}
.btn{display:inline-flex;align-items:center;gap:7px;border:1px solid var(--line);background:white;border-radius:11px;padding:9px 14px;font-weight:800;font-size:13px;cursor:pointer;color:var(--ink)}
.btn.primary{background:var(--blue);border-color:var(--blue);color:white}
.btn.danger{background:var(--red);border-color:var(--red);color:white}
.btn:disabled{opacity:.45;cursor:not-allowed}
.langswitch{display:flex;border:1px solid var(--line);border-radius:999px;overflow:hidden}
.langswitch button{border:0;background:transparent;padding:7px 11px;cursor:pointer;font-weight:800;color:var(--muted)}
.langswitch button.active{background:var(--ink);color:white}
.stepper{display:flex;gap:8px;margin:26px 0 20px}
.step-pill{flex:1;text-align:center;padding:10px 6px;border-radius:12px;border:1px solid var(--line);background:white;font-weight:800;font-size:12.5px;color:var(--muted)}
.step-pill.active{border-color:var(--blue);color:var(--blue);box-shadow:0 6px 18px rgba(37,99,235,.13)}
.step-pill.done{color:var(--green);border-color:#bfe3d2}
.card{background:white;border:1px solid var(--line);border-radius:18px;padding:20px;margin-bottom:16px}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:14px}
@media(max-width:760px){.grid2{grid-template-columns:1fr}.step-pill{font-size:10.5px}}
.probe{display:flex;align-items:flex-start;gap:12px}
.probe .icon{font-size:19px;line-height:1.2}
.pill{display:inline-block;font-size:11px;font-weight:850;border-radius:999px;padding:3px 10px}
.pill.pass{background:#e8f7ef;color:var(--green);border:1px solid #bfe3d2}
.pill.warn{background:#fdf6e3;color:var(--amber);border:1px solid #ead9a8}
.pill.fail{background:#fdeaea;color:var(--red);border:1px solid #f3c2c7}
.kv{font-size:13px;color:var(--muted);margin-top:3px}
.fixcmd{display:flex;align-items:center;gap:8px;margin-top:8px;background:#0e1726;color:#d7e2f2;border-radius:10px;padding:8px 11px;font-family:ui-monospace,Menlo,Consolas,monospace;font-size:12px}
.fixcmd .cp{margin-left:auto;border:1px solid #34455e;background:#17243a;color:#dbeafe;border-radius:7px;padding:3px 8px;font-size:10.5px;font-weight:800;cursor:pointer}
h2{font-size:22px;margin:4px 0 12px;letter-spacing:-.02em}
h3{font-size:15px;margin:0 0 8px}
.choice{display:flex;align-items:flex-start;gap:10px;border:1px solid var(--line);border-radius:13px;padding:13px;cursor:pointer;background:#fbfdff}
.choice:hover{border-color:#9db8e7}
.choice input{margin-top:3px}
.choice b{display:block;font-size:14px}
.choice span{font-size:12.5px;color:var(--muted)}
.row{display:flex;gap:12px;flex-wrap:wrap;align-items:center}
input[type=text],input[type=password]{border:1px solid var(--line);border-radius:10px;padding:9px 11px;font-size:13px;font-family:inherit;width:100%}
.field{margin:10px 0}
.field label{display:block;font-size:12.5px;font-weight:750;margin-bottom:4px;color:var(--muted)}
.step-item{display:flex;align-items:center;gap:10px;padding:9px 4px;border-bottom:1px solid #eef2f7;font-size:14px}
.step-item:last-child{border-bottom:0}
.st-ico{width:22px;text-align:center}
.logbox{background:#0e1726;color:#c9d8ee;border-radius:14px;padding:14px;font-family:ui-monospace,Menlo,Consolas,monospace;font-size:11.5px;line-height:1.5;height:280px;overflow-y:auto;white-space:pre-wrap;word-break:break-all}
.progress{height:10px;border-radius:999px;background:#e8eef5;overflow:hidden;margin:12px 0}
.progress>div{height:100%;background:linear-gradient(90deg,var(--blue),#0891b2);border-radius:999px;transition:width .4s}
.hidden{display:none!important}
.banner{border-radius:13px;padding:12px 14px;font-size:13px;font-weight:700;margin:10px 0}
.banner.err{background:#fdeaea;color:var(--red);border:1px solid #f3c2c7}
.banner.ok{background:#e8f7ef;color:var(--green);border:1px solid #bfe3d2}
.big-launch{font-size:17px;padding:15px 22px;border-radius:14px}
.tips{font-size:13px;color:var(--muted);margin-top:12px}
.tips code{background:#eef3fa;border-radius:6px;padding:2px 6px;font-size:12px}
.drawer-overlay{position:fixed;inset:0;background:rgba(11,18,32,.45);z-index:40;display:flex;align-items:center;justify-content:center}
.drawer{background:white;border-radius:18px;width:min(560px,calc(100% - 32px));max-height:86vh;overflow-y:auto;padding:20px 22px;box-shadow:0 24px 70px rgba(11,18,32,.35)}
.drawer h3{font-size:17px;margin:0 0 4px}
.disk-row{display:flex;justify-content:space-between;padding:7px 2px;border-bottom:1px solid #eef2f7;font-size:13px}
.disk-row b{font-variant-numeric:tabular-nums}
.modal-overlay{position:fixed;inset:0;background:rgba(11,18,32,.55);z-index:60;display:flex;align-items:center;justify-content:center}
.modal{background:white;border-radius:16px;width:min(440px,calc(100% - 40px));padding:20px 22px;box-shadow:0 24px 70px rgba(11,18,32,.4)}
.modal p{font-size:13.5px;color:var(--muted);margin:6px 0 16px}
</style>
</head>
<body>
<nav class="topbar"><div class="container topbar-inner">
  <span class="brand">MT-Real2Sim Setup Wizard<b>v0.2.1</b></span>
  <div class="spacer"></div>
  <button class="btn" onclick="openCleanup()" data-i18n="cleanupBtn">Disk & Cleanup</button>
  <button class="btn" id="refreshBtn" onclick="runPreflight()" data-i18n="refresh">Refresh Check</button>
  <div class="langswitch"><button id="langEn" onclick="setLang('en')">EN</button><button id="langZh" onclick="setLang('zh')">中文</button></div>
</div></nav>

<div class="container">
  <div class="stepper" id="stepper">
    <div class="step-pill active" data-step="1"><span data-i18n="st1">1. System Check</span></div>
    <div class="step-pill" data-step="2"><span data-i18n="st2">2. Select Modules</span></div>
    <div class="step-pill" data-step="3"><span data-i18n="st3">3. Install Progress</span></div>
    <div class="step-pill" data-step="4"><span data-i18n="st4">4. Launch</span></div>
  </div>
  <div id="banner" class="banner err hidden"></div>

  <!-- STEP 1 -->
  <section id="sec1">
    <div class="card"><h2 data-i18n="t1title">System Check</h2>
      <div id="probes" class="grid2"><div class="kv" data-i18n="probing">Probing system…</div></div>
      <div class="row" style="margin-top:14px">
        <button class="btn primary" id="toStep2" onclick="gotoStep(2)" data-i18n="next2">Continue to Module Selection</button>
      </div>
    </div>
  </section>

  <!-- STEP 2 -->
  <section id="sec2" class="hidden">
    <div class="card"><h2 data-i18n="t2title">Select Modules</h2>
      <div class="grid2">
        <label class="choice"><input type="checkbox" id="trkOns2" checked onchange="updatePlan()"><div><b data-i18n="trkOns2T">ONS2 Mobile Navigation</b><span data-i18n="trkOns2D">RM arena scene, ROS 2 Jazzy image, waypoint missions</span></div></label>
        <label class="choice"><input type="checkbox" id="trkRua" checked onchange="updatePlan()"><div><b data-i18n="trkRuaT">Fast-RUA Tabletop Manipulation</b><span data-i18n="trkRuaD">Franka arm sim, VLM/SAM3 model weights, scanned tabletop</span></div></label>
        <label class="choice"><input type="checkbox" id="trkConv" onchange="updatePlan()"><div><b data-i18n="trkConvT">Q9000 Converter Tools</b><span data-i18n="trkConvD">Python deps for scan-to-sim scene conversion</span></div></label>
      </div>
      <h3 style="margin-top:18px" data-i18n="mirrorT">Download Mirror</h3>
      <div class="grid2">
        <label class="choice"><input type="radio" name="mirror" value="global" checked onchange="updatePlan()"><div><b data-i18n="mirrorG">Global (default)</b><span>PyPI · HuggingFace · nvcr.io</span></div></label>
        <label class="choice"><input type="radio" name="mirror" value="china" onchange="updatePlan()"><div><b data-i18n="mirrorC">China Mirror</b><span data-i18n="mirrorCD">Tsinghua PyPI · hf-mirror.com</span></div></label>
      </div>
      <div class="field"><label data-i18n="assetDirL">Local assets directory (optional — folder containing downloaded .usdz files)</label>
        <input type="text" id="assetsDir" placeholder="./dataset" onchange="updatePlan()"></div>
      <div class="field hidden" id="hfField"><label data-i18n="hfL">HuggingFace token (memory only, never saved — needed for gated facebook/sam3)</label>
        <input type="password" id="hfToken" placeholder="hf_…" autocomplete="off">
        <div style="margin-top:6px;padding:8px 10px;border-radius:8px;background:#fffbeb;border:1px solid #fde68a;font-size:12px;color:#78350f;line-height:1.5" data-i18n-html="hfGuide"><b>VLM vs. SAM3 access:</b> <code>Fast-RUA-4B-SFT</code> downloads publicly with no token. <code>facebook/sam3</code> is gated by Meta: (1) request free access at <a href="https://huggingface.co/facebook/sam3" target="_blank" rel="noopener">huggingface.co/facebook/sam3</a>, (2) create a Read token at <a href="https://huggingface.co/settings/tokens" target="_blank" rel="noopener">HuggingFace Tokens</a>, (3) paste it above. Leaving it blank still installs everything else — rerun once approved.</div></div>
      <div class="row" style="margin-top:12px">
        <label class="choice" style="flex:1"><input type="checkbox" id="createShortcut" checked><div><b data-i18n="scutT">Create Desktop Shortcut</b><span data-i18n="scutD">Adds an MT-Real2Sim launcher to your applications menu</span></div></label>
        <label class="choice" style="flex:1"><input type="checkbox" id="acceptLicense" onchange="updatePlan()"><div><b data-i18n="licT">I accept CC BY-NC-SA 4.0</b><span data-i18n="licD">Required for the scanned scene &amp; robot data assets</span></div></label>
      </div>
      <div id="planPreview" class="kv" style="margin-top:12px"></div>
      <div class="row" style="margin-top:14px">
        <button class="btn" onclick="gotoStep(1)" data-i18n="back">Back</button>
        <button class="btn primary" id="startInstall" onclick="startInstall()" data-i18n="startInst">Start Installation</button>
      </div>
    </div>
  </section>

  <!-- STEP 3 -->
  <section id="sec3" class="hidden">
    <div class="card"><h2 data-i18n="t3title">Install Progress</h2>
      <div id="stepList"></div>
      <div class="progress"><div id="pbar" style="width:0%"></div></div>
      <div class="logbox" id="logbox"></div>
      <div class="row" style="margin-top:12px">
        <button class="btn danger" id="cancelBtn" onclick="cancelInstall()" data-i18n="cancel">Cancel</button>
        <button class="btn" onclick="copyDiag(this)" data-i18n="copyDiag">Copy Diagnostic Report</button>
      </div>
    </div>
  </section>

  <!-- STEP 4 -->
  <section id="sec4" class="hidden">
    <div class="card"><h2 data-i18n="t4title">Launch</h2>
      <div class="banner ok" data-i18n="doneMsg">Setup is complete — everything is ready.</div>
      <div class="row">
        <button class="btn primary big-launch" onclick="launchWebui(this)" data-i18n="launchBtn">Launch MT-Real2Sim Web Console (:8766)</button>
        <button class="btn" onclick="mkShortcut(this)" data-i18n="mkShortcut">Create Desktop Icon</button>
        <button class="btn" onclick="openCleanup()" data-i18n="cleanupBtn">Disk & Cleanup</button>
      </div>
      <div class="tips" data-i18n-html="tipsHtml">
        ONS2: pick the <code>inspection_rm</code> scene + a robot and click Launch. Fast-RUA: open the <code>#rua</code> tab and run the <code>real_table</code> scanned tabletop task.
      </div>
    </div>
  </section>
</div>

<div id="cleanupDrawer" class="drawer-overlay hidden" onclick="if(event.target===this)closeCleanup()">
  <div class="drawer">
    <h3 data-i18n="cleanupTitle">Disk & Cleanup</h3>
    <div class="kv" data-i18n="cleanupSub">MT-Real2Sim Docker images, cache volumes and local asset sizes.</div>
    <div id="diskBreakdown" style="margin:12px 0"><div class="kv" data-i18n="loading">Loading…</div></div>
    <div class="row">
      <button class="btn" onclick="confirmCleanup('caches')" data-i18n="cleanCaches">Clean Shader/Sim Caches</button>
      <button class="btn danger" onclick="confirmCleanup('uninstall')" data-i18n="uninstallBtn">Uninstall Images & Volumes</button>
      <div class="spacer"></div>
      <button class="btn" onclick="closeCleanup()" data-i18n="close">Close</button>
    </div>
    <div id="cleanupResult" class="kv" style="margin-top:10px;white-space:pre-wrap"></div>
  </div>
</div>
<div id="confirmModal" class="modal-overlay hidden">
  <div class="modal">
    <h3 id="confirmTitle"></h3>
    <p id="confirmBody"></p>
    <div class="row">
      <button class="btn danger" id="confirmYes" onclick="runCleanupConfirmed(this)"></button>
      <button class="btn" onclick="document.getElementById('confirmModal').classList.add('hidden')" data-i18n="cancel2">Cancel</button>
    </div>
  </div>
</div>

<script>
const I18N = {
en:{refresh:'Refresh Check',st1:'1. System Check',st2:'2. Select Modules',st3:'3. Install Progress',st4:'4. Launch',t1title:'System Check',probing:'Probing system…',next2:'Continue to Module Selection',t2title:'Select Modules',trkOns2T:'ONS2 Mobile Navigation',trkOns2D:'RM arena scene, ROS 2 Jazzy image, waypoint missions',trkRuaT:'Fast-RUA Tabletop Manipulation',trkRuaD:'Franka arm sim, VLM/SAM3 model weights, scanned tabletop',trkConvT:'Q9000 Converter Tools',trkConvD:'Python deps for scan-to-sim scene conversion',mirrorT:'Download Mirror',mirrorG:'Global (default)',mirrorC:'China Mirror',mirrorCD:'Tsinghua PyPI · hf-mirror.com',assetDirL:'Local assets directory (optional — folder containing downloaded .usdz files)',hfL:'HuggingFace token (memory only, never saved — needed for gated facebook/sam3)',hfGuide:'<b>VLM vs. SAM3 access:</b> <code>Fast-RUA-4B-SFT</code> downloads publicly with no token. <code>facebook/sam3</code> is gated by Meta: (1) request free access at <a href="https://huggingface.co/facebook/sam3" target="_blank" rel="noopener">huggingface.co/facebook/sam3</a>, (2) create a Read token at <a href="https://huggingface.co/settings/tokens" target="_blank" rel="noopener">HuggingFace Tokens</a>, (3) paste it above. Leaving it blank still installs everything else — rerun once approved.',scutT:'Create Desktop Shortcut',scutD:'Adds an MT-Real2Sim launcher to your applications menu',licT:'I accept CC BY-NC-SA 4.0',licD:'Required for the scanned scene & robot data assets',back:'Back',startInst:'Start Installation',t3title:'Install Progress',cancel:'Cancel',copyDiag:'Copy Diagnostic Report',t4title:'Launch',doneMsg:'Setup is complete — everything is ready.',launchBtn:'Launch MT-Real2Sim Web Console (:8766)',mkShortcut:'Create Desktop Icon',tipsHtml:'ONS2: pick the <code>inspection_rm</code> scene + a robot and click Launch. Fast-RUA: open the <code>#rua</code> tab and run the <code>real_table</code> scanned tabletop task. 60-second first-run demos: use the <code>60s First-Run Demo: RM Arena Patrol</code> button on the ONS2 tab or <code>60s First-Run Demo: Tabletop Grasp</code> in the RUA workspace.',pass:'OK',warn:'Check',fail:'Missing',copy:'Copy',copied:'Copied',est:'Estimated download',ready:'already ready',willrun:'will install',blocked:'Resolve the blockers above before installing.',planReady:'Plan ready.',launched:'Web Console is starting — opening ',launchFail:'Could not start the Web Console; see /tmp/mt_real2sim_webui.log',shortcutOk:'Desktop icon created.',diagCopied:'Diagnostic report copied.',running:'running',done:'done',skipped:'skipped',failed:'failed',cancelled:'cancelled',wait:'waiting',cleanupBtn:'Disk & Cleanup',cleanupTitle:'Disk & Cleanup',cleanupSub:'MT-Real2Sim Docker images, cache volumes and local asset sizes. Repo code, dataset/ and models/ are never touched.',loading:'Loading…',cleanCaches:'Clean Shader/Sim Caches',uninstallBtn:'Uninstall Images & Volumes',close:'Close',cancel2:'Cancel',confirmCachesT:'Clean simulation caches?',confirmCachesB:'This removes stopped MT-Real2Sim containers and isaac62-* shader/sim cache volumes. Docker images, dataset/ and models/ are preserved.',confirmUninstallT:'Uninstall MT-Real2Sim images?',confirmUninstallB:'This removes the MT-Real2Sim containers, both Docker images, isaac62-* volumes and the desktop shortcut. Repo code, dataset/ and models/ are preserved. You can reinstall anytime with this wizard.',confirmGo:'Yes, proceed',cleanupDone:'Cleanup finished.',cleanupFail:'Cleanup failed',firstRunTips:'60-second first-run demos: in the Web Console, use <code>60s First-Run Demo: RM Arena Patrol</code> on the ONS2 tab or <code>60s First-Run Demo: Tabletop Grasp</code> in the RUA workspace.'},
zh:{refresh:'重新检查',st1:'1. 系统检查',st2:'2. 选择模块',st3:'3. 安装进度',st4:'4. 启动',t1title:'系统检查',probing:'正在检测系统…',next2:'继续选择模块',t2title:'选择模块',trkOns2T:'ONS2 移动导航',trkOns2D:'RM 巡检场景、ROS 2 Jazzy 镜像、航点任务',trkRuaT:'Fast-RUA 桌面操作',trkRuaD:'Franka 机械臂仿真、VLM/SAM3 模型权重、扫描桌面',trkConvT:'Q9000 场景转换工具',trkConvD:'扫图转仿真场景所需的 Python 依赖',mirrorT:'下载镜像源',mirrorG:'国际源（默认）',mirrorC:'国内镜像',mirrorCD:'清华 PyPI · hf-mirror.com',assetDirL:'本地资产目录（可选——已下载 .usdz 文件所在目录）',hfL:'HuggingFace 令牌（仅内存使用，绝不落盘——门控模型 facebook/sam3 需要）',hfGuide:'<b>模型下载说明：</b><code>Fast-RUA-4B-SFT</code>（VLM）为公开权重，无需申请直接下载；<code>facebook/sam3</code> 为 Meta 门控权重，需自行免费申请：① 前往 <a href="https://huggingface.co/facebook/sam3" target="_blank" rel="noopener">huggingface.co/facebook/sam3</a> 同意协议提交申请；② 到 <a href="https://huggingface.co/settings/tokens" target="_blank" rel="noopener">HuggingFace Tokens</a> 创建 Read 令牌；③ 粘贴到上方输入框。暂未申请可留空，向导会照常完成其余安装，审核通过后重跑即可补下。',scutT:'创建桌面快捷方式',scutD:'在应用菜单中添加 MT-Real2Sim 启动器',licT:'我同意 CC BY-NC-SA 4.0 授权',licD:'扫描场景与机器人数据资产需要',back:'上一步',startInst:'开始安装',t3title:'安装进度',cancel:'取消',copyDiag:'复制诊断报告',t4title:'启动',doneMsg:'安装完成——一切就绪。',launchBtn:'启动 MT-Real2Sim Web 控制台（:8766）',mkShortcut:'创建桌面图标',tipsHtml:'ONS2：选择 <code>inspection_rm</code> 场景与机器人后点击启动。Fast-RUA：打开 <code>#rua</code> 标签页并运行 <code>real_table</code> 扫描桌面任务。60 秒一键试跑：使用 ONS2 标签页的 <code>60 秒一键试跑：RM 赛场巡检</code> 或 RUA 工作区的 <code>60 秒一键试跑：实景桌面抓取</code> 按钮。',pass:'正常',warn:'注意',fail:'缺失',copy:'复制',copied:'已复制',est:'预计下载量',ready:'已就绪',willrun:'将安装',blocked:'请先解决上述阻断项再安装。',planReady:'方案已就绪。',launched:'Web 控制台正在启动——正在打开 ',launchFail:'无法启动 Web 控制台，请查看 /tmp/mt_real2sim_webui.log',shortcutOk:'桌面图标已创建。',diagCopied:'诊断报告已复制。',running:'进行中',done:'完成',skipped:'已跳过',failed:'失败',cancelled:'已取消',wait:'等待',cleanupBtn:'磁盘清理与卸载',cleanupTitle:'磁盘清理与卸载',cleanupSub:'MT-Real2Sim Docker 镜像、缓存卷与本地资产占用。仓库代码、dataset/ 与 models/ 永远不会被触碰。',loading:'加载中…',cleanCaches:'清理着色器/仿真缓存',uninstallBtn:'卸载镜像与缓存卷',close:'关闭',cancel2:'取消',confirmCachesT:'清理仿真缓存？',confirmCachesB:'将移除已停止的 MT-Real2Sim 容器与 isaac62-* 着色器/仿真缓存卷。Docker 镜像、dataset/ 与 models/ 均会保留。',confirmUninstallT:'卸载 MT-Real2Sim 镜像？',confirmUninstallB:'将移除 MT-Real2Sim 容器、两个 Docker 镜像、isaac62-* 缓存卷与桌面快捷方式。仓库代码、dataset/ 与 models/ 均会保留，可随时通过本向导重新安装。',confirmGo:'确认执行',cleanupDone:'清理完成。',cleanupFail:'清理失败',firstRunTips:'60 秒一键试跑：在 Web 控制台中使用 ONS2 标签页的 <code>60 秒一键试跑：RM 赛场巡检</code> 或 RUA 工作区的 <code>60 秒一键试跑：实景桌面抓取</code>。'}
};
let lang='en';
function tr(k){return (I18N[lang]&&I18N[lang][k])||I18N.en[k]||k}
function setLang(next){
  lang=next==='zh'?'zh':'en';
  document.documentElement.lang=lang==='zh'?'zh-CN':'en';
  document.getElementById('langEn').classList.toggle('active',lang==='en');
  document.getElementById('langZh').classList.toggle('active',lang==='zh');
  document.querySelectorAll('[data-i18n]').forEach(el=>{el.textContent=tr(el.dataset.i18n)});
  document.querySelectorAll('[data-i18n-html]').forEach(el=>{el.innerHTML=tr(el.dataset.i18nHtml)});
  if(PF)renderProbes();
  if(PLAN)renderPlanPreview();
}

// ---------------- app logic ----------------
let PF=null, PLAN=null, pollTimer=null;

function showBanner(msg, isErr){
  const b=document.getElementById('banner');
  if(!msg){b.classList.add('hidden');return}
  b.textContent=msg;
  b.className='banner '+(isErr?'err':'ok');
}
function gotoStep(n){
  [1,2,3,4].forEach(i=>{
    document.getElementById('sec'+i).classList.toggle('hidden',i!==n);
    const pill=document.querySelector('.step-pill[data-step="'+i+'"]');
    pill.classList.toggle('active',i===n);
    pill.classList.toggle('done',i<n);
  });
  window.scrollTo({top:0,behavior:'smooth'});
}
async function api(url, payload){
  const opt= payload?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)}:{};
  const r=await fetch(url,opt);
  return r.json();
}
function pillCls(v){return v===true?'pass':(v==='warn'?'warn':'fail')}
function probeCard(icon,title,status,kv,fix){
  const pill='<span class="pill '+pillCls(status)+'">'+tr(status===true?'pass':(status==='warn'?'warn':'fail'))+'</span>';
  let fixHtml='';
  if(fix){fixHtml='<div class="fixcmd"><span>'+fix+'</span><button class="cp" onclick="cpText(this)">'+tr('copy')+'</button></div>'}
  return '<div class="probe"><div class="icon">'+icon+'</div><div style="flex:1"><b style="font-size:14px">'+title+'</b> '+pill+'<div class="kv">'+kv+'</div>'+fixHtml+'</div></div>';
}
function cpText(btn){
  const txt=btn.parentElement.querySelector('span').textContent;
  navigator.clipboard.writeText(txt).then(()=>{btn.textContent=tr('copied');setTimeout(()=>btn.textContent=tr('copy'),1200)});
}
function renderProbes(){
  const el=document.getElementById('probes');
  if(!PF){el.innerHTML='<div class="kv">'+tr('probing')+'</div>';return}
  const g=PF.gpu, d=PF.docker, dk=PF.disk, im=PF.images, as=PF.assets, py=PF.python, os_=PF.os, disp=PF.display;
  let h='';
  h+=probeCard('💻','OS',true, os_.distro+' · '+os_.kernel+' · '+os_.arch+' · '+os_.cpu_cores+' cores · '+os_.ram_gb+' GB RAM','');
  if(!g.detected) h+=probeCard('🎮','GPU',false,lang==='zh'?'未检测到 NVIDIA GPU':'No NVIDIA GPU detected','sudo apt install nvidia-driver-570');
  else if(!g.driver_ok) h+=probeCard('🎮','GPU · '+g.name,false,(lang==='zh'?'驱动版本 ':'Driver ')+g.driver_version+(lang==='zh'?' 过旧，需要 ≥ 570.169':' is too old; need ≥ 570.169'),'sudo apt install nvidia-driver-570');
  else h+=probeCard('🎮','GPU · '+g.name,true,(lang==='zh'?'驱动 ':'Driver ')+g.driver_version+' · '+g.vram_gb+' GB VRAM','');
  if(!d.installed) h+=probeCard('🐳','Docker',false,lang==='zh'?'未安装 Docker':'Docker not installed','curl -fsSL https://get.docker.com | bash');
  else if(!d.daemon_accessible){
    const fix=d.permission_issue==='permission_denied'?'sudo usermod -aG docker $USER  '+(lang==='zh'?'# 然后重新登录':'# then log out/in'):'sudo systemctl start docker';
    h+=probeCard('🐳','Docker',false,lang==='zh'?'无法访问 Docker 守护进程':'Docker daemon not accessible',fix);
  } else h+=probeCard('🐳','Docker',true,'daemon ok'+(d.compose_v2?' · compose v2':'')+(d.nvidia_toolkit?' · nvidia toolkit':(lang==='zh'?' · 缺 nvidia-toolkit':' · no nvidia-toolkit')), d.nvidia_toolkit?'':'sudo apt install nvidia-container-toolkit');
  const diskOk=dk.repo_free_gb>=dk.recommended_gb;
  h+=probeCard('💾',lang==='zh'?'磁盘':'Disk',diskOk?true:'warn',(lang==='zh'?'仓库分区剩余 ':'Repo free ')+dk.repo_free_gb+' GB · docker '+dk.docker_free_gb+' GB ('+(lang==='zh'?'建议 ≥ ':'recommended ≥ ')+dk.recommended_gb+' GB)','');
  h+=probeCard('🖥️',lang==='zh'?'显示':'Display',true,disp.mode+(disp.display_var?' · '+disp.display_var:''),'');
  const assetNames={inspection_rm_v2_gaussroot:'inspection_rm scene',robomaster_visual:'robomaster visual',rua_table_gaussroot:'rua_table scene',franka_62:'franka assets',fast_rua_4b:'Fast-RUA-4B',sam3:'SAM3'};
  const missing=Object.keys(assetNames).filter(k=>!as[k]).map(k=>assetNames[k]);
  h+=probeCard('📦',lang==='zh'?'数据资产':'Assets',missing.length===0?true:'warn',missing.length===0?(lang==='zh'?'全部就绪':'all present'):(lang==='zh'?'缺失：':'missing: ')+missing.join(', '),'');
  h+=probeCard('🐍','Python',py.pyyaml?true:'warn',py.version+(py.missing.length?((lang==='zh'?' · 缺 ':' · missing ')+py.missing.join(', ')):' · pyyaml ok'),py.pyyaml?'':'python3 -m pip install --user pyyaml');
  const imgMiss=[];
  if(!im.r2s2r_isaac_62)imgMiss.push('r2s2r-isaac:6.2.0');
  if(!im.isaac_nav_ros2_jazzy)imgMiss.push('isaac_nav_ros2:jazzy');
  h+=probeCard('📀',lang==='zh'?'容器镜像':'Images',imgMiss.length===0?true:'warn',imgMiss.length===0?(lang==='zh'?'两个镜像均已构建':'both images built'):(lang==='zh'?'待构建：':'to build: ')+imgMiss.join(', '),'');
  el.innerHTML=h;
  // hf token field visibility
  const showHf=document.getElementById('trkRua').checked && !as.sam3;
  document.getElementById('hfField').classList.toggle('hidden',!showHf);
}
async function runPreflight(){
  document.getElementById('probes').innerHTML='<div class="kv">'+tr('probing')+'</div>';
  PF=await api('/api/preflight');
  renderProbes();
  updatePlan();
}
function selection(){
  return {
    tracks:{ons2:document.getElementById('trkOns2').checked,rua:document.getElementById('trkRua').checked,converter:document.getElementById('trkConv').checked},
    mirror:document.querySelector('input[name=mirror]:checked').value,
    assets_dir:document.getElementById('assetsDir').value.trim(),
    force_rebuild:false,
    create_shortcut:document.getElementById('createShortcut').checked,
    accept_data_license:document.getElementById('acceptLicense').checked
  };
}
async function updatePlan(){
  if(!PF)return;
  PLAN=await api('/api/plan',selection());
  renderPlanPreview();
  if(PF.assets)document.getElementById('hfField').classList.toggle('hidden',!(selection().tracks.rua && !PF.assets.sam3));
}
function renderPlanPreview(){
  const el=document.getElementById('planPreview');
  if(!PLAN){el.innerHTML='';return}
  let h='<div style="margin-bottom:6px"><b>'+tr('est')+': '+PLAN.total_download_gb+' GB</b></div>';
  PLAN.steps.forEach(st=>{
    const tag=st.status==='already_ready'?('<span class="pill pass">'+tr('ready')+'</span>'):('<span class="pill warn">'+tr('willrun')+(st.est_download_gb?' · '+st.est_download_gb+' GB':'')+'</span>');
    h+='<div class="kv">• '+(lang==='zh'?st.title_zh:st.title_en)+' '+tag+'</div>';
  });
  if(PLAN.blockers.length){
    h+='<div class="banner err" style="margin-top:8px">'+PLAN.blockers.map(b=>lang==='zh'?b.zh:b.en).join('<br>')+'</div>';
    document.getElementById('startInstall').disabled=true;
  } else {
    document.getElementById('startInstall').disabled=false;
  }
  el.innerHTML=h;
}
async function startInstall(){
  const sel=selection();
  sel.hf_token=document.getElementById('hfToken').value.trim();
  const r=await api('/api/install/start',sel);
  if(!r.ok){showBanner(r.error||'failed to start',true);return}
  showBanner('');
  gotoStep(3);
  document.getElementById('logbox').textContent='';
  pollTimer=setInterval(pollStatus,1000);
  pollStatus();
}
async function pollStatus(){
  const st=await api('/api/install/status');
  document.getElementById('pbar').style.width=st.progress_pct+'%';
  const icons={running:'⏳',done:'✅',skipped:'⏭️',failed:'❌',cancelled:'🚫'};
  document.getElementById('stepList').innerHTML=st.steps.map(s=>{
    const state=s.state||(s.status==='already_ready'?'skipped':'wait');
    return '<div class="step-item"><span class="st-ico">'+(icons[state]||'⬜')+'</span><span>'+(lang==='zh'?s.title_zh||s.title_en:s.title_en)+'</span><span class="kv" style="margin-left:auto">'+tr(state==='wait'?'wait':state)+'</span></div>';
  }).join('');
  const lb=document.getElementById('logbox');
  const stick=lb.scrollTop+lb.clientHeight>=lb.scrollHeight-40;
  lb.textContent=st.logs.join('\n');
  if(stick)lb.scrollTop=lb.scrollHeight;
  if(!st.running){
    clearInterval(pollTimer);pollTimer=null;
    document.getElementById('cancelBtn').disabled=true;
    if(st.error){showBanner(st.error,true)}
    else if(st.cancelled){showBanner(lang==='zh'?'安装已取消。':'Installation cancelled.',true)}
    else if(st.done){gotoStep(4)}
  }
}
async function cancelInstall(){
  await api('/api/install/cancel',{});
}
async function copyDiag(btn){
  const r=await fetch('/api/diagnostics');
  const txt=await r.text();
  navigator.clipboard.writeText(txt).then(()=>{btn.textContent=tr('diagCopied');setTimeout(()=>{btn.textContent=tr('copyDiag')},1600)});
}
async function launchWebui(btn){
  btn.disabled=true;
  const r=await api('/api/launch-webui',{});
  btn.disabled=false;
  if(r.ok){showBanner(tr('launched')+r.url,false);window.open(r.url,'_blank')}
  else showBanner(tr('launchFail'),true);
}
async function mkShortcut(btn){
  const r=await api('/api/desktop-shortcut',{});
  btn.textContent=r.ok?tr('shortcutOk'):(r.error||'error');
  setTimeout(()=>{btn.textContent=tr('mkShortcut')},2000);
}

// ---------------- disk & cleanup ----------------
let cleanupMode=null;
async function openCleanup(){
  document.getElementById('cleanupDrawer').classList.remove('hidden');
  document.getElementById('cleanupResult').textContent='';
  document.getElementById('diskBreakdown').innerHTML='<div class="kv">'+tr('loading')+'</div>';
  try{
    const d=await api('/api/disk-usage');
    let h='';
    (d.images||[]).forEach(im=>{
      h+='<div class="disk-row"><span>Docker image <code>'+im.name+'</code> — '+(im.present?(lang==='zh'?'已安装':'present'):(lang==='zh'?'未安装':'absent'))+'</span><b>'+(im.size||'—')+'</b></div>';
    });
    h+='<div class="disk-row"><span>isaac62-* cache volumes</span><b>'+(d.volume_count||0)+'</b></div>';
    h+='<div class="disk-row"><span>dataset/</span><b>'+d.dataset_gb+' GB</b></div>';
    h+='<div class="disk-row"><span>models/</span><b>'+d.models_gb+' GB</b></div>';
    document.getElementById('diskBreakdown').innerHTML=h;
  }catch(e){
    document.getElementById('diskBreakdown').innerHTML='<div class="kv">'+String(e)+'</div>';
  }
}
function closeCleanup(){
  document.getElementById('cleanupDrawer').classList.add('hidden');
}
function confirmCleanup(mode){
  cleanupMode=mode;
  document.getElementById('confirmTitle').textContent=tr(mode==='caches'?'confirmCachesT':'confirmUninstallT');
  document.getElementById('confirmBody').textContent=tr(mode==='caches'?'confirmCachesB':'confirmUninstallB');
  document.getElementById('confirmYes').textContent=tr('confirmGo');
  document.getElementById('confirmModal').classList.remove('hidden');
}
async function runCleanupConfirmed(btn){
  document.getElementById('confirmModal').classList.add('hidden');
  btn.disabled=true;
  const r=await api('/api/cleanup',{mode:cleanupMode,confirm:true});
  btn.disabled=false;
  const el=document.getElementById('cleanupResult');
  if(r.ok){
    el.textContent=tr('cleanupDone')+'\n'+(r.actions||[]).join('\n');
  }else{
    el.textContent=tr('cleanupFail')+': '+(r.error||'');
  }
  openCleanup();
}

// init
(function(){
  const q=new URLSearchParams(location.search);
  const nav=(navigator.language||'en').toLowerCase();
  setLang(q.get('lang')==='zh'?'zh':(q.get('lang')==='en'?'en':(nav.startsWith('zh')?'zh':'en')));
  document.getElementById('langEn').classList.toggle('active',lang==='en');
  document.getElementById('langZh').classList.toggle('active',lang==='zh');
  runPreflight();
})();
</script>
</body>
</html>
"""

# ---------------------------------------------------------------- HTTP layer

SECRET_PATTERNS = [re.compile(r"hf_[A-Za-z0-9]{8,}"), re.compile(r"(?i)(hf_token|HF_TOKEN)\s*[=:]\s*\S+")]


def scrub_secrets(text):
    for pat in SECRET_PATTERNS:
        text = pat.sub("[redacted]", text)
    return text


class WizardHandler(BaseHTTPRequestHandler):
    server_version = "MTReal2SimWizard/0.2.1"

    def log_message(self, fmt, *args):  # quiet logging; nothing sensitive
        pass

    def _send_json(self, obj, status=200):
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_text(self, text, ctype="text/plain; charset=utf-8", status=200):
        body = text.encode()
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        try:
            n = int(self.headers.get("Content-Length", "0"))
            return json.loads(self.rfile.read(n) or b"{}")
        except Exception:
            return {}

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path == "/":
            self._send_text(PAGE, "text/html; charset=utf-8")
        elif path == "/api/preflight":
            try:
                self._send_json(probe_preflight())
            except Exception as exc:
                self._send_json({"error": str(exc)}, 500)
        elif path == "/api/install/status":
            self._send_json(WORKER.status())
        elif path == "/api/diagnostics":
            self._send_text(self._diagnostics())
        elif path == "/api/disk-usage":
            try:
                self._send_json(disk_usage_report())
            except Exception as exc:
                self._send_json({"error": str(exc)}, 500)
        else:
            self._send_json({"error": "not found"}, 404)

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        payload = self._read_json()
        if path == "/api/plan":
            sel = self._sanitize_selection(payload)
            pf = probe_preflight()
            plan = compute_plan(sel, pf)
            save = dict(sel)
            save.pop("hf_token", None)
            _write_state({"selection": save})
            self._send_json(plan)
        elif path == "/api/install/start":
            sel = self._sanitize_selection(payload)
            pf = probe_preflight()
            plan = compute_plan(sel, pf)
            if WORKER.running:
                self._send_json({"ok": False, "error": "installation already running"}, 409)
                return
            if plan["blockers"]:
                self._send_json({"ok": False, "error": "blockers: " + "; ".join(b["en"] for b in plan["blockers"])}, 400)
                return
            token = str(payload.get("hf_token") or "").strip() or None
            with WORKER.lock:
                WORKER.steps = [dict(st, state="wait") for st in plan["steps"]]
            ok = WORKER.start(sel, plan, token)
            self._send_json({"ok": ok})
        elif path == "/api/install/cancel":
            WORKER.cancel()
            self._send_json({"ok": True})
        elif path == "/api/desktop-shortcut":
            msg = create_desktop_shortcut()
            self._send_json({"ok": not msg.startswith("desktop shortcut failed"), "message": scrub_secrets(msg)})
        elif path == "/api/launch-webui":
            self._send_json(self._launch_webui())
        elif path == "/api/cleanup":
            mode = payload.get("mode")
            confirm = payload.get("confirm")
            if mode not in ("caches", "uninstall"):
                self._send_json({"ok": False, "error": "invalid mode; must be 'caches' or 'uninstall'"}, 400)
                return
            if confirm is not True:
                self._send_json({"ok": False, "error": "explicit confirm:true is required"}, 400)
                return
            try:
                actions = run_cleanup(mode)
                self._send_json({"ok": True, "mode": mode, "actions": [scrub_secrets(a) for a in actions]})
            except Exception as exc:
                self._send_json({"ok": False, "error": scrub_secrets(str(exc))}, 500)
        else:
            self._send_json({"error": "not found"}, 404)

    def _sanitize_selection(self, payload):
        tracks = payload.get("tracks") or {}
        return {
            "tracks": {
                "ons2": bool(tracks.get("ons2")),
                "rua": bool(tracks.get("rua")),
                "converter": bool(tracks.get("converter")),
            },
            "mirror": "china" if payload.get("mirror") == "china" else "global",
            "assets_dir": str(payload.get("assets_dir") or "")[:400],
            "force_rebuild": bool(payload.get("force_rebuild")),
            "create_shortcut": bool(payload.get("create_shortcut")),
            "accept_data_license": bool(payload.get("accept_data_license")),
            "asset_mirror_base": str(payload.get("asset_mirror_base") or "")[:400],
        }

    def _launch_webui(self):
        if _http_alive(WEBUI_URL, timeout=2):
            return {"ok": True, "url": WEBUI_URL, "already_running": True}
        try:
            logf = open("/tmp/mt_real2sim_webui.log", "ab")
            subprocess.Popen(
                [sys.executable, str(REPO / "webui" / "server.py"), "--port", "8766"],
                cwd=str(REPO), stdout=logf, stderr=subprocess.STDOUT, start_new_session=True,
            )
        except Exception as exc:
            return {"ok": False, "error": str(exc)}
        for _ in range(16):
            if _http_alive(WEBUI_URL, timeout=1):
                return {"ok": True, "url": WEBUI_URL}
            time.sleep(0.5)
        return {"ok": False, "error": "webui did not become ready within 8s; see /tmp/mt_real2sim_webui.log"}

    def _diagnostics(self):
        lines = ["MT-Real2Sim Setup Diagnostics", "=" * 40, ""]
        try:
            pf = probe_preflight()
            lines.append("[preflight]")
            lines.append(json.dumps(pf, ensure_ascii=False, indent=1))
        except Exception as exc:
            lines.append("[preflight error] " + str(exc))
        lines.append("")
        lines.append("[install log tail]")
        with WORKER.lock:
            lines += list(WORKER.logs)[-80:]
        return scrub_secrets("\n".join(lines))


def main():
    ap = argparse.ArgumentParser(description="MT-Real2Sim browser setup wizard")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8768)
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    if args.host != "127.0.0.1":
        print("WARNING: binding the wizard to a non-loopback host exposes unauthenticated remote control.", file=sys.stderr)

    server = ThreadingHTTPServer((args.host, args.port), WizardHandler)
    url = "http://%s:%d/" % (args.host, args.port)
    print("MT-Real2Sim Setup Wizard: " + url)
    if not args.no_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
