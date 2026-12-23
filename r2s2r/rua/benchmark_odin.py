"""Compare single-Odin, dual-camera and LiDAR-depth sensing for Fast-RUA Real2Sim."""

from __future__ import annotations

import argparse
import json
import time
import traceback
from pathlib import Path

import httpx
import numpy as np

from .adapter import Real2SimHost
from .recorder import DEFAULT_RECORDS_DIR, jsonable
from .runner import prepare_sim, run_episode

SIM = "http://127.0.0.1:18400"
SAM3 = "http://127.0.0.1:18300"
VLM = "http://127.0.0.1:18080/v1"
OBJECTS = (("red cube", "red_cube"), ("blue cube", "blue_cube"), ("green cube", "green_cube"),
           ("black tray", "tray"))
MODES = (("single_odin", "mesh_depth"), ("single_odin", "lidar_depth"), ("odin_plus_wrist", "mesh_depth"))
POSES = (("unoccluded_home", None), ("occluded_hover", [0.48, 0.12, 0.15]))


def post(client: httpx.Client, url: str, body: dict | None = None, timeout: float = 180.0) -> dict:
    r = client.post(url, json=body or {}, timeout=timeout)
    data = r.json()
    if r.status_code >= 400 or "error" in data:
        raise RuntimeError(f"{url}: {data.get('error') or r.status_code}")
    return data


def state(client: httpx.Client) -> dict:
    return client.get(SIM + "/state", timeout=30).json()


def measure_one(host: Real2SimHost, text: str) -> dict:
    masks = []
    for cam in host.cams:
        try:
            found = host.dispatch("find", (cam, text), {})
        except Exception:
            found = []
        if found:
            masks.append(found[0])
    if not masks:
        return {"found": False, "error": "not found"}
    try:
        target = masks if len(masks) > 1 else masks[0]
        thing = host.dispatch("measure", (target,), {})
        center = list(thing.center) if thing.found else None
        return {"found": bool(thing.found), "center": center, "thing": repr(thing),
                "views": list(getattr(thing, "views", [])), "error": None if thing.found else thing.why_missing}
    except Exception as exc:
        return {"found": False, "error": f"{type(exc).__name__}: {exc}"}


def run_pose_case(client: httpx.Client, camera_mode: str, depth_mode: str, pose_name: str, hover_xyz) -> dict:
    post(client, SIM + "/reset", {"task": "pick_place"})
    post(client, SIM + "/config", {"camera_mode": camera_mode, "depth_mode": depth_mode})
    post(client, SIM + "/home", {})
    if hover_xyz is not None:
        post(client, SIM + "/goto", {"xyz": hover_xyz, "pitch": 90, "yaw": 180, "roll": 0})
    gt_state = state(client)
    gt = gt_state.get("object_positions") or {}
    host = Real2SimHost(SIM, SAM3, "localization benchmark", camera_mode=camera_mode,
                        depth_mode=depth_mode, step_limit=200)
    rows = {}
    try:
        for text, key in OBJECTS:
            meas = measure_one(host, text)
            row = dict(meas)
            if meas.get("found") and meas.get("center") and key in gt:
                err = np.asarray(meas["center"], dtype=float) - np.asarray(gt[key], dtype=float)
                row["error_cm"] = round(float(np.linalg.norm(err) * 100.0), 2)
                row["z_error_cm"] = round(float(err[2] * 100.0), 2)
                row["gt"] = gt[key]
            else:
                row["error_cm"] = None
                row["z_error_cm"] = None
                row["gt"] = gt.get(key)
            rows[key] = row
    finally:
        host.close()
    errors = [r["error_cm"] for r in rows.values() if r.get("error_cm") is not None]
    zerrors = [abs(r["z_error_cm"]) for r in rows.values() if r.get("z_error_cm") is not None]
    return {"pose": pose_name, "objects": rows,
            "mean_error_cm": round(float(np.mean(errors)), 2) if errors else None,
            "mean_abs_z_error_cm": round(float(np.mean(zerrors)), 2) if zerrors else None,
            "found_count": sum(1 for r in rows.values() if r.get("found"))}


def run_part_a(client: httpx.Client) -> dict:
    out = {}
    for camera_mode, depth_mode in MODES:
        mode_key = f"{camera_mode}+{depth_mode}"
        out[mode_key] = {}
        for pose_name, hover in POSES:
            print(f"[partA] {mode_key} {pose_name}", flush=True)
            out[mode_key][pose_name] = run_pose_case(client, camera_mode, depth_mode, pose_name, hover)
    return out


def run_part_b(max_turns: int, budget_s: float, instruction: str) -> dict:
    runs = {}
    for i, (camera_mode, depth_mode) in enumerate(MODES):
        mode_key = f"{camera_mode}+{depth_mode}"
        run_id = time.strftime("%Y%m%d_%H%M%S") + f"_ep{i+1}_{camera_mode}_{depth_mode}"
        print(f"[partB] {mode_key} run_id={run_id}", flush=True)
        try:
            summary = run_episode(task="pick_place", instruction=instruction, camera_mode=camera_mode,
                                  depth_mode=depth_mode, sim_url=SIM, sam3_url=SAM3, vlm_url=VLM,
                                  model="fast-rua-4b", max_turns=max_turns, records_dir=str(DEFAULT_RECORDS_DIR),
                                  run_id=run_id, budget_s=budget_s)
        except Exception as exc:
            summary = {"success": False, "end_reason": "benchmark_exception", "error": f"{type(exc).__name__}: {exc}",
                       "traceback": traceback.format_exc(), "run_id": run_id}
        runs[mode_key] = summary
    return runs


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--max-turns", type=int, default=10)
    ap.add_argument("--budget-s", type=float, default=900.0)
    ap.add_argument("--instruction", default="Put the red cube into the black tray")
    ap.add_argument("--part-a-only", action="store_true")
    ap.add_argument("--skip-part-a", action="store_true")
    ap.add_argument("--output", default=str(DEFAULT_RECORDS_DIR / "odin_comparison.json"))
    args = ap.parse_args(argv)
    started = time.time()
    result = {"created_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "instruction": args.instruction,
              "part_a": {}, "part_b": {}}
    with httpx.Client(timeout=180.0, trust_env=False) as client:
        if not args.skip_part_a:
            result["part_a"] = run_part_a(client)
        if not args.part_a_only:
            result["part_b"] = run_part_b(args.max_turns, args.budget_s, args.instruction)
        try:
            post(client, SIM + "/reset", {"task": "pick_place"})
            post(client, SIM + "/home", {})
        except Exception:
            pass
    result["duration_s"] = round(time.time() - started, 3)
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(jsonable(result), indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(jsonable(result), indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
