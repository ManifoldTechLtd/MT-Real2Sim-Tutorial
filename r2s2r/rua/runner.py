"""Run one real Fast-RUA episode against the Isaac Sim Franka tabletop service."""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
import traceback
from pathlib import Path

import httpx

def _resolve_fast_rua_src() -> Path:
    if os.environ.get("RUA_HARNESS_SRC"):
        return Path(os.environ["RUA_HARNESS_SRC"]).expanduser()
    return Path(__file__).resolve().parents[3] / "Fast-RUA" / "harness" / "src"


_FASTRUA_SRC = _resolve_fast_rua_src()
if _FASTRUA_SRC.is_dir() and str(_FASTRUA_SRC) not in sys.path:
    sys.path.insert(0, str(_FASTRUA_SRC))

from rua_harness.runtime.episode import Settings

from .recorder import OdinRecorder, jsonable
from .session import Real2SimSession, RecordingEpisode


def post(client: httpx.Client, path: str, body: dict | None = None, timeout: float = 180.0) -> dict:
    r = client.post(path, json=body or {}, timeout=timeout)
    data = r.json()
    if r.status_code >= 400 or "error" in data:
        raise RuntimeError(f"{path}: {data.get('error') or r.status_code}")
    return data


def prepare_sim(sim_url: str, task: str, camera_mode: str, depth_mode: str, pose_source: str = "odin_pose",
                reset: bool = False) -> None:
    with httpx.Client(timeout=180.0, trust_env=False) as client:
        if reset:
            post(client, sim_url.rstrip("/") + "/reset", {"task": task})
        post(client, sim_url.rstrip("/") + "/config", {"camera_mode": camera_mode, "depth_mode": depth_mode, "pose_source": pose_source})
        if reset:
            post(client, sim_url.rstrip("/") + "/home", {})


def run_episode(*, task: str, instruction: str, camera_mode: str, depth_mode: str, pose_source: str = "odin_pose",
                sim_url: str = "http://127.0.0.1:18400", sam3_url: str = "http://127.0.0.1:18300",
                vlm_url: str = "http://127.0.0.1:18080/v1", model: str = "fast-rua-4b",
                max_turns: int = 10, step_limit: int = 120, records_dir: str | None = None,
                run_id: str | None = None, budget_s: float = 900.0, api_key: str = "dummy", reset: bool = False) -> dict:
    sim_url = sim_url.rstrip("/")
    prepare_sim(sim_url, task, camera_mode, depth_mode, pose_source, reset=reset)
    run_id = run_id or time.strftime(f"%Y%m%d_%H%M%S_{task}_{camera_mode}_{depth_mode}")
    recorder = OdinRecorder(run_id, records_dir=records_dir, task=task, instruction=instruction,
                            camera_mode=camera_mode, depth_mode=depth_mode, model=model, meta_extra={"pose_source": pose_source})
    session = Real2SimSession(task=task, instruction=instruction, sim_url=sim_url, sam3_url=sam3_url,
                              camera_mode=camera_mode, depth_mode=depth_mode, pose_source=pose_source, step_limit=step_limit,
                              recorder=recorder)
    settings = Settings(api="openai", api_base=vlm_url, model=model, reasoning_effort=None,
                        max_tokens=1024, max_turns=max_turns, budget_s=budget_s, stream=True,
                        sam3_url=sam3_url, jpeg_quality=85, images_max=24, images_low=12,
                        images_bytes_max=5_000_000, request_timeout_s=600.0)
    os.environ["OPENAI_API_KEY"] = api_key or "dummy"
    episode = RecordingEpisode(session, settings, recorder.dir / "harness")
    end_reason = "not_started"
    try:
        episode.run()
        end_reason = episode.end
    except KeyboardInterrupt:
        end_reason = "interrupted"
    except Exception as exc:
        end_reason = "runner_error"
        episode.errors.append(f"{type(exc).__name__}: {exc}")
        traceback.print_exc()
    # Capture a final live overview even when the episode ended early.
    final_snapshot = None
    try:
        with httpx.Client(timeout=30.0, trust_env=False) as client:
            data = client.get(sim_url + "/frame.jpg?cam=odin_rgb").content
        final_snapshot = str(recorder.dir / "final_snapshot.jpg")
        Path(final_snapshot).write_bytes(data)
    except Exception:
        pass
    success = bool(session.host.success) if session.host is not None else False
    try:
        result_path = recorder.dir / "harness" / "result.json"
        if result_path.exists():
            result = json.loads(result_path.read_text())
            success = bool(result.get("success", success))
            end_reason = result.get("end", end_reason)
    except Exception:
        pass
    summary = recorder.close(success=success, end_reason=end_reason, final_snapshot=final_snapshot,
                             extra={"steps": session.step, "episode_errors": episode.errors,
                                    "harness_result": str(recorder.dir / "harness" / "result.json")})
    summary["record_dir"] = str(recorder.dir)
    try:
        from .stats import write_benchmark_stats
        write_benchmark_stats(recorder.dir.parent)
    except Exception:
        pass
    return jsonable(summary)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", default="pick_place")
    ap.add_argument("--instruction", default="Put the red cube into the black tray")
    ap.add_argument("--camera-mode", default="single_odin", choices=["single_odin", "odin_plus_wrist", "dual_odin"])
    ap.add_argument("--depth-mode", default="mesh_depth", choices=["mesh_depth", "lidar_depth"])
    ap.add_argument("--pose-source", default="odin_pose", choices=["odin_pose", "arm_fk"])
    ap.add_argument("--sim-url", default="http://127.0.0.1:18400")
    ap.add_argument("--sam3-url", default="http://127.0.0.1:18300")
    ap.add_argument("--vlm-url", default="http://127.0.0.1:18080/v1")
    ap.add_argument("--model", default="fast-rua-4b")
    ap.add_argument("--api-key", default="dummy")
    ap.add_argument("--max-turns", type=int, default=10)
    ap.add_argument("--step-limit", type=int, default=120)
    ap.add_argument("--budget-s", type=float, default=900.0)
    ap.add_argument("--records-dir", default=None)
    ap.add_argument("--run-id", default=None)
    ap.add_argument("--reset", action="store_true")
    args = ap.parse_args(argv)
    summary = run_episode(task=args.task, instruction=args.instruction, camera_mode=args.camera_mode,
                          depth_mode=args.depth_mode, pose_source=args.pose_source, sim_url=args.sim_url, sam3_url=args.sam3_url,
                          vlm_url=args.vlm_url, model=args.model, max_turns=args.max_turns,
                          step_limit=args.step_limit, records_dir=args.records_dir, run_id=args.run_id,
                          budget_s=args.budget_s, api_key=args.api_key, reset=args.reset)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if summary.get("success") else 2


def _sigterm(_signum, _frame):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _sigterm)

if __name__ == "__main__":
    raise SystemExit(main())
