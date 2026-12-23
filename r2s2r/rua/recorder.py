"""Standardized Odin RGB-D episode recorder for Fast-RUA Real2Sim runs."""

from __future__ import annotations

import base64
import json
import shutil
import threading
import time
import zlib
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[2]
DEFAULT_RECORDS_DIR = REPO / "webui" / "runtime" / "rua_records"


def jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.integer, np.floating, np.bool_)):
        return value.item()
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    return value


def decode_pack(pack: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    image = cv2.imdecode(np.frombuffer(base64.b64decode(pack["jpeg_b64"]), np.uint8), cv2.IMREAD_COLOR)
    image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    raw = zlib.decompress(base64.b64decode(pack["depth_zlib_b64"]))
    depth = np.frombuffer(raw, dtype=np.float32).reshape(int(pack["h"]), int(pack["w"])).copy()
    return image, depth, np.asarray(pack["K"], dtype=np.float64), np.asarray(pack["T_base_cam_cv"], dtype=np.float64)


class OdinRecorder:
    def __init__(self, run_id: str, *, records_dir: str | Path | None = None, task: str, instruction: str,
                 camera_mode: str, depth_mode: str, model: str, meta_extra: dict | None = None):
        self.run_id = run_id
        self.records_dir = Path(records_dir) if records_dir else DEFAULT_RECORDS_DIR
        self.dir = self.records_dir / run_id
        self.frames_dir = self.dir / "frames"
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self.started = time.time()
        self.frame_index = 0
        self.turn_count = 0
        self.turn_latencies = []
        self.prompt_tokens = 0
        self.completion_tokens = 0
        self.end_reason = "open"
        self.meta = {
            "run_id": run_id, "created_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "task": task, "instruction": instruction, "camera_mode": camera_mode,
            "depth_mode": depth_mode, "model": model,
        }
        if meta_extra:
            self.meta.update(jsonable(meta_extra))
        self._write_json("meta.json", self.meta)
        (self.dir / "states.jsonl").touch()
        (self.dir / "turns.jsonl").touch()

    def _write_json(self, name: str, data: dict) -> None:
        tmp = self.dir / (name + ".tmp")
        tmp.write_text(json.dumps(jsonable(data), indent=2, ensure_ascii=False) + "\n")
        tmp.replace(self.dir / name)

    def _append(self, name: str, row: dict) -> None:
        with (self.dir / name).open("a") as f:
            f.write(json.dumps(jsonable(row), ensure_ascii=False) + "\n")

    def set_calibration(self, K, width: int, height: int, T_base_cam_cv) -> None:
        with self.lock:
            self.meta["odin_intrinsics"] = {"K": np.asarray(K).tolist(), "w": int(width), "h": int(height)}
            self.meta["odin_extrinsics"] = {"T_base_cam_cv": np.asarray(T_base_cam_cv).tolist()}
            self._write_json("meta.json", self.meta)

    def log_observation(self, obs: dict, views: dict, *, action: dict | None = None) -> int:
        """Record one captured observation.  ``views`` maps camera -> (rgb, depth)."""
        with self.lock:
            self.frame_index += 1
            idx = self.frame_index
            state = obs.get("state") or {}
            row = {
                "step": idx, "ts": time.time(), "tcp_xyz": state.get("tcp_xyz"),
                "angles": state.get("angles"), "joints": state.get("joints"),
                "gripper": state.get("gripper"), "gt_objects": obs.get("gt_objects"),
                "task_success": state.get("success"), "sim_step": state.get("step"),
                "pose_source": state.get("pose_source"), "odin_poses": state.get("odin_poses"),
            }
            if action is not None:
                row["action"] = action
            for cam, (rgb, depth) in views.items():
                rgb_name = "odin" if cam == "over_shoulder" else cam
                prefix = f"step_{idx:04d}_{rgb_name}_rgb.jpg"
                cv2.imwrite(str(self.frames_dir / prefix), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                            [int(cv2.IMWRITE_JPEG_QUALITY), 90])
                if cam == "over_shoulder":
                    np.save(self.frames_dir / f"step_{idx:04d}_odin_depth.npy",
                            np.asarray(depth, dtype=np.float32))
                    row["odin_rgb"] = f"frames/{prefix}"
                    row["odin_depth"] = f"frames/step_{idx:04d}_odin_depth.npy"
                elif cam == "wrist":
                    np.save(self.frames_dir / f"step_{idx:04d}_wrist_depth.npy",
                            np.asarray(depth, dtype=np.float32))
                    row["wrist_rgb"] = f"frames/{prefix}"
                    row["wrist_depth"] = f"frames/step_{idx:04d}_wrist_depth.npy"
            if idx == 1:
                self.meta["pose_source"] = state.get("pose_source")
                self.meta["odin_poses"] = state.get("odin_poses")
                self._write_json("meta.json", self.meta)
            self._append("states.jsonl", row)
            return idx

    def log_action(self, op: str, args: dict, result: dict, state: dict) -> None:
        with self.lock:
            self._append("states.jsonl", {
                "step": self.frame_index, "ts": time.time(), "action": {"op": op, "args": args, "result": result},
                "tcp_xyz": state.get("tcp_xyz"), "joints": state.get("joints"), "gripper": state.get("gripper"),
                "task_success": state.get("success"), "sim_step": state.get("step"),
                "pose_source": state.get("pose_source"), "odin_poses": state.get("odin_poses"),
            })

    def log_turn(self, *, turn: int, latency_s: float | None, prompt_tokens: int = 0, completion_tokens: int = 0,
                 text: str = "", code: str = "", stdout: str = "", error: str | None = None,
                 finish: bool = False, success: bool | None = None, steps: int | None = None) -> None:
        with self.lock:
            self.turn_count = max(self.turn_count, int(turn))
            if latency_s is not None:
                self.turn_latencies.append(float(latency_s))
            self.prompt_tokens += int(prompt_tokens or 0)
            self.completion_tokens += int(completion_tokens or 0)
            self._append("turns.jsonl", {
                "turn": int(turn), "ts": time.time(), "latency_s": latency_s,
                "prompt_tokens": int(prompt_tokens or 0), "completion_tokens": int(completion_tokens or 0),
                "text": text, "code": code, "stdout": stdout, "error": error,
                "finish": bool(finish), "success": success, "steps": steps,
            })

    def close(self, *, success: bool | None, end_reason: str, final_snapshot: str | None = None,
              extra: dict | None = None) -> dict:
        with self.lock:
            self.end_reason = end_reason
            duration = time.time() - self.started
            summary = {
                "run_id": self.run_id, "camera_mode": self.meta.get("camera_mode"),
                "depth_mode": self.meta.get("depth_mode"), "task": self.meta.get("task"),
                "instruction": self.meta.get("instruction"), "success": success,
                "turns": self.turn_count, "steps": extra.get("steps") if extra else None,
                "duration_s": round(duration, 3),
                "avg_turn_latency_s": round(float(np.mean(self.turn_latencies)), 3) if self.turn_latencies else None,
                "total_prompt_tokens": self.prompt_tokens,
                "total_completion_tokens": self.completion_tokens,
                "frames_recorded": self.frame_index,
                "end_reason": end_reason, "final_snapshot": final_snapshot,
            }
            if extra:
                summary.update(extra)
            self._write_json("summary.json", summary)
            return summary

    def copy_final_snapshot(self, source: str | Path) -> str | None:
        src = Path(source)
        if not src.exists():
            return None
        dst = self.dir / "final_snapshot.jpg"
        shutil.copyfile(src, dst)
        return str(dst)
