"""Fast-RUA host adapter for the Isaac Sim 6.2 Franka tabletop service."""

from __future__ import annotations

import math
import os
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

def _resolve_fast_rua_src() -> Path:
    if os.environ.get("RUA_HARNESS_SRC"):
        return Path(os.environ["RUA_HARNESS_SRC"]).expanduser()
    return Path(__file__).resolve().parents[3] / "Fast-RUA" / "harness" / "src"


_FASTRUA_SRC = _resolve_fast_rua_src()
if _FASTRUA_SRC.is_dir() and str(_FASTRUA_SRC) not in sys.path:
    sys.path.insert(0, str(_FASTRUA_SRC))

import httpx

from rua_harness.benches.armhost import ARM_CALLS, ArmHost, camera_checker
from rua_harness.benches.pose import angles_of, rotation_of
from rua_harness.benches.session import SimError, SimRefused
from rua_harness.errors import Refused
from rua_harness.kernel.host import CallFailed
from rua_harness.vision.cameras import Camera
from rua_harness.vision.rgbd import DepthScene, DepthView
from .recorder import OdinRecorder, decode_pack

STEP_S = 1.0 / 15.0
GAP_M = 0.08


def make_camera_checker(camera_mode: str):
    allowed = ("over_shoulder",) if camera_mode == "single_odin" else ("over_shoulder", "wrist")
    aliases = {"head": "over_shoulder", "front": "over_shoulder", "agentview": "over_shoulder", "hand": "wrist"}

    def check(cam) -> str:
        name = aliases.get(cam, cam) if isinstance(cam, str) else cam
        if camera_mode == "single_odin" and name == "wrist":
            raise Refused("wrist camera is disabled in single_odin mode; use 'over_shoulder'")
        if name not in allowed:
            raise Refused(f"camera must be one of {', '.join(allowed)}, not {cam!r}")
        return name

    return check


class SimBackend:
    """Small stateful backend exposing the reply shape ArmHost expects."""

    def __init__(self, sim_url: str, instruction: str, *, step_limit: int = 120,
                 camera_mode: str = "single_odin", depth_mode: str = "mesh_depth",
                 pose_source: str = "odin_pose", recorder: OdinRecorder | None = None):
        self.sim_url = sim_url.rstrip("/")
        self.instruction = instruction
        self.step_limit = int(step_limit)
        self.camera_mode = camera_mode
        self.depth_mode = depth_mode
        self.pose_source = pose_source
        self.recorder = recorder
        self.step = 0
        self.failure = None
        self.http = httpx.Client(timeout=180.0, trust_env=False)
        self.last_state = self._get("/state")
        self.command = 1.0 if int((self.last_state.get("gripper") or {}).get("opening", 1)) else 0.0
        self.proprio = self._proprio(self.last_state)
        self.home_tcp = np.asarray(self.proprio["tcp"], dtype=float).copy()
        self.facts = {
            "instruction": instruction, "robot": "Franka Panda / parallel fingers (Isaac Sim 6.2)",
            "frame": "arm base", "table_height_m": 0.0, "control_profile": "real2sim-isaac62",
            "step_s": STEP_S, "camera_mode": camera_mode, "depth_mode": depth_mode, "pose_source": pose_source,
        }

    @property
    def over(self):
        return self.failure is not None or self.step >= self.step_limit

    def over_reason(self):
        return self.failure or f"Action budget exhausted ({self.step} of {self.step_limit})"

    def fail(self, reason):
        self.failure = str(reason)

    def close(self):
        self.http.close()

    def _request(self, method: str, path: str, body: dict | None = None, timeout: float = 180.0) -> dict:
        try:
            if method == "GET":
                resp = self.http.get(self.sim_url + path, timeout=timeout)
            else:
                resp = self.http.post(self.sim_url + path, json=body or {}, timeout=timeout)
            data = resp.json()
        except Exception as exc:
            raise SimError(f"arm simulator HTTP {path}: {exc}") from None
        if resp.status_code >= 400 or "error" in data:
            raise SimRefused(str(data.get("error") or f"HTTP {resp.status_code}"))
        if not isinstance(data, dict):
            raise SimError(f"arm simulator HTTP {path}: non-JSON-object reply")
        return data

    def _get(self, path: str) -> dict:
        return self._request("GET", path, timeout=120.0)

    @staticmethod
    def _proprio(state: dict) -> dict:
        return {"tcp": np.asarray(state["T_base_tcp"], dtype=float),
                "width": float((state.get("gripper") or {}).get("width_m", GAP_M))}

    def refresh(self) -> dict:
        self.last_state = self._get("/state")
        self.proprio = self._proprio(self.last_state)
        return self.proprio

    def _charge(self, n: int) -> None:
        self.step = min(self.step_limit, self.step + max(0, int(n)))

    def _reply(self, result: dict | None = None) -> dict:
        self.refresh()
        return {"result": result, "proprio": self.proprio, "level": 1.0 - 2.0 * self.command,
                "grip_goal": self.command, "log": []}

    def _motion_reply(self, op: str, result: dict, cost: int) -> dict:
        self._charge(cost)
        state = result.get("state") or self._get("/state")
        self.last_state = state
        self.proprio = self._proprio(state)
        result = dict(result)
        result.setdefault("steps", cost)
        result.setdefault("blocked", False)
        result["err_m"] = float(result.get("pos_error_m", result.get("err_m", 0.0)) or 0.0)
        result["err_deg"] = float(result.get("angle_error_deg", result.get("err_deg", 0.0)) or 0.0)
        result["reach"] = {"ok": bool(result.get("reached", True)), "why": " Isaac Sim 6.2 Cartesian servo".strip()}
        if self.recorder is not None:
            self.recorder.log_action(op, {}, {k: v for k, v in result.items() if k != "state"}, state)
        return self._reply(result)

    def observe(self) -> dict:
        return self._get(f"/observe?camera_mode={self.camera_mode}&depth_mode={self.depth_mode}")

    def call(self, op: str, **args):
        if self.failure:
            raise SimError(self.failure)
        if op == "state":
            return self._reply()
        if op == "observe":
            return {"obs": args["obs"], "proprio": self.proprio, "log": []}
        if op == "goto":
            pose = np.asarray(args["pose"], dtype=float).copy()
            # The Panda fingertip TCP cannot physically reach cube-centre height; requests trained
            # for smaller grippers (often z=0.04) are servoed at the validated safe grasp plane.
            if 0.0 < pose[2, 3] < 0.048:
                pose[2, 3] = 0.048
            opening = args.get("grip")
            if args.get("dry_run"):
                result = {"moved": False, "reached": True, "steps": 0, "err_m": 0.0, "err_deg": 0.0,
                          "reach": {"ok": True, "why": "accepted by the simulator adapter (no motion)"}}
                return self._reply(result)
            body = {"pose": pose.tolist(), "speed": 1.0}
            if opening is not None:
                body["grip"] = float(opening)
            out = self._request("POST", "/goto", body, timeout=180.0)
            if opening is not None:
                self.command = float(opening)
            dist = float(np.linalg.norm(pose[:3, 3] - self.proprio["tcp"][:3, 3]))
            return self._motion_reply(op, out, max(1, int(math.ceil(dist / 0.04))))
        if op == "arc":
            if args.get("dry_run"):
                result = {"moved": False, "reached": True, "steps": 0, "err_m": 0.0, "err_deg": 0.0,
                          "end": self.proprio["tcp"].copy(),
                          "reach": {"ok": True, "why": "accepted by the simulator adapter (no motion)"}}
                return self._reply(result)
            opening = args.get("grip")
            body = {"center": list(args["center"]), "axis": list(args["axis"]), "angle": float(args["angle"]),
                    "speed": 1.0}
            if opening is not None:
                body["grip"] = float(opening)
            out = self._request("POST", "/arc", body, timeout=180.0)
            if opening is not None:
                self.command = float(opening)
            return self._motion_reply(op, out, max(2, int(math.ceil(abs(float(args["angle"])) / 0.35))))
        if op == "gripper":
            opening = float(args["opening"])
            out = self._request("POST", "/gripper", {"opening": opening}, timeout=60.0)
            self.command = opening
            result = dict(out)
            state = self._get("/state")
            grip = state.get("gripper") or {}
            result.update({"width": float(grip.get("width_m", result.get("width_m", 0.0))),
                           "level": 1.0 - 2.0 * opening, "goal": 1.0 - 2.0 * opening, "steps": 2})
            self._charge(2)
            self.last_state = state
            self.proprio = self._proprio(state)
            if self.recorder is not None:
                self.recorder.log_action(op, {"opening": opening}, result, state)
            return self._reply(result)
        if op == "home":
            out = self._request("POST", "/home", {}, timeout=180.0)
            result = dict(out)
            result["goal"] = np.asarray(result.get("target") or self.home_tcp, dtype=float)
            result["home_m"] = float(result.get("pos_error_m", 0.0) or 0.0)
            result["home_deg"] = float(result.get("angle_error_deg", 0.0) or 0.0)
            self.command = 1.0
            return self._motion_reply(op, result, 5)
        if op == "wait":
            n = int(args["n"])
            out = self._request("POST", "/wait", {"seconds": n * STEP_S}, timeout=max(30.0, n * STEP_S + 10.0))
            self._charge(n)
            return self._reply({"steps": n, **{k: v for k, v in out.items() if k != "state"}})
        raise SimRefused(f"unknown simulator operation {op}")


class Real2SimHost(ArmHost):
    public = set(ARM_CALLS)
    finger_stroke_m = GAP_M
    step_s = STEP_S
    aliases = {"head": "over_shoulder", "front": "over_shoulder", "agentview": "over_shoulder", "hand": "wrist"}

    def __init__(self, sim_url: str, sam3_url: str, instruction: str, *, camera_mode: str = "single_odin",
                 depth_mode: str = "mesh_depth", pose_source: str = "odin_pose", step_limit: int = 120,
                 recorder: OdinRecorder | None = None, attach=lambda *a: None, log=lambda e: None):
        if camera_mode == "dual_odin":
            camera_mode = "odin_plus_wrist"
        if camera_mode not in ("single_odin", "odin_plus_wrist"):
            raise ValueError("camera_mode must be single_odin, odin_plus_wrist or dual_odin")
        self.camera_mode = camera_mode
        self.depth_mode = depth_mode
        self.pose_source = pose_source
        self.cams = ("over_shoulder",) if camera_mode == "single_odin" else ("over_shoulder", "wrist")
        self.recorder = recorder
        self.backend = SimBackend(sim_url, instruction, step_limit=step_limit, camera_mode=camera_mode,
                                  depth_mode=depth_mode, pose_source=pose_source, recorder=recorder)
        checker = make_camera_checker(camera_mode)
        scene = DepthScene(sam3_url, cams=list(self.cams), check_cam=checker, log=log)
        opened = {"facts": self.backend.facts, "start": self.backend.proprio,
                  "level": 1.0 - 2.0 * self.backend.command}
        super().__init__(self.backend, opened, scene=scene, attach=attach, log=log)
        self.check_cam = checker
        self.scene.check_cam = checker
        self.camera_names = list(self.cams)
        self.success = bool((self.backend.last_state or {}).get("success"))
        self._calibration_written = False
        self._latest_views = {}

    @property
    def step(self):
        return self.backend.step

    @property
    def over(self):
        return self.backend.over

    def close(self):
        if self.scene is not None:
            self.scene.close()
        self.backend.close()

    def refresh_success(self) -> bool:
        try:
            self.backend.refresh()
            self.success = bool(self.backend.last_state.get("success"))
        except Exception:
            pass
        return self.success

    @staticmethod
    def _query_of(target):
        if isinstance(target, str):
            return target
        return str(getattr(target, "label", "") or "")

    def dispatch(self, name: str, args: tuple, kwargs: dict):
        if (name == "find" and len(args) == 1 and kwargs.get("text") is None
                and isinstance(args[0], str)
                and args[0] not in ("over_shoulder", "wrist", "head", "front", "agentview", "hand")):
            args = ("over_shoulder", args[0])
        args = tuple(args)
        kwargs = dict(kwargs)
        if name == "look":
            requested = args[0] if args else "over_shoulder"
            first_cam = None
            if isinstance(requested, str) and requested != "all":
                try:
                    first_cam = self.check_cam(requested)
                    self._last_look_cam = first_cam
                except Exception:
                    first_cam = None
            elif isinstance(requested, (list, tuple)) and requested:
                try:
                    first_cam = self.check_cam(requested[0])
                except Exception:
                    first_cam = None
            cam_for_find = first_cam or getattr(self, "_last_look_cam", None) or "over_shoulder"
            masks = kwargs.get("masks")
            if isinstance(masks, (list, tuple)) and any(isinstance(item, str) for item in masks):
                resolved = []
                for item in masks:
                    if not isinstance(item, str):
                        resolved.append(item)
                        continue
                    try:
                        found = super().dispatch("find", (cam_for_find, item), {})
                        if found:
                            resolved.append(found)
                    except Exception:
                        pass
                kwargs["masks"] = resolved
        if name == "to_world":
            def is_xy(value):
                return (isinstance(value, (list, tuple)) and len(value) == 2
                        and all(isinstance(v, (int, float)) for v in value))
            default_cam = getattr(self, "_last_look_cam", None) or ("wrist" if "wrist" in self.cams else "over_shoulder")
            if args and args[0] is None and len(args) >= 2:
                args = (default_cam, args[1]) + tuple(args[2:])
            elif args and is_xy(args[0]):
                args = (default_cam, args[0]) + tuple(args[2:])
        try:
            out = super().dispatch(name, args, kwargs)
            if name in ("goto", "arc", "gripper", "home", "wait", "state"):
                self.refresh_success()
            return out
        except (httpx.HTTPError, TimeoutError, RuntimeError) as exc:
            raise CallFailed("RobotError", str(exc)) from exc

    def views(self, cams=None) -> dict[str, DepthView]:
        wanted = [self.check_cam(c) for c in (list(self.cams) if cams is None else cams)]
        obs = self.backend.observe()
        state = obs.get("state") or {}
        self.success = bool(state.get("success"))
        views = {}
        decoded = {}
        odin_K = odin_Tcw = odin_wh = None
        for cam in wanted:
            pack = obs if cam == "over_shoulder" else obs.get("wrist")
            if pack is None:
                continue
            image, depth, K, Tcw = decode_pack(pack)
            camera = Camera.from_cv(cam, K, Tcw, int(pack["w"]), int(pack["h"]))
            robot = np.zeros(image.shape[:2], dtype=bool)
            views[cam] = DepthView(cam, image, depth, camera, robot, step=int(state.get("step") or 0))
            decoded[cam] = (image, depth)
            if cam == "over_shoulder":
                odin_K, odin_Tcw, odin_wh = K, Tcw, (int(pack["w"]), int(pack["h"]))
        self._latest_views = views
        if self.recorder is not None and views:
            if not self._calibration_written and odin_K is not None:
                self.recorder.set_calibration(odin_K, odin_wh[0], odin_wh[1], odin_Tcw)
                self._calibration_written = True
            self.recorder.log_observation(obs, decoded)
        return views

    def pictures(self) -> dict[str, np.ndarray]:
        return {cam: view.image for cam, view in self.views().items()}
