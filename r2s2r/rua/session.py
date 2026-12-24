"""Fast-RUA Session integration for the Real2Sim Isaac Franka adapter."""

from __future__ import annotations

import math
import re
import time
from pathlib import Path
from typing import Any

import numpy as np

from .adapter import Real2SimHost
from .recorder import OdinRecorder

import os
import sys
def _resolve_fast_rua_src() -> Path:
    if os.environ.get("RUA_HARNESS_SRC"):
        return Path(os.environ["RUA_HARNESS_SRC"]).expanduser()
    return Path(__file__).resolve().parents[3] / "Fast-RUA" / "harness" / "src"


_FASTRUA_SRC = _resolve_fast_rua_src()
if _FASTRUA_SRC.is_dir() and str(_FASTRUA_SRC) not in sys.path:
    sys.path.insert(0, str(_FASTRUA_SRC))

from rua_harness.kernel.host import Kernel
import rua_harness.kernel.host as kernel_host
import rua_harness.runtime.episode as episode_module
from rua_harness.runtime.episode import Episode
from rua_harness.runtime.session import Session

PROMPT_ROOT = Path(__file__).resolve().parent / "prompts"
REPO_ROOT = Path(__file__).resolve().parents[2]


def evaluate_instruction_success(task_name: str, instruction: str, state: dict) -> tuple[bool, bool | None]:
    """Evaluate only instruction predicates whose final geometry is explicitly known."""
    positions = state.get("object_positions") or {}
    holding = bool((state.get("gripper") or {}).get("holding"))

    def _pos(name):
        p = positions.get(name)
        return p if isinstance(p, (list, tuple)) and len(p) >= 3 else None

    def _in_red_box(p):
        return (p is not None and 0.68 <= p[0] <= 0.90 and
                -0.16 <= p[1] <= 0.14 and -0.01 <= p[2] <= 0.18)

    def _is_above(top_p, bot_p):
        return (top_p is not None and bot_p is not None and
                math.hypot(top_p[0] - bot_p[0], top_p[1] - bot_p[1]) <= 0.055 and
                0.025 <= (top_p[2] - bot_p[2]) <= 0.075)

    text = str(instruction or "").lower()
    mentions_green = bool(re.search(r"\bgreen\b", text))
    mentions_blue = bool(re.search(r"\bblue\b", text))
    mentions_red_box = bool(re.search(r"\bred\s+(box|tray|bin|container)\b", text))
    stack_m = re.search(r"\b(above|on\s+top\s+of|onto|stack(?:\s+the)?)\b", text)
    has_multi = bool(re.search(r"\b(and\s+then|then|both|after\s+that|also)\b", text)) or (mentions_green and mentions_blue)

    if task_name in ("real_table_apple", "real_table_hanoi"):
        return True, bool(state.get("success"))
    if task_name != "real_table":
        if stack_m or re.search(r"\b(and\s+then|then|both|after\s+that|also)\b", text):
            return False, None
        return True, bool(state.get("success"))

    pos = {"blue": _pos("blue_cube"), "green": _pos("green_cube")}
    if stack_m and mentions_green and mentions_blue:
        top_cube = bot_cube = None
        sm = re.search(r"\bstack(?:\s+the)?\s+(?:the\s+)?(blue|green)\b.*?\bon\s+(?:the\s+)?(blue|green)\b", text)
        if sm:
            top_cube, bot_cube = sm.group(1), sm.group(2)
        else:
            rels = list(re.finditer(r"\b(above|on\s+top\s+of|onto)\b", text))
            if rels:
                rel = rels[-1]
                colors = [(m.start(), m.group(0)) for m in re.finditer(r"\b(blue|green)\b", text)]
                before = [x for x in colors if x[0] < rel.start()]
                after = [x for x in colors if x[0] > rel.end()]
                if before and after:
                    top_cube = before[-1][1]
                    bot_cube = after[0][1]
        if not top_cube or not bot_cube or top_cube == bot_cube:
            return True, False
        ok = (not holding and _is_above(pos[top_cube], pos[bot_cube]) and
              (not mentions_red_box or _in_red_box(pos[bot_cube])))
        return True, bool(ok)

    if has_multi and mentions_green and mentions_blue and mentions_red_box:
        ok = not holding and _in_red_box(pos["green"]) and _in_red_box(pos["blue"])
        return True, bool(ok)

    if not has_multi and not stack_m:
        if mentions_blue and not mentions_green:
            return True, bool(not holding and _in_red_box(pos["blue"]))
        if mentions_green and not mentions_blue:
            return True, bool(not holding and _in_red_box(pos["green"]))
        if mentions_red_box:
            return True, bool(state.get("success"))

    return False, None

class Real2SimKernel(Kernel):
    """Kernel that permits the downstream proxy module and makes it importable in the worker."""

    def __init__(self, *args, **kwargs):
        requested = kwargs.get("proxy")
        if requested == "r2s2r.rua.proxy":
            kwargs["proxy"] = "rua_harness.real.franka.robolab_proxy"
        super().__init__(*args, **kwargs)
        if requested == "r2s2r.rua.proxy":
            self.proxy = requested


# The worker starts with python -I and only the upstream harness path. Add this repository
# dynamically (without editing Fast-RUA) so it can import r2s2r.rua.proxy.
kernel_host.BOOT = ("import sys; sys.path.insert(0, sys.argv[3]); sys.path.insert(0, " +
                    repr(str(REPO_ROOT)) + "); from rua_harness.kernel.worker import main; main(sys.argv[1:])")
episode_module.Kernel = Real2SimKernel


class Real2SimSession(Session):
    bench = "real2sim"
    proxy = "r2s2r.rua.proxy"
    deadline_budgets = 1

    def __init__(self, *, task: str, instruction: str, sim_url: str, sam3_url: str,
                 camera_mode: str = "single_odin", depth_mode: str = "mesh_depth", pose_source: str = "odin_pose",
                 step_limit: int = 120, recorder: OdinRecorder | None = None):
        super().__init__({"task_name": task, "camera_mode": camera_mode, "depth_mode": depth_mode})
        self.task_name = task
        self._instruction = instruction
        self.sim_url = sim_url
        self.sam3_url = sam3_url
        self.camera_mode = camera_mode
        self.depth_mode = depth_mode
        self.pose_source = pose_source
        self._step_limit = int(step_limit)
        self.recorder = recorder
        self.host: Real2SimHost | None = None
        self.first = {}
        self.finished = False
        self._pending_reply = {}
        self._predicate_known = None
        self._eval_success = None

    def prompt_folder(self) -> str:
        return str(PROMPT_ROOT / self.camera_mode)

    def record_name(self) -> str:
        return self.recorder.run_id if self.recorder is not None else f"real2sim-{self.camera_mode}"

    def open(self, settings, rec, attach) -> None:
        self.rec = rec
        self.host = Real2SimHost(self.sim_url, self.sam3_url, self.instruction,
                                 camera_mode=self.camera_mode, depth_mode=self.depth_mode, pose_source=self.pose_source,
                                 step_limit=self._step_limit, recorder=self.recorder,
                                 attach=attach, log=rec.event)
        self.perception = True
        self.first = self.host.pictures()

    def close(self) -> None:
        if self.host is not None:
            self.host.close()

    def evaluate_success(self, refresh: bool = False) -> bool | None:
        if self.host is None:
            return None
        if refresh:
            self.host.refresh_success()
        state = self.host.backend.last_state or {}
        known, ok = evaluate_instruction_success(self.task_name, self.instruction or "", state)
        self._predicate_known = known
        self._eval_success = ok
        self.host.success = bool(ok) if ok is not None else False
        return ok

    @property
    def over(self) -> bool:
        return self.finished or (self.host is not None and
                                 (self.evaluate_success(refresh=False) is True or self.host.over))

    @property
    def verdict(self) -> dict | None:
        if self.host is None:
            return None
        ok = self.evaluate_success(refresh=True)
        return {"success": bool(ok) if ok is not None else False,
                "evaluated": ok is not None,
                "predicate_known": bool(self._predicate_known),
                "step": self.step, "step_limit": self.step_limit,
                "finished": self.finished}

    def conclude(self, timeout_s: float) -> dict | None:
        self.finished = True
        return self.verdict

    def dispatch(self, name: str, args: tuple, kwargs: dict) -> Any:
        return self.host.dispatch(name, args, kwargs)

    def card(self, settings) -> tuple[str, dict]:
        state = self.host._state() if self.host is not None else "unavailable"
        cams = "over_shoulder only" if self.camera_mode == "single_odin" else "over_shoulder and wrist"
        lower_instr = str(self.instruction or "").lower()
        multi_hint = ("Multi-step instruction: complete EVERY clause in order and verify the full final state "
                      "before finishing; do not stop after only the first object.\n"
                      if re.search(r"\b(and\s+then|then|both|above|on\s+top)\b", lower_instr) or
                      (re.search(r"\bgreen\b", lower_instr) and re.search(r"\bblue\b", lower_instr)) else "")
        text = (f"# Real2Sim tabletop task\n\nInstruction (authoritative): {self.instruction!r}\n"
                f"Task: {self.task_name}. Cameras: {cams}; RGB-D 640x360. Depth mode: {self.depth_mode}. Pose source: {self.pose_source}.\n"
                f"Initial measured state:\n{state}\n"
                "No object ground truth is exposed; use live camera measurements.\n"
                + multi_hint)
        return text, {"task": self.task_name, "camera_mode": self.camera_mode, "depth_mode": self.depth_mode}

    def start_pictures(self) -> list[tuple[str, np.ndarray]]:
        return [(cam, self.first[cam]) for cam in self.host.cams if cam in self.first]

    @property
    def step(self) -> int | None:
        return self.host.step if self.host is not None else None

    @property
    def step_limit(self) -> int | None:
        return self._step_limit

    @property
    def instruction(self) -> str | None:
        return self._instruction

    def frames(self) -> dict[str, np.ndarray]:
        if self.host is None:
            return {}
        try:
            return self.host.pictures()
        except Exception:
            return {}

    def over_text(self) -> str:
        if self.host is not None and self.host.success:
            return "The episode is over: the simulator reports SUCCESS."
        return f"The episode is over: {self.host.backend.over_reason() if self.host else 'finished'}."

    def result_fields(self, verdict: dict) -> dict[str, Any]:
        return {"task": self.task_name, "instruction": self.instruction,
                "camera_mode": self.camera_mode, "depth_mode": self.depth_mode}

    def report(self, finish: dict | None) -> dict[str, Any]:
        return {"camera_mode": self.camera_mode, "depth_mode": self.depth_mode,
                "sim_success": bool(self.host.success) if self.host else False}

    def timing_note(self) -> str:
        return "the simulation continues only while robot commands execute."


class RecordingEpisode(Episode):
    """Episode that mirrors every executed model turn into OdinRecorder immediately."""

    def _setup(self) -> None:
        super()._setup()
        session = self.session
        recorder = getattr(session, "recorder", None)
        if recorder is None or self.gateway is None or self.kernel is None:
            return
        original_ask = self.gateway.ask

        def ask_logged(*args, **kwargs):
            reply = original_ask(*args, **kwargs)
            session._pending_reply = {"latency_s": reply.seconds, "usage": dict(reply.usage), "text": reply.text}
            return reply

        self.gateway.ask = ask_logged
        original_answer_inner = self._answer_inner

        def answer_logged(call):
            answer = original_answer_inner(call)
            if (call.get("function") or {}).get("name") == "finish":
                meta = dict(getattr(session, "_pending_reply", {}) or {})
                usage = meta.get("usage") or {}
                recorder.log_turn(
                    turn=self.turns, latency_s=meta.get("latency_s"),
                    prompt_tokens=usage.get("prompt", 0), completion_tokens=usage.get("completion", 0),
                    text=meta.get("text", ""), code="", stdout=answer,
                    error=None, finish=True,
                    success=bool(session.evaluate_success(refresh=False) is True) if getattr(session, "host", None) else None,
                    steps=session.step)
            return answer

        self._answer_inner = answer_logged
        original_run = self.kernel.run

        def run_logged(code):
            result = original_run(code)
            meta = dict(getattr(session, "_pending_reply", {}) or {})
            usage = meta.get("usage") or {}
            recorder.log_turn(
                turn=self.turns, latency_s=meta.get("latency_s"),
                prompt_tokens=usage.get("prompt", 0), completion_tokens=usage.get("completion", 0),
                text=meta.get("text", ""), code=code, stdout=result.output,
                error=result.error or None, finish=False,
                success=bool(session.evaluate_success(refresh=False) is True) if getattr(session, "host", None) else None,
                steps=session.step)
            return result

        self.kernel.run = run_logged
