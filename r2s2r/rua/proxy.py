"""Fast-RUA robot proxy customizations for the Real2Sim bench."""

from __future__ import annotations

import os
import sys
from pathlib import Path

def _resolve_fast_rua_src() -> Path:
    if os.environ.get("RUA_HARNESS_SRC"):
        return Path(os.environ["RUA_HARNESS_SRC"]).expanduser()
    return Path(__file__).resolve().parents[3] / "Fast-RUA" / "harness" / "src"


_HARNESS_SRC = _resolve_fast_rua_src()
if _HARNESS_SRC.is_dir() and str(_HARNESS_SRC) not in sys.path:
    sys.path.insert(0, str(_HARNESS_SRC))

from rua_harness.real.franka.robolab_proxy import Robot as RobolabRobot  # noqa: E402


def _grip_ok(self):
    if getattr(self, "goal", 1.0) <= 0.05:
        return bool(self.holding)
    return not bool(getattr(self, "refused", False))


def _install_grip_ok():
    import importlib
    for modname in ("rua_harness.benches.results", "rua_harness.robot.results"):
        try:
            mod = importlib.import_module(modname)
        except Exception:
            continue
        cls = getattr(mod, "Grip", None)
        if cls is not None and not hasattr(cls, "ok"):
            cls.ok = property(_grip_ok)


_install_grip_ok()


class Robot(RobolabRobot):
    def look(self, cams="all", *extra, grid=False, marks=None, masks=None, crop=None, zoom=None, tile=False, note=None):
        if extra and masks is None:
            masks = []
            for item in extra:
                if isinstance(item, (list, tuple)):
                    masks.extend(item)
                else:
                    masks.append(item)
        return super().look(cams, grid=grid, marks=marks, masks=masks, crop=crop, zoom=zoom, tile=tile, note=note)


    @staticmethod
    def _is_xy(value):
        return (isinstance(value, (tuple, list)) and len(value) == 2
                and all(isinstance(v, (int, float)) for v in value))

    def to_world(self, cam, xy=None, **kw):
        if self._is_xy(cam):
            xy = tuple(cam)
            cam = None
        return super().to_world(cam, xy, **kw)

