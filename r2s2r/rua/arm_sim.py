"""Isaac Sim 6.2 Franka tabletop benchmark for Fast-RUA."""

from __future__ import annotations

import argparse
import base64
import io
import json
import math
import os
import queue
import sys
import asyncio
import threading
import time
import zlib
from pathlib import Path

import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("--config", default="/workspace/r2s2r/configs/franka_rua_62.yaml")
parser.add_argument("--headless", action="store_true")
parser.add_argument("--port", type=int, default=18400)
args = parser.parse_args()

from isaacsim import SimulationApp

_app_width, _app_height = (640, 360) if args.headless else (1280, 720)
simulation_app = SimulationApp({"headless": bool(args.headless), "width": _app_width, "height": _app_height, "disable_viewport_updates": os.environ.get("ARM_SKIP_SENSORS") == "1", "extra_args": ["--enable", "omni.rtx.spg", "--/renderer/multiGpu/enabled=false"]})

# Isaac 6.2 extensions must be enabled after SimulationApp starts.
try:
    import omni.kit.app
    _em = omni.kit.app.get_app().get_extension_manager()
    for _ext in ("isaacsim.core.experimental.prims", "isaacsim.core.experimental.objects",
                 "isaacsim.asset.importer.urdf", "isaacsim.sensors.rtx",
                 "isaacsim.sensors.experimental.rtx", "omni.replicator.core",
                 "omni.rtx.spg", "isaacsim.replicator.nurec_utils"):
        try:
            _em.set_extension_enabled_immediate(_ext, True)
        except Exception:
            pass
except Exception:
    pass

if not args.headless:
    try:
        import carb
        _rtx = carb.settings.get_settings()
        _rtx.set("/rtx/post/aa/op", 1)  # FXAA: single-frame spatial AA, zero temporal ghosting over 3DGS
        _rtx.set("/rtx/reflections/enabled", False)
        _rtx.set("/rtx/pathtracing/fireflyFilter/enable", True)
        _rtx.set("/rtx/indirectDiffuse/enabled", False)
        _rtx.set("/rtx/ambientOcclusion/enabled", False)
        _rtx.set("/rtx/directLighting/sampledLighting/enabled", False)
        print("[arm_sim] GUI render: 1280x720 FXAA reflections=False firefly=True indirectDiffuse=False ao=False sampledLighting=False", flush=True)
    except Exception as exc:
        print(f"[arm_sim] GUI render setting warning: {exc}", flush=True)

import cv2
import omni.usd
import uvicorn
import yaml
from fastapi import Body, FastAPI, Request
from fastapi.responses import JSONResponse, Response, StreamingResponse
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema

# Make the extension python trees visible in images whose extension loader leaves them as
# empty namespace packages. This is additive and harmless when the loader already did it.
import glob
import isaacsim
for _p in sorted(glob.glob("/isaac-sim/exts/*/pip_prebundle")):
    if _p not in sys.path:
        sys.path.insert(0, _p)
for _p in sorted(glob.glob("/isaac-sim/exts/*/isaacsim")):
    if _p not in isaacsim.__path__:
        isaacsim.__path__.append(_p)

_PROJECT = Path(__file__).resolve().parents[1]
if str(_PROJECT.parent) not in sys.path:
    sys.path.insert(0, str(_PROJECT.parent))

from r2s2r.core.sensor_suite import SensorSuite, create_camera_writer, create_camera_depth_writer
from r2s2r.core.observation import fill_depth_from_lidar
from r2s2r.core.isaac_compat import World, set_prim_pose, define_prim

# Pinocchio ships in the Pink extension's pip prebundle; it is used only for kinematics/IK.
for _p in glob.glob("/isaac-sim/exts/isaacsim.robot_motion.pink/pip_prebundle/cmeel.prefix/lib/python3.12/site-packages"):
    if _p not in sys.path:
        sys.path.insert(0, _p)

TABLE_TOP_Z = 0.0
WORKSPACE = {"x": (-0.34, 0.80), "y": (-0.45, 0.45), "z": (0.005, 0.75)}
REAL_TABLE_TASKS = ("real_table", "real_table_apple", "real_table_hanoi")
VALID_TASKS = ("pick_place", "color_sort", "drawer_sort", "real_table", "real_table_apple", "real_table_hanoi")
TCP_OFFSET = np.array([0.0, 0.0, 0.1034], dtype=np.float64)
# Tool columns in panda_hand coordinates: approach=+Z, finger line=+Y, cross=approach x finger=-X.
HAND_TO_TOOL = np.array([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]], dtype=np.float64)
HOME_Q7 = np.array([0.0, -0.645, 0.0, -2.598, 0.0, 1.947, 0.782], dtype=np.float64)


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=np.float64)


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=np.float64)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=np.float64)


def rotation_of(pitch, yaw, roll):
    return rot_z(math.radians(yaw)) @ rot_y(math.radians(pitch)) @ rot_x(math.radians(roll))


def mat3_to_quat_wxyz(R):
    R = np.asarray(R, dtype=np.float64)
    tr = float(np.trace(R))
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2.0
        return np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s,
                         (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    if i == 0:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif i == 1:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q, dtype=np.float64)
    return q / np.linalg.norm(q)


def quat_to_mat_wxyz(q):
    w, x, y, z = [float(v) for v in q]
    n = math.sqrt(w*w + x*x + y*y + z*z) or 1.0
    w, x, y, z = w/n, x/n, y/n, z/n
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]], dtype=np.float64)


def quat_mul_wxyz(a, b):
    aw, ax, ay, az = a; bw, bx, by, bz = b
    return np.array([aw*bw-ax*bx-ay*by-az*bz,
                     aw*bx+ax*bw+ay*bz-az*by,
                     aw*by-ax*bz+ay*bw+az*bx,
                     aw*bz+ax*by-ay*bx+az*bw])


def lookat_camera_pose(pos, target):
    """Return camera CV rotation (world columns x-right,y-down,z-forward) and USD quaternion."""
    pos = np.asarray(pos, dtype=np.float64)
    forward = np.asarray(target, dtype=np.float64) - pos
    forward /= np.linalg.norm(forward)
    up_ref = np.array([0.0, 0.0, 1.0])
    x_right = np.cross(forward, up_ref)
    if np.linalg.norm(x_right) < 1e-6:
        x_right = np.array([0.0, -1.0, 0.0])
    x_right /= np.linalg.norm(x_right)
    y_down = np.cross(forward, x_right)
    y_down /= np.linalg.norm(y_down)
    r_cv = np.stack([x_right, y_down, forward], axis=1)
    r_usd = np.stack([x_right, -y_down, -forward], axis=1)
    return r_cv, mat3_to_quat_wxyz(r_usd)


def lidar_orientation_from_cv(r_cv):
    # RTX LiDAR convention used by this repository: local +X forward, +Y left, +Z up.
    forward, left, up = r_cv[:, 2], -r_cv[:, 0], -r_cv[:, 1]
    return mat3_to_quat_wxyz(np.stack([forward, left, up], axis=1))


def basis_rotation(front, up):
    front = np.asarray(front, dtype=np.float64)
    front /= np.linalg.norm(front)
    up = np.asarray(up, dtype=np.float64)
    up = up - np.dot(up, front) * front
    up /= np.linalg.norm(up)
    right = np.cross(up, front)
    right /= np.linalg.norm(right)
    return np.stack([right, up, front], axis=1)


def usd_camera_matrix(pos, target):
    pos = np.asarray(pos, dtype=np.float64)
    r_cv, _ = lookat_camera_pose(pos, target)
    T = np.eye(4)
    T[:3, :3] = np.stack([r_cv[:, 0], -r_cv[:, 1], -r_cv[:, 2]], axis=1)
    T[:3, 3] = pos
    return T


def world_transform(stage, prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return np.eye(4)
    return np.array(UsdGeom.Imageable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()), dtype=np.float64).T


def set_xform_matrix(prim, T):
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(float(T[0, 3]), float(T[1, 3]), float(T[2, 3])))
    xf.AddOrientOp().Set(Gf.Quatf(*[float(v) for v in mat3_to_quat_wxyz(T[:3, :3])]))


def angle_between(a, b):
    v = (float(np.trace(a.T @ b)) - 1.0) * 0.5
    return math.degrees(math.acos(max(-1.0, min(1.0, v))))


def pose_error(Tcur, Tdes):
    return float(np.linalg.norm(Tcur[:3, 3] - Tdes[:3, 3])), angle_between(Tcur[:3, :3], Tdes[:3, :3])


class FrankaIK:
    def __init__(self, urdf_path):
        import pinocchio as pin
        self.pin = pin
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        self.frame = self.model.getFrameId("panda_hand")
        self.lower = self.model.lowerPositionLimit.copy()
        self.upper = self.model.upperPositionLimit.copy()

    def hand_pose(self, q):
        pin = self.pin
        pin.forwardKinematics(self.model, self.data, np.asarray(q, dtype=np.float64))
        pin.updateFramePlacement(self.model, self.data, self.frame)
        T = np.eye(4)
        T[:3, :3] = self.data.oMf[self.frame].rotation.copy()
        T[:3, 3] = self.data.oMf[self.frame].translation.copy()
        return T

    def tcp_pose(self, q):
        Th = self.hand_pose(q)
        T = Th.copy()
        T[:3, 3] = Th[:3, 3] + Th[:3, :3] @ TCP_OFFSET
        T[:3, :3] = Th[:3, :3] @ HAND_TO_TOOL
        return T

    @staticmethod
    def desired_hand(T_tool):
        T_tool = np.asarray(T_tool, dtype=np.float64)
        Rh = T_tool[:3, :3] @ HAND_TO_TOOL.T
        Th = np.eye(4)
        Th[:3, :3] = Rh
        Th[:3, 3] = T_tool[:3, 3] - Rh @ TCP_OFFSET
        return Th

    def _solve_seeded(self, q_seed, T_tool, max_iter=180, tol=1.5e-4):
        pin = self.pin
        q = np.asarray(q_seed, dtype=np.float64).copy()
        q[:7] = np.clip(q[:7], self.lower[:7], self.upper[:7])
        Th_des = self.desired_hand(T_tool)
        lam = 2e-3
        best_q, best_err = q.copy(), (1e9, 1e9)
        for _ in range(max_iter):
            Th = self.hand_pose(q)
            ep = Th_des[:3, 3] - Th[:3, 3]
            Rc, Rd = Th[:3, :3], Th_des[:3, :3]
            er = 0.5 * (np.cross(Rc[:, 0], Rd[:, 0]) + np.cross(Rc[:, 1], Rd[:, 1]) + np.cross(Rc[:, 2], Rd[:, 2]))
            err = np.concatenate([ep, er])
            best = (float(np.linalg.norm(ep)), math.degrees(float(np.linalg.norm(er))))
            if best[0] < best_err[0]:
                best_q, best_err = q.copy(), best
            if best[0] < tol and best[1] < 0.6:
                break
            pin.computeJointJacobians(self.model, self.data, q)
            pin.forwardKinematics(self.model, self.data, q)
            pin.updateFramePlacement(self.model, self.data, self.frame)
            J = pin.getFrameJacobian(self.model, self.data, self.frame, pin.LOCAL_WORLD_ALIGNED)[:, :7]
            A = J @ J.T + lam * np.eye(6)
            dq = J.T @ np.linalg.solve(A, err)
            scale = max(1.0, float(np.max(np.abs(dq))) / 0.12)
            q[:7] += dq / scale
            q[:7] = np.clip(q[:7], self.lower[:7], self.upper[:7])
        return best_q, best_err

    def solve(self, q_seed, T_tool, max_iter=180, tol=1.5e-4):
        best_q, best_err = self._solve_seeded(q_seed, T_tool, max_iter=max_iter, tol=tol)
        if best_err[0] > 0.005 or best_err[1] > 3.0:
            recovery_seed = np.asarray(q_seed, dtype=np.float64).copy()
            recovery_seed[:7] = HOME_Q7
            home_q, home_err = self._solve_seeded(recovery_seed, T_tool, max_iter=max_iter, tol=tol)
            if home_err[0] < best_err[0]:
                best_q, best_err = home_q, home_err
        target = np.asarray(T_tool, dtype=np.float64)[:3, 3]
        if best_err[0] > 0.005 or target[0] < 0.05:
            yaw = math.atan2(float(target[1]), float(target[0]))
            q0s = []
            for delta in (0.0, 0.4, -0.4):
                for cand in (yaw + delta, -(yaw + delta)):
                    q0 = float(np.clip(cand, self.lower[0], self.upper[0]))
                    if not any(abs(q0 - prev) < 1e-3 for prev in q0s):
                        q0s.append(q0)
            for q0 in q0s:
                polar_seed = np.asarray(q_seed, dtype=np.float64).copy()
                polar_seed[:7] = HOME_Q7
                polar_seed[0] = q0
                q_try, err_try = self._solve_seeded(polar_seed, T_tool, max_iter=max_iter * 4, tol=tol)
                if (err_try[0], err_try[1]) < (best_err[0], best_err[1]):
                    best_q, best_err = q_try, err_try
        return best_q, best_err


class OdinPoseTracker:
    """Realistic Odin1 LIO/SLAM-style relative pose tracker driven by simulator ground truth."""

    def __init__(self, name, truth_fn, fk_fn, seed=0):
        self.name = name
        self.truth_fn = truth_fn
        self.fk_fn = fk_fn
        self.anchor = None
        self.rng = np.random.default_rng(173 + int(seed))
        self.pos_state = np.zeros(3, dtype=np.float64)
        self.rot_state = np.zeros(3, dtype=np.float64)
        self.sigma_pos = 0.0004
        self.sigma_rot = 0.0006

    @staticmethod
    def inv(T):
        T = np.asarray(T, dtype=np.float64)
        out = np.eye(4)
        out[:3, :3] = T[:3, :3].T
        out[:3, 3] = -T[:3, :3].T @ T[:3, 3]
        return out

    def reset(self):
        self.anchor = np.asarray(self.truth_fn(), dtype=np.float64).copy()
        self.pos_state[:] = 0.0
        self.rot_state[:] = 0.0

    def update(self):
        truth = np.asarray(self.truth_fn(), dtype=np.float64)
        if self.anchor is None:
            self.reset()
        # Bounded AR(1) jitter approximates a high-precision LIO pose stream: smooth, small,
        # and non-drifting over the short tabletop episodes used here.
        self.pos_state = 0.86 * self.pos_state + 0.14 * self.rng.normal(0.0, self.sigma_pos, 3)
        self.rot_state = 0.86 * self.rot_state + 0.14 * self.rng.normal(0.0, self.sigma_rot, 3)
        Tnoise = np.eye(4)
        try:
            Tnoise[:3, :3] = cv2.Rodrigues(self.rot_state)[0]
        except Exception:
            pass
        Tnoise[:3, 3] = self.pos_state
        T_odom = self.inv(self.anchor) @ truth @ Tnoise
        T_est = self.anchor @ T_odom
        T_fk = np.asarray(self.fk_fn(), dtype=np.float64)
        diff_mm = float(np.linalg.norm(T_est[:3, 3] - T_fk[:3, 3]) * 1000.0)
        diff_deg = float(angle_between(T_est[:3, :3], T_fk[:3, :3]))
        return {"T_base_cam_cv": T_est.round(8).tolist(), "T_odin_odom": T_odom.round(8).tolist(),
                "xyz": T_est[:3, 3].round(6).tolist(), "fk_diff_mm": round(diff_mm, 3),
                "fk_diff_deg": round(diff_deg, 4)}


class ArmSim:
    def __init__(self, config_path, port):
        with open(config_path) as f:
            self.cfg = yaml.safe_load(f) or {}
        self.port = int(port)
        self.stage = omni.usd.get_context().get_stage()
        self.cmdq: queue.Queue = queue.Queue()
        self.latest = {}
        self.camera_mode = "odin_plus_wrist"
        self.depth_mode = "mesh_depth"
        self.pose_source = "odin_pose"
        self.pose_trackers = {}
        self.T_hand_wrist_cv = None
        self.wrist_lidar_kind = "unavailable"
        self.task = "pick_place"
        self.scene_usdz = str(self.cfg.get("scene_usdz") or "/dataset/rua_table_gaussroot.usdz")
        self.scene_position = [float(v) for v in self.cfg.get("scene_position", [0.0, 0.0, 0.23354])]
        self.step_count = 0
        self.urdf_path = "/isaac-sim/exts/isaacsim.asset.importer.urdf/data/urdf/robots/franka_description/robots/panda_arm_hand.urdf"
        self.ik = FrankaIK(self.urdf_path)
        self.object_paths = {}
        self.static_paths = {}
        self.last_grasp_opening = 1
        self.finger_target = 0.04
        self.grasp_assist = None
        self._frame_lock = threading.Lock()
        self._latest_jpegs = {"odin_rgb": b"", "odin_depth": b"", "wrist_rgb": b""}
        self._frame_seq = 0
        self._last_cache_t = 0.0
        self.robot_usd = self._convert_robot_usd()
        self.world = World(stage_units_in_meters=1.0, physics_dt=1.0/120.0, rendering_dt=1.0/60.0, device="cpu", manual_step=False)
        self._build_scene()
        try:
            from isaacsim.replicator.nurec_utils.rendering_setup import setup_for_rendering
            _nok, _nurec, _spg, _problems = setup_for_rendering(self.world.stage)
            print(f"[arm_sim] nurec setup ok={_nok} nurec={_nurec} spg={_spg} problems={_problems}", flush=True)
        except Exception as exc:
            print(f"[arm_sim] nurec setup warning: {exc}", flush=True)
        self.world.reset()
        self._init_robot()
        self._init_sensors()
        self._spawn_odin_model()
        self._spawn_wrist_odin_model()
        self._gui_camera_pending = not args.headless
        self._set_gui_overview_camera()
        self.world.play()
        try:
            print(f"[arm_sim] q at play {self._dof_positions().round(6).tolist()}", flush=True)
        except Exception as exc:
            print(f"[arm_sim] q at play unavailable: {exc}", flush=True)
        # Prime the tensor articulation, then explicitly start with the gripper open.
        self.world.step(render=True)
        try:
            q0 = self._dof_positions()
            q0[:7] = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
            q0[7:9] = 0.04
            self.robot.set_dof_positions(q0.reshape(1, -1))
            self._set_q_target(q0)
            print(f"[arm_sim] arm/gripper initialized: {q0.tolist()}", flush=True)
        except Exception as exc:
            print(f"[arm_sim] gripper initialization warning: {exc}", flush=True)
        for _i in range(5):
            self.world.step(render=True)
            if True:
                print(f"[arm_sim] q initial step {_i} {self._dof_positions().round(6).tolist()}", flush=True)
        print(f"[arm_sim] q after initial steps {self._dof_positions().round(6).tolist()}", flush=True)
        self.reset_task(self.task)
        print(f"[arm_sim] ready on 127.0.0.1:{self.port}", flush=True)

    # ---- scene construction ----
    def _material(self, path, color, friction=0.8):
        mat = UsdShade.Material.Define(self.stage, path)
        shader = UsdShade.Shader.Define(self.stage, path + "/PreviewShader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", 1).Set(Gf.Vec3f(*[float(v) for v in color]))
        shader.CreateInput("roughness", 1).Set(0.75)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return mat

    def _bind_visual(self, prim, color):
        mat = self._material(prim.GetPath().pathString + "_Mat", color)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)

    def _bind_friction(self, prim, static=1.5, dynamic=1.5):
        mat_path = prim.GetPath().pathString + "_PhysMat"
        mat = UsdShade.Material.Define(self.stage, mat_path)
        pmat = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pmat.CreateStaticFrictionAttr(float(static))
        pmat.CreateDynamicFrictionAttr(float(dynamic))
        pmat.CreateRestitutionAttr(0.0)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, materialPurpose="physics")

    def _box(self, path, pos, size, color, rigid=False, mass=0.05, friction=1.0):
        cube = UsdGeom.Cube.Define(self.stage, path)
        cube.GetSizeAttr().Set(1.0)
        xf = UsdGeom.Xformable(cube)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in pos]))
        xf.AddScaleOp().Set(Gf.Vec3d(*[float(v) for v in size]))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*[float(v) for v in color])])
        prim = cube.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim)
        self._bind_friction(prim, friction, friction)
        if rigid:
            UsdPhysics.RigidBodyAPI.Apply(prim)
            mass_api = UsdPhysics.MassAPI.Apply(prim)
            mass_api.CreateMassAttr(float(mass))
        return prim.GetPath().pathString

    def _visual_box(self, path, pos, size, color):
        cube = UsdGeom.Cube.Define(self.stage, path)
        cube.GetSizeAttr().Set(1.0)
        xf = UsdGeom.Xformable(cube)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in pos]))
        xf.AddScaleOp().Set(Gf.Vec3d(*[float(v) for v in size]))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*[float(v) for v in color])])
        return cube.GetPrim()

    def _build_scene(self):
        omni.usd.get_context().new_stage()
        self.stage = omni.usd.get_context().get_stage()
        define_prim("/World", "Xform")
        # Warm wooden tabletop slab, top exactly z=0.
        self._box("/World/table", (0.40, 0.0, -0.025), (1.40, 1.40, 0.05), (0.48, 0.25, 0.09), rigid=False, friction=1.0)
        # Invisible metric support used only by the real scanned tabletop; it is flat and ripple-free.
        support = self._box("/World/real_table_support", (0.30, -0.02, -0.0105), (1.34, 0.44, 0.019),
                            (0.48, 0.25, 0.09), rigid=False, friction=1.2)
        UsdGeom.Imageable(self.stage.GetPrimAtPath(support)).MakeInvisible()
        self._set_collision_enabled(support, False)
        env_usdz = self.scene_usdz
        try:
            from r2s2r.core.scene_builder import create_environment
            create_environment(self.world, {
                "usdz_path": env_usdz,
                "position": self.scene_position,
                "orientation": [0.0, 0.0, 0.0],
                "scale": [1.0, 1.0, 1.0],
                "add_collision": True,
                "keep_invisible_collision_meshes": True,
            }, {
                "collision_approximation": "none",
                "contact_offset": 0.01,
                "rest_offset": 0.0,
            })
            print(f"[arm_sim] real scan environment loaded {env_usdz}", flush=True)
        except Exception as exc:
            print(f"[arm_sim] real scan environment load warning: {exc}", flush=True)
        self._set_real_table_scene(False)
        # soft key/fill lighting plus ambient dome for RTX-shaded RGB
        dome = self.stage.DefinePrim("/World/dome", "DomeLight")
        dome.CreateAttribute("inputs:intensity", Sdf.ValueTypeNames.Float).Set(1000.0)
        for path, pos, intensity in (("/World/key", (0.0, -0.5, 1.8), 900.0), ("/World/fill", (1.2, 0.5, 1.2), 500.0)):
            light = self.stage.DefinePrim(path, "DistantLight")
            light.CreateAttribute("inputs:intensity", Sdf.ValueTypeNames.Float).Set(float(intensity))
            xf = UsdGeom.Xformable(light)
            xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
        self._reference_robot()
        self._create_task_objects()
        self._create_odin_rig()

    def _convert_robot_usd(self):
        """Prefer the simulation-ready Franka asset; fall back to one-time URDF conversion."""
        flattened = "/assets/franka_flattened.usda"
        if os.path.isfile(flattened):
            print(f"[arm_sim] franka usd {flattened}", flush=True)
            return flattened
        official = "/assets/franka/franka.usda"
        if os.path.isfile(official):
            print(f"[arm_sim] franka usd {official}", flush=True)
            return official
        converted = "/assets/franka_converted_bin.usd"
        if os.path.isfile(converted):
            print(f"[arm_sim] franka usd {converted}", flush=True)
            return converted
        from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
        outdir = "/isaac-sim/.cache/franka_rua_usd"
        os.makedirs(outdir, exist_ok=True)
        final = os.path.join(outdir, "panda_arm_hand", "panda_arm_hand.usda")
        if not os.path.isfile(final):
            cfg = URDFImporterConfig(
                urdf_path=self.urdf_path, usd_path=outdir, fix_base=True,
                merge_fixed_joints=False, collision_from_visuals=False,
                collision_type="Convex Hull", joint_drive_type="force", joint_target_type="position",
                override_joint_stiffness={"panda_joint[1-7]": 5000.0, "panda_finger_joint[12]": 600.0},
                override_joint_damping={"panda_joint[1-7]": 180.0, "panda_finger_joint[12]": 60.0},
                run_asset_transformer=False)
            final = URDFImporter(cfg).import_urdf()
        print(f"[arm_sim] franka usd {final}", flush=True)
        return final

    def _reference_robot(self):
        prim = self.stage.DefinePrim("/World/franka", "Xform")
        prim.GetReferences().AddReference(self.robot_usd)
        try:
            prim.GetVariantSet("Physics").SetVariantSelection("physx")
        except Exception:
            pass

    def _create_task_objects(self):
        # Objects for every task are authored once and parked below the table when inactive.
        specs = {
            "red_cube": ((1.0, 0.02, 0.02), 0.045), "blue_cube": ((0.02, 0.08, 1.0), 0.045),
            "green_cube": ((0.02, 0.75, 0.04), 0.045),
        }
        initial_obj_pos = {"red_cube": (0.48, 0.12, 0.023), "blue_cube": (0.52, -0.14, 0.023),
                           "green_cube": (0.40, -0.02, 0.023)}
        for name, (color, side) in specs.items():
            self.object_paths[name] = self._box(f"/World/objects/{name}", initial_obj_pos[name], (side, side, side), color,
                                                rigid=True, mass=0.07, friction=1.8)
        # Open tray/bins: thin bottom plus four walls. Static colliders are enough because success is object-in-container.
        for parent, color in (("tray", (0.03, 0.03, 0.035)), ("red_bin", (0.45, 0.03, 0.03)), ("blue_bin", (0.03, 0.08, 0.45))):
            root = define_prim(f"/World/objects/{parent}", "Xform")
            self.static_paths[parent] = root.GetPath().pathString
            initial_parent_pos = {"tray": (0.56, 0.02, 0.0), "red_bin": (0.1, 0.0, -2.0), "blue_bin": (0.2, 0.0, -2.0)}[parent]
            set_prim_pose(root.GetPath().pathString, initial_parent_pos)
            for suffix, off, size in (
                ("bottom", (0, 0, 0.004), (0.16, 0.16, 0.008)),
                ("wall_px", (0.077, 0, 0.019), (0.006, 0.16, 0.038)),
                ("wall_nx", (-0.077, 0, 0.019), (0.006, 0.16, 0.038)),
                ("wall_py", (0, 0.077, 0.019), (0.16, 0.006, 0.038)),
                ("wall_ny", (0, -0.077, 0.019), (0.16, 0.006, 0.038)),
            ):
                self._box(f"/World/objects/{parent}/{suffix}", off, size, color, rigid=False, friction=1.4)
        # Drawer cabinet with a real open cavity. The shell is a kinematic rigid body made from
        # static wall colliders; the drawer/handle are one rigid assembly on a prismatic joint.
        cabinet = define_prim("/World/objects/cabinet", "Xform")
        self.static_paths["cabinet"] = "/World/objects/cabinet"
        set_prim_pose("/World/objects/cabinet", (0.64, 0.0, 0.0))
        UsdPhysics.RigidBodyAPI.Apply(cabinet)
        try:
            UsdPhysics.RigidBodyAPI.Apply(cabinet).CreateKinematicEnabledAttr().Set(True)
        except Exception:
            pass
        shell_color = (0.32, 0.20, 0.10)
        for suffix, off, size in (
            ("back", (0.115, 0.0, 0.11), (0.01, 0.22, 0.22)),
            ("side_py", (0.0, 0.105, 0.11), (0.24, 0.01, 0.22)),
            ("side_ny", (0.0, -0.105, 0.11), (0.24, 0.01, 0.22)),
            ("bottom", (0.0, 0.0, 0.005), (0.24, 0.22, 0.01)),
            ("top", (0.0, 0.0, 0.215), (0.24, 0.22, 0.01)),
        ):
            self._box(f"/World/objects/cabinet/{suffix}", off, size, shell_color, rigid=False, friction=0.8)
        # dark cavity backing visible through the open front
        self._box("/World/objects/cabinet/cavity", (0.108, 0.0, 0.11), (0.003, 0.19, 0.18), (0.015, 0.015, 0.018), rigid=False)

        drawer_root = define_prim("/World/objects/drawer", "Xform")
        self.object_paths["drawer"] = "/World/objects/drawer"
        set_prim_pose("/World/objects/drawer", (0.52, 0.0, 0.055))
        UsdPhysics.RigidBodyAPI.Apply(drawer_root)
        mass_api = UsdPhysics.MassAPI.Apply(drawer_root)
        mass_api.CreateMassAttr(0.5)
        drawer_color = (0.55, 0.42, 0.24)
        for suffix, off, size in (
            ("floor", (0.0, 0.0, 0.006), (0.17, 0.18, 0.012)),
            ("front", (-0.082, 0.0, 0.045), (0.012, 0.18, 0.09)),
            ("back", (0.082, 0.0, 0.045), (0.012, 0.18, 0.09)),
            ("side_py", (0.0, 0.087, 0.045), (0.17, 0.006, 0.09)),
            ("side_ny", (0.0, -0.087, 0.045), (0.17, 0.006, 0.09)),
        ):
            self._box(f"/World/objects/drawer/{suffix}", off, size, drawer_color, rigid=False, friction=0.7)
        self._box("/World/objects/drawer/handle", (-0.108, 0.0, 0.055), (0.025, 0.11, 0.025), (0.05, 0.05, 0.05), rigid=False, friction=1.8)

        joint = UsdPhysics.PrismaticJoint.Define(self.stage, "/World/objects/drawer_joint")
        joint.CreateBody0Rel().SetTargets(["/World/objects/cabinet"])
        joint.CreateBody1Rel().SetTargets(["/World/objects/drawer"])
        joint.CreateAxisAttr(UsdPhysics.Tokens.x)
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.12, 0.0, -0.055))
        joint.CreateLowerLimitAttr().Set(0.0)
        joint.CreateUpperLimitAttr().Set(0.14)
        # Rotate the joint frames 180 deg about Z so positive joint travel opens toward world -X.
        flip = Gf.Quatf(0.0, 0.0, 0.0, 1.0)
        joint.CreateLocalRot0Attr().Set(flip)
        joint.CreateLocalRot1Attr().Set(flip)
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateStiffnessAttr().Set(0.0)
        drive.CreateDampingAttr().Set(20.0)
        drive.CreateMaxForceAttr().Set(20.0)

        # Apple: rigid Xform root with a squashed sphere body plus visual-only stem/leaf.
        apple = define_prim("/World/objects/apple", "Xform")
        set_prim_pose("/World/objects/apple", (0.5, 0.55, -1.5))
        UsdPhysics.RigidBodyAPI.Apply(apple)
        apple_mass = UsdPhysics.MassAPI.Apply(apple)
        apple_mass.CreateMassAttr(0.08)
        self.object_paths["apple"] = "/World/objects/apple"
        body = UsdGeom.Sphere.Define(self.stage, "/World/objects/apple/body")
        body.CreateRadiusAttr(0.031)
        body_xf = UsdGeom.Xformable(body)
        body_xf.ClearXformOpOrder()
        body_xf.AddScaleOp().Set(Gf.Vec3d(1.0, 1.0, 0.90))
        body.CreateDisplayColorAttr([Gf.Vec3f(0.86, 0.08, 0.07)])
        body_prim = body.GetPrim()
        UsdPhysics.CollisionAPI.Apply(body_prim)
        self._bind_friction(body_prim, 1.8, 1.8)
        stem = UsdGeom.Cylinder.Define(self.stage, "/World/objects/apple/stem")
        stem.CreateRadiusAttr(0.003)
        stem.CreateHeightAttr(0.016)
        stem_xf = UsdGeom.Xformable(stem)
        stem_xf.ClearXformOpOrder()
        stem_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.030))
        stem.CreateDisplayColorAttr([Gf.Vec3f(0.36, 0.20, 0.08)])
        leaf = UsdGeom.Cube.Define(self.stage, "/World/objects/apple/leaf")
        leaf.GetSizeAttr().Set(1.0)
        leaf_xf = UsdGeom.Xformable(leaf)
        leaf_xf.ClearXformOpOrder()
        leaf_xf.AddTranslateOp().Set(Gf.Vec3d(0.011, 0.0, 0.033))
        leaf_xf.AddRotateZOp().Set(25.0)
        leaf_xf.AddScaleOp().Set(Gf.Vec3d(0.018, 0.009, 0.0025))
        leaf.CreateDisplayColorAttr([Gf.Vec3f(0.14, 0.62, 0.14)])

        # Tower of Hanoi: static wood base with 3 low-profile target pads, plus 3 graduated rigid discs.
        hanoi = define_prim("/World/objects/hanoi_base", "Xform")
        set_prim_pose("/World/objects/hanoi_base", (0.4, 0.0, -2.0))
        self.static_paths["hanoi_base"] = "/World/objects/hanoi_base"
        self._box("/World/objects/hanoi_base/plank", (0.0, 0.0, 0.005), (0.11, 0.40, 0.010), (0.58, 0.38, 0.20), rigid=False, friction=1.4)
        for pad_y in (-0.14, 0.0, 0.14):
            pad_tag = str(pad_y).replace("-", "n").replace(".", "p")
            pad = UsdGeom.Cylinder.Define(self.stage, "/World/objects/hanoi_base/pad_" + pad_tag)
            pad.CreateRadiusAttr(0.036)
            pad.CreateHeightAttr(0.003)
            pad_xf = UsdGeom.Xformable(pad)
            pad_xf.ClearXformOpOrder()
            pad_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, float(pad_y), 0.011))
            pad.CreateDisplayColorAttr([Gf.Vec3f(0.24, 0.18, 0.12)])
            pin = UsdGeom.Cylinder.Define(self.stage, "/World/objects/hanoi_base/pin_" + pad_tag)
            pin.CreateRadiusAttr(0.006)
            pin.CreateHeightAttr(0.008)
            pin_xf = UsdGeom.Xformable(pin)
            pin_xf.ClearXformOpOrder()
            pin_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, float(pad_y), 0.013))
            pin.CreateDisplayColorAttr([Gf.Vec3f(0.24, 0.18, 0.12)])
        disc_specs = {
            "hanoi_large": (0.031, (0.88, 0.12, 0.12), (0.45, 0.55, -1.5)),
            "hanoi_medium": (0.024, (0.12, 0.72, 0.22), (0.52, 0.55, -1.5)),
            "hanoi_small": (0.017, (0.12, 0.36, 0.92), (0.59, 0.55, -1.5)),
        }
        for dname, (radius, color, parked) in disc_specs.items():
            root = define_prim("/World/objects/" + dname, "Xform")
            set_prim_pose("/World/objects/" + dname, parked)
            rb = UsdPhysics.RigidBodyAPI.Apply(root)
            dmass = UsdPhysics.MassAPI.Apply(root)
            dmass.CreateMassAttr(0.06)
            self.object_paths[dname] = "/World/objects/" + dname
            disc = UsdGeom.Cylinder.Define(self.stage, "/World/objects/" + dname + "/disc")
            disc.CreateRadiusAttr(radius)
            disc.CreateHeightAttr(0.022)
            disc.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            disc_prim = disc.GetPrim()
            UsdPhysics.CollisionAPI.Apply(disc_prim)
            self._bind_friction(disc_prim, 1.8, 1.8)

    def _create_odin_rig(self):
        define_prim("/World/odin_rig", "Xform")
        # Desired camera pose: over the right/back shoulder looking into the workspace.
        self.odin_pos = np.array([0.06, -0.56, 0.62])
        self.odin_target = np.array([0.50, 0.0, 0.05])
        self.odin_r_cv, self.odin_q_usd = lookat_camera_pose(self.odin_pos, self.odin_target)
        self.odin_T_cv = np.eye(4)
        self.odin_T_cv[:3, :3] = self.odin_r_cv
        self.odin_T_cv[:3, 3] = self.odin_pos

    def _spawn_odin_model(self):
        asset = "/assets/odin1_3d.usd"
        if not os.path.isfile(asset):
            print(f"[arm_sim] Odin1 model missing: {asset}", flush=True)
            return
        try:
            prim = self.stage.DefinePrim("/World/odin_rig/odin1_body", "Xform")
            prim.GetReferences().AddReference(asset)
            for _ in range(3):
                simulation_app.update()
            bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
            bound = bbox_cache.ComputeWorldBound(prim)
            box = bound.ComputeAlignedBox()
            mn = np.array(box.GetMin(), dtype=np.float64)
            mx = np.array(box.GetMax(), dtype=np.float64)
            if not np.all(np.isfinite(mn)) or not np.all(np.isfinite(mx)) or np.any(mx <= mn):
                raise RuntimeError(f"invalid Odin1 model bbox min={mn} max={mx}")
            center = (mn + mx) * 0.5
            corners = np.array([[x, y, z] for x in (mn[0], mx[0]) for y in (mn[1], mx[1]) for z in (mn[2], mx[2])], dtype=np.float64)

            # Odin1 CAD axes established from the converted component geometry: local +Z is the
            # optical/LiDAR front direction and local +Y is the sensor's physical up direction.
            local_front = np.array([0.0, 0.0, 1.0], dtype=np.float64)
            local_up = np.array([0.0, 1.0, 0.0], dtype=np.float64)
            world_front = self.odin_r_cv[:, 2] / np.linalg.norm(self.odin_r_cv[:, 2])
            world_up = -self.odin_r_cv[:, 1] / np.linalg.norm(self.odin_r_cv[:, 1])
            R = basis_rotation(world_front, world_up) @ basis_rotation(local_front, local_up).T

            f_local = local_front / np.linalg.norm(local_front)
            projections = (corners - center) @ f_local
            front_face_local = center + f_local * float(np.max(projections))
            optical_anchor = self.odin_pos - world_front * 0.025
            translation = optical_anchor - R @ front_face_local
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = translation
            set_xform_matrix(prim, T)

            # CAD conversion is visual-only in this scene. Disable any physics schema that a
            # source assembly might carry so the model can never affect PhysX.
            for sub in Usd.PrimRange(prim):
                try:
                    if sub.HasAPI(UsdPhysics.CollisionAPI):
                        UsdPhysics.CollisionAPI(sub).CreateCollisionEnabledAttr().Set(False)
                    if sub.HasAPI(UsdPhysics.RigidBodyAPI):
                        UsdPhysics.RigidBodyAPI(sub).CreateRigidBodyEnabledAttr().Set(False)
                except Exception:
                    pass

            # Mount the post to the bottom/rear shell.
            mount_local = np.array([0.0, mn[1], -0.018], dtype=np.float64)
            mount_world = R @ mount_local + translation
            stand_xy = mount_world[:2]
            pole_top = max(0.08, float(mount_world[2]) - 0.004)
            aluminum = (0.025, 0.030, 0.036)
            self._odin_stand_xy = (float(stand_xy[0]), float(stand_xy[1]))
            self._odin_stand_top = float(pole_top)
            self._visual_box("/World/odin_rig/odin1_stand_post",
                             (float(stand_xy[0]), float(stand_xy[1]), pole_top * 0.5),
                             (0.018, 0.018, pole_top), aluminum)
            self._visual_box("/World/odin_rig/odin1_stand_base",
                             (float(stand_xy[0]), float(stand_xy[1]), 0.004),
                             (0.11, 0.11, 0.008), aluminum)
            self._update_odin_stand_height(-1.021 if getattr(self, "task", "") in REAL_TABLE_TASKS else 0.0)
            extent = mx - mn
            self.odin_model_info = {"bbox_min": mn.tolist(), "bbox_max": mx.tolist(), "extent": extent.tolist(),
                                    "translation": translation.tolist(), "rotation": R.round(8).tolist()}
            print(f"[arm_sim] Odin1 model mounted extent={extent.round(4).tolist()} translation={translation.round(4).tolist()}", flush=True)
        except Exception as exc:
            print(f"[arm_sim] Odin1 model mount warning: {exc}", flush=True)

    def _update_odin_stand_height(self, floor_z: float):
        if not hasattr(self, "_odin_stand_xy") or not hasattr(self, "_odin_stand_top"):
            return
        floor_z = float(floor_z)
        pole_h = max(0.08, float(self._odin_stand_top) - floor_z)
        post_z = floor_z + pole_h * 0.5
        post_thick = 0.022 if floor_z < -0.2 else 0.018
        base_w = 0.22 if floor_z < -0.2 else 0.11
        base_h = 0.014 if floor_z < -0.2 else 0.008
        base_z = floor_z + base_h * 0.5
        x, y = self._odin_stand_xy
        for path, pos, size in (
            ("/World/odin_rig/odin1_stand_post", (x, y, post_z), (post_thick, post_thick, pole_h)),
            ("/World/odin_rig/odin1_stand_base", (x, y, base_z), (base_w, base_w, base_h)),
        ):
            prim = self.stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid():
                continue
            xf = UsdGeom.Xformable(prim)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in pos]))
            xf.AddScaleOp().Set(Gf.Vec3d(*[float(v) for v in size]))

    def _spawn_wrist_odin_model(self):
        asset = "/assets/odin1_3d.usd"
        if not os.path.isfile(asset) or not getattr(self, "hand_path", None):
            return
        try:
            # Measure the source asset in its own local frame. The external model inspection
            # established local +Z=front/optical direction and local +Y=physical up.
            src_stage = Usd.Stage.Open(asset)
            default_prim = src_stage.GetDefaultPrim()
            bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
            box = bbox_cache.ComputeWorldBound(default_prim).ComputeAlignedBox()
            mn = np.array(box.GetMin(), dtype=np.float64)
            mx = np.array(box.GetMax(), dtype=np.float64)
            if not np.all(np.isfinite(mn)) or not np.all(np.isfinite(mx)) or np.any(mx <= mn):
                raise RuntimeError("invalid wrist Odin1 model bbox")
            center = (mn + mx) * 0.5
            corners = np.array([[x, y, z] for x in (mn[0], mx[0]) for y in (mn[1], mx[1]) for z in (mn[2], mx[2])], dtype=np.float64)

            cam_pos = np.array([0.055, 0.0, 0.045], dtype=np.float64)
            tcp_local = np.array([0.0, 0.0, TCP_OFFSET[2]], dtype=np.float64)
            zc = tcp_local - cam_pos
            zc /= np.linalg.norm(zc)
            xr = np.array([0.0, 1.0, 0.0], dtype=np.float64)
            yd = np.cross(zc, xr)
            yd /= np.linalg.norm(yd)
            # CAD local +Z follows the camera optical axis; CAD local +Y follows camera up (-y_down).
            R = basis_rotation(zc, -yd) @ basis_rotation(np.array([0.0, 0.0, 1.0]), np.array([0.0, 1.0, 0.0])).T
            f_local = np.array([0.0, 0.0, 1.0], dtype=np.float64)
            projections = (corners - center) @ f_local
            front_face_local = center + f_local * float(np.max(projections))
            optical_anchor = cam_pos - zc * 0.025
            translation = optical_anchor - R @ front_face_local

            path = self.hand_path + "/odin1_wrist_body"
            prim = self.stage.DefinePrim(path, "Xform")
            prim.GetReferences().AddReference(asset)
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = translation
            set_xform_matrix(prim, T)
            for sub in Usd.PrimRange(prim):
                try:
                    if sub.HasAPI(UsdPhysics.CollisionAPI):
                        UsdPhysics.CollisionAPI(sub).CreateCollisionEnabledAttr().Set(False)
                    if sub.HasAPI(UsdPhysics.RigidBodyAPI):
                        UsdPhysics.RigidBodyAPI(sub).CreateRigidBodyEnabledAttr().Set(False)
                except Exception:
                    pass

            # Dark aluminum mounting arm bridging panda_hand directly to the rear shell of the Odin1 body.
            body_center = translation + R @ center
            hand_attach = np.array([0.0, 0.0, 0.032], dtype=np.float64)
            rear_attach = body_center - zc * 0.015
            v = rear_attach - hand_attach
            arm_len = float(np.linalg.norm(v))
            z_axis = v / arm_len
            y_axis = np.array([0.0, 1.0, 0.0], dtype=np.float64)
            x_axis = np.cross(y_axis, z_axis)
            x_axis /= np.linalg.norm(x_axis)
            y_axis = np.cross(z_axis, x_axis)
            R_arm = np.stack([x_axis, y_axis, z_axis], axis=1)
            T_arm = np.eye(4)
            T_arm[:3, :3] = R_arm
            T_arm[:3, 3] = (hand_attach + rear_attach) * 0.5
            bracket = UsdGeom.Cube.Define(self.stage, self.hand_path + "/odin1_wrist_bracket")
            bracket.GetSizeAttr().Set(1.0)
            set_xform_matrix(bracket, T_arm)
            UsdGeom.Xformable(bracket).AddScaleOp().Set(Gf.Vec3d(0.018, 0.022, arm_len + 0.012))
            bracket.CreateDisplayColorAttr([Gf.Vec3f(0.018, 0.022, 0.028)])
            self.wrist_odin_model_info = {"path": path, "extent": (mx - mn).tolist(), "translation": translation.tolist()}
            print(f"[arm_sim] wrist Odin1 model mounted path={path} translation={translation.round(4).tolist()}", flush=True)
        except Exception as exc:
            print(f"[arm_sim] wrist Odin1 model mount warning: {exc}", flush=True)

    def _set_gui_overview_camera(self, position=None, target=None, focal_length=None):
        if not getattr(self, "_gui_camera_pending", False) and position is None and target is None:
            return {"ok": False, "error": "gui camera not pending"}
        try:
            import omni.kit.viewport.utility as viewport_utility
            from omni.kit.viewport.utility.camera_state import ViewportCameraState
            viewport = viewport_utility.get_active_viewport()
            if viewport is None:
                return {"ok": False, "error": "no active viewport"}
            position = position or [-0.45, -0.66, 0.85]
            target = target or [0.40, 0.0, 0.18]
            camera_state = ViewportCameraState(viewport=viewport)
            camera_state.set_position_world(Gf.Vec3d(*[float(v) for v in position]), True)
            camera_state.set_target_world(Gf.Vec3d(*[float(v) for v in target]), True)
            focal_length = 24.0 if focal_length is None else float(focal_length)
            camera_state.usd_camera.GetFocalLengthAttr().Set(focal_length)
            self._gui_camera_pending = False
            print(f"[arm_sim] GUI overview camera set pos={position} target={target} focal={focal_length}", flush=True)
            return {"ok": True, "position": position, "target": target, "focal_length": focal_length}
        except Exception as exc:
            print(f"[arm_sim] GUI overview camera warning: {exc}", flush=True)
            self._gui_camera_pending = False
            return {"ok": False, "error": str(exc)}

    def _init_robot(self):
        from isaacsim.core.experimental.prims import Articulation
        # Several updates let the referenced asset finish loading before wrapper creation.
        for _ in range(5):
            simulation_app.update()
        self.robot = Articulation("/World/franka")
        print("[arm_sim] dofs", self.robot.dof_names, flush=True)
        try:
            self.robot.set_dof_armatures(0.1)
        except Exception as exc:
            print(f"[arm_sim] armature setup warning: {exc}", flush=True)
        # Isaac's USD backend expects angular gains in radians at this API boundary and
        # converts them back to the degree-denominated USD drive values. These values write
        # stiffness=400 and damping=80 on the revolute Panda joints (validated in the control probe).
        try:
            self.robot.set_dof_gains([22918.0] * 7, [4583.0] * 7, dof_indices=list(range(7)))
            print("[arm_sim] arm gains set", flush=True)
        except Exception as exc:
            print(f"[arm_sim] arm gain setup warning: {exc}", flush=True)
        # Find hand link path by suffix.
        self.hand_path = None
        for prim in self.stage.Traverse():
            if prim.GetName() == "panda_hand":
                self.hand_path = prim.GetPath().pathString
                break
        if not self.hand_path:
            raise RuntimeError("panda_hand prim not found")
        print(f"[arm_sim] hand path {self.hand_path}", flush=True)
        self._configure_finger_drives()

    def _configure_finger_drives(self):
        # The modular Franka USD leaves finger joint 2 undriven (URDF mimic metadata is not a
        # PhysX drive). Give both prismatic fingers explicit, strong linear position drives.
        fixed = []
        for prim in self.stage.Traverse():
            if prim.GetName() not in ("panda_finger_joint1", "panda_finger_joint2"):
                continue
            drive = UsdPhysics.DriveAPI.Apply(prim, "linear")
            drive.CreateStiffnessAttr().Set(2000.0)
            drive.CreateDampingAttr().Set(100.0)
            drive.CreateMaxForceAttr().Set(80.0)
            drive.CreateTargetPositionAttr().Set(0.04)
            if prim.HasAttribute("physics:lowerLimit"):
                prim.GetAttribute("physics:lowerLimit").Set(0.0)
            if prim.HasAttribute("physics:upperLimit"):
                prim.GetAttribute("physics:upperLimit").Set(0.04)
            state_attr = prim.GetAttribute("state:linear:physics:position")
            if state_attr:
                state_attr.Set(0.04)
            fixed.append(prim.GetPath().pathString)
        # High-friction physics material on the two convex finger collision meshes.
        mat = UsdShade.Material.Define(self.stage, "/World/FingerPadsPhysMat")
        pmat = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pmat.CreateStaticFrictionAttr(2.0)
        pmat.CreateDynamicFrictionAttr(2.0)
        pmat.CreateRestitutionAttr(0.0)
        pads = []
        for prim in self.stage.Traverse():
            path = prim.GetPath().pathString
            if prim.GetName() == "finger_1" and ("panda_leftfinger" in path or "panda_rightfinger" in path):
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, materialPurpose="physics")
                pads.append(path)
        print(f"[arm_sim] finger drives fixed: {fixed}; high-friction pads: {pads}", flush=True)

    def _init_sensors(self):
        if os.environ.get("ARM_SKIP_SENSORS") == "1":
            self.suite = None
            self.odin_rtx = None
            self.latest = {}
            print("[arm_sim] sensors skipped by ARM_SKIP_SENSORS", flush=True)
            return
        # Odin1 through the repository SensorSuite. The calibration supplies intrinsics and the
        # odin1 RTX LiDAR profile; extrinsics are replaced by the fixed over-shoulder rig pose.
        calib = "/workspace/r2s2r/configs/calibration/odin1"
        if not os.path.isdir(calib):
            calib = str(_PROJECT / "configs" / "calibration" / "odin1")
        self.suite = SensorSuite(calib, "/World/odin_rig", camera_render_scale=0.5,
                                 camera_clip_near=0.02, camera_clip_far=8.0,
                                 camera_depth=True, camera_depth_mode="distance_to_image_plane")
        self.suite._use_rimu = False
        self.suite._suite_prim_path = None
        cam_cfg = self.suite._sensor_configs.get("camera1")
        lidar_cfg = self.suite._sensor_configs.get("lidar1")
        if os.environ.get("ARM_SKIP_LIDAR") == "1":
            self.suite._sensor_configs.pop("lidar1", None)
            lidar_cfg = None
        if cam_cfg:
            cam_cfg["raw_cfg"]["enabled"] = True
            cam_cfg["translation"] = self.odin_pos.copy()
            cam_cfg["rotation"] = self.odin_q_usd.copy()
        if lidar_cfg:
            lidar_cfg["raw_cfg"]["enabled"] = True
            lidar_cfg["translation"] = self.odin_pos + np.array([0.0, 0.0, 0.025])
            lidar_cfg["rotation"] = lidar_orientation_from_cv(self.odin_r_cv)
        self.suite.build(self.world)
        odin_sensor0 = self.suite.get_sensor("camera1")
        if odin_sensor0 is not None:
            prim = self.stage.GetPrimAtPath(odin_sensor0.prim_path)
            prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*[float(v) for v in self.odin_pos]))
            q = self.odin_q_usd
            try:
                prim.GetAttribute("xformOp:orient").Set(Gf.Quatd(float(q[0]), float(q[1]), float(q[2]), float(q[3])))
            except Exception:
                prim.GetAttribute("xformOp:orient").Set(Gf.Quatf(float(q[0]), float(q[1]), float(q[2]), float(q[3])))
        self.suite.initialize()
        self._refresh_camera_models()
        odin_sensor = self.suite.get_sensor("camera1")
        self.odin_rtx = self._make_rtx_camera(odin_sensor.prim_path, odin_sensor.get_resolution())
        if self.odin_rtx is None:
            self._enable_legacy_camera(odin_sensor, "distance_to_image_plane")
        # Wrist camera as a direct USD camera under panda_hand; exact world pose is read every frame.
        self.wrist_path = self.hand_path + "/wrist_camera"
        if os.environ.get("ARM_SKIP_WRIST") != "1":
            if not self.stage.GetPrimAtPath(self.wrist_path).IsValid():
                UsdGeom.Camera.Define(self.stage, self.wrist_path)
            # Camera axes in hand coordinates: forward +Z, image right +Y, image down -X.
            cam_pos = np.array([0.055, 0.0, 0.045], dtype=np.float64)
            zc = np.array([0.0, 0.0, TCP_OFFSET[2]], dtype=np.float64) - cam_pos
            zc /= np.linalg.norm(zc)
            xr = np.array([0.0, 1.0, 0.0]); yd = np.cross(zc, xr)
            yd /= np.linalg.norm(yd)
            r_cv_local = np.stack([xr, yd, zc], axis=1)
            r_usd_local = np.stack([xr, -yd, -zc], axis=1)
            Tlocal = np.eye(4); Tlocal[:3, :3] = r_usd_local; Tlocal[:3, 3] = cam_pos
            set_xform_matrix(self.stage.GetPrimAtPath(self.wrist_path), Tlocal)
            self._setup_camera_render(self.wrist_path, "wrist", (640, 360), fx=float(self.K_odin[0, 0]), fy=float(self.K_odin[1, 1]))
        self.odom_name = "camera1"
        self._refresh_camera_models()
        print("[arm_sim] sensors initialized", flush=True)

    def _make_rtx_camera(self, prim_path, resolution):
        try:
            from isaacsim.sensors.experimental.rtx import CameraSensor
            width, height = resolution
            sensor = CameraSensor(prim_path, resolution=(int(height), int(width)),
                                  annotators=["rgb", "distance_to_image_plane"])
            print(f"[arm_sim] rtx camera acquisition enabled: {prim_path}", flush=True)
            return sensor
        except Exception as exc:
            print(f"[arm_sim] rtx camera acquisition failed for {prim_path}: {exc}", flush=True)
            return None

    def _enable_legacy_camera(self, camera, depth_mode):
        """Use the deprecated-but-present Isaac camera acquisition path when available.

        Custom Replicator writers are playback/orchestrator-gated in 6.2 headless manual
        stepping; isaacsim.sensors.camera.Camera owns the SDG pipeline evaluation callback.
        """
        if camera is None or not hasattr(camera, "initialize") or not hasattr(camera, "get_rgb"):
            return None
        try:
            camera.initialize()
            if hasattr(camera, "attach_annotator"):
                camera.attach_annotator(depth_mode)
            print(f"[arm_sim] direct camera acquisition enabled: {camera.prim_path}", flush=True)
            return camera
        except Exception as exc:
            print(f"[arm_sim] direct camera acquisition failed for {getattr(camera, 'prim_path', '?')}: {exc}", flush=True)
            return None

    def _camera_rgb_depth(self, camera, depth_mode="distance_to_image_plane"):
        if camera is not None and hasattr(camera, "get_data") and not hasattr(camera, "get_rgb"):
            try:
                rgbw, _ = camera.get_data("rgb")
                depw, _ = camera.get_data(depth_mode)
                rgb = rgbw.numpy() if rgbw is not None else None
                dep = depw.numpy() if depw is not None else None
                if rgb is not None and rgb.ndim == 3 and rgb.shape[2] == 4:
                    rgb = rgb[:, :, :3]
                if dep is not None and dep.ndim == 3 and dep.shape[2] == 1:
                    dep = dep[:, :, 0]
                return rgb, dep
            except Exception:
                return None, None
        if camera is not None and hasattr(camera, "get_rgb"):
            rgb = camera.get_rgb()
            dep = None
            if depth_mode == "distance_to_image_plane" and hasattr(camera, "get_depth"):
                dep = camera.get_depth()
            elif hasattr(camera, "_custom_annotators") and depth_mode in camera._custom_annotators:
                dep = camera._custom_annotators[depth_mode].get_data()
            if rgb is not None:
                rgb = np.asarray(rgb)
            if dep is not None:
                dep = np.asarray(dep)
            return rgb, dep
        return None, None

    def _setup_camera_render(self, prim_path, name, resolution, fx, fy):
        import omni.replicator.core as rep
        width, height = resolution
        cam = UsdGeom.Camera(self.stage.GetPrimAtPath(prim_path))
        h_ap = 20.955
        focal = fx * h_ap / width
        v_ap = focal * height / fy
        cam.GetFocalLengthAttr().Set(float(focal))
        cam.GetHorizontalApertureAttr().Set(float(h_ap))
        cam.GetVerticalApertureAttr().Set(float(v_ap))
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.02, 8.0))
        entry = {"path": prim_path, "render_size": resolution, "src_intr": None, "camera": None}
        entry["camera"] = self._make_rtx_camera(prim_path, resolution)
        if entry["camera"] is None:
            try:
                from isaacsim.sensors.camera import Camera as LegacyCamera
                legacy = LegacyCamera(prim_path=prim_path, resolution=resolution)
                entry["camera"] = self._enable_legacy_camera(legacy, "distance_to_image_plane")
            except Exception as exc:
                print(f"[arm_sim] legacy wrist camera unavailable: {exc}", flush=True)
        if entry["camera"] is None:
            rp = rep.create.render_product(prim_path, resolution, force_new=True)
            rgbw = create_camera_writer(rp)
            depw = create_camera_depth_writer(rp, "distance_to_image_plane")
            entry.update({"rp": rp, "rgbw": rgbw, "depw": depw})
        self.latest[name] = entry

    def _refresh_camera_models(self):
        # Odin render is 800x648; center-crop vertically to 800x450 then resize to 640x360.
        intr = self.suite.camera_intrinsics("camera1") or {"fx": 368.68, "fy": 368.65, "width": 800, "height": 648}
        self.odin_render_intr = dict(intr)
        crop_h = 450
        yoff = (int(intr.get("height", 648)) - crop_h) // 2
        sx = 640.0 / int(intr.get("width", 800))
        sy = 360.0 / crop_h
        self.K_odin = np.array([[float(intr["fx"])*sx, 0, float(intr.get("cx", intr.get("width", 800)/2))*sx],
                                [0, float(intr["fy"])*sy, (float(intr.get("cy", intr.get("height", 648)/2))-yoff)*sy],
                                [0, 0, 1]], dtype=np.float64)
        self.odin_crop_y = yoff
        self.odin_crop_h = crop_h
        self.K_wrist = self.K_odin.copy()

    @staticmethod
    def _invert_T(T):
        T = np.asarray(T, dtype=np.float64)
        out = np.eye(4)
        out[:3, :3] = T[:3, :3].T
        out[:3, 3] = -T[:3, :3].T @ T[:3, 3]
        return out

    def _wrist_fk_pose(self):
        if self.T_hand_wrist_cv is None:
            return self._camera_world_cv(self.wrist_path)
        return self.ik.hand_pose(self._dof_positions()) @ self.T_hand_wrist_cv

    def _init_pose_tracking(self):
        if self.pose_trackers or not getattr(self, "wrist_path", None):
            return
        try:
            wrist_true = self._camera_world_cv(self.wrist_path)
            hand_fk = self.ik.hand_pose(self._dof_positions())
            self.T_hand_wrist_cv = self._invert_T(hand_fk) @ wrist_true
            ext_path = self.suite.get_sensor("camera1").prim_path
            self.pose_trackers = {
                "odin_ext": OdinPoseTracker("odin_ext", lambda: self._camera_world_cv(ext_path), lambda: self.odin_T_cv, seed=1),
                "odin_wrist": OdinPoseTracker("odin_wrist", lambda: self._camera_world_cv(self.wrist_path), self._wrist_fk_pose, seed=2),
            }
            for tracker in self.pose_trackers.values():
                tracker.reset()
            print("[arm_sim] Odin pose trackers initialized", flush=True)
        except Exception as exc:
            print(f"[arm_sim] Odin pose tracker init warning: {exc}", flush=True)

    def recalibrate_pose(self):
        self._init_pose_tracking()
        for tracker in self.pose_trackers.values():
            tracker.reset()
        return self._pose_payload()

    def _pose_payload(self):
        self._init_pose_tracking()
        return {name: tracker.update() for name, tracker in self.pose_trackers.items()}

    def _pose_matrix(self, poses, name, fallback):
        if self.pose_source == "odin_pose":
            try:
                return np.asarray(poses[name]["T_base_cam_cv"], dtype=np.float64)
            except Exception:
                pass
        return np.asarray(fallback, dtype=np.float64)

    # ---- helpers ----
    def _dof_positions(self):
        arr = self.robot.get_dof_positions().numpy()[0]
        out = np.zeros(9, dtype=np.float64)
        out[:min(9, len(arr))] = arr[:min(9, len(arr))]
        return out

    def _set_q_target(self, q):
        data = np.asarray(q, dtype=np.float32).copy()
        if len(data) < len(self.robot.dof_names):
            data = np.pad(data, (0, len(self.robot.dof_names)-len(data)), constant_values=0.0)
        self.robot.set_dof_position_targets(data[:len(self.robot.dof_names)].reshape(1, -1))

    def tcp(self):
        return self.ik.tcp_pose(self._dof_positions())

    def hand_world(self):
        return world_transform(self.stage, self.hand_path)

    def gripper_state(self):
        q = self._dof_positions()
        width = float(q[7] + q[8]) if len(q) >= 9 else 0.0
        if self.grasp_assist:
            width = max(width, float(self.grasp_assist.get("width_m", 0.042)))
        opening = int(self.last_grasp_opening)
        holding = bool(self.grasp_assist) or bool(opening == 0 and 0.006 < width < 0.076)
        return {"width_m": width, "opening": opening, "holding": holding,
                "finger1": float(q[7]) if len(q) > 7 else 0.0, "finger2": float(q[8]) if len(q) > 8 else 0.0}

    def object_poses(self):
        out = {}
        for name, path in {**self.object_paths, **self.static_paths}.items():
            T = world_transform(self.stage, path)
            out[name] = {"pos": T[:3, 3].round(6).tolist(), "T_world": T.round(6).tolist()}
        if self.task in REAL_TABLE_TASKS:
            out["real_red_box"] = {"pos": [0.792, -0.011, 0.045]}
        return out

    def success_state(self):
        objs = self.object_poses()
        result = {}
        for cube in ("red_cube", "blue_cube", "green_cube"):
            p = np.array(objs.get(cube, {}).get("pos", [0, 0, -99]))
            if self.task == "pick_place":
                c = np.array(objs.get("tray", {}).get("pos", [9, 9, 9]))
            elif self.task == "color_sort":
                c = np.array(objs.get("red_bin" if cube == "red_cube" else "blue_bin", {}).get("pos", [9, 9, 9]))
            else:
                c = np.array(objs.get("drawer", {}).get("pos", [9, 9, 9]))
            if self.task == "real_table":
                result[cube] = bool(0.68 <= p[0] <= 0.90 and -0.16 <= p[1] <= 0.14
                                    and -0.01 <= p[2] <= 0.12 and cube in ("blue_cube", "green_cube"))
            else:
                result[cube] = bool(abs(p[0]-c[0]) < 0.075 and abs(p[1]-c[1]) < 0.075 and -0.01 < p[2]-c[2] < 0.05)
        if self.task == "real_table_apple":
            ap = np.array(objs.get("apple", {}).get("pos", [0, 0, -99]))
            result["apple"] = bool(0.68 <= ap[0] <= 0.90 and -0.16 <= ap[1] <= 0.14 and -0.01 <= ap[2] <= 0.14)
        if self.task == "real_table_hanoi":
            for dn in ("hanoi_large", "hanoi_medium", "hanoi_small"):
                dp = np.array(objs.get(dn, {}).get("pos", [0, 0, -99]))
                result[dn] = bool(0.39 <= dp[0] <= 0.53 and 0.08 <= dp[1] <= 0.20)
        if self.task == "pick_place":
            success = result["red_cube"]
        elif self.task == "color_sort":
            success = result["red_cube"] and result["blue_cube"]
        elif self.task == "real_table":
            success = (result["blue_cube"] or result["green_cube"]) and not bool(self.gripper_state().get("holding"))
        elif self.task == "real_table_apple":
            success = result.get("apple", False) and not bool(self.gripper_state().get("holding"))
        elif self.task == "real_table_hanoi":
            pl = np.array(objs.get("hanoi_large", {}).get("pos", [0, 0, -99]))
            pm = np.array(objs.get("hanoi_medium", {}).get("pos", [0, 0, -99]))
            psm = np.array(objs.get("hanoi_small", {}).get("pos", [0, 0, -99]))
            ordered = pl[2] < pm[2] < psm[2]
            success = (result.get("hanoi_large", False) and result.get("hanoi_medium", False)
                       and result.get("hanoi_small", False) and ordered
                       and not bool(self.gripper_state().get("holding")))
        else:
            success = result["red_cube"] or result["blue_cube"]
        return success, result

    def state(self):
        T = self.tcp()
        success, per = self.success_state()
        poses = self._pose_payload()
        return {"task": self.task, "tcp_xyz": T[:3, 3].round(6).tolist(), "T_base_tcp": T.round(6).tolist(),
                "joints": self._dof_positions().round(6).tolist(), "gripper": self.gripper_state(),
                "success": bool(success), "object_success": per, "camera_mode": self.camera_mode,
                "depth_mode": self.depth_mode, "pose_source": self.pose_source, "odin_poses": poses,
                "step": self.step_count, "camera_K": {"odin_ext": self.K_odin.round(8).tolist(), "odin_wrist": self.K_wrist.round(8).tolist()},
                "object_positions": {k: v.get("pos") for k, v in self.object_poses().items()}}

    # ---- grasp assist ----
    def _set_object_translation(self, path, pos):
        prim = self.stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            return
        xf = UsdGeom.Xformable(prim)
        for op in xf.GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                op.Set(Gf.Vec3d(*[float(v) for v in pos]))
                return

    def _set_kinematic(self, path, enabled):
        prim = self.stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            return
        try:
            api = UsdPhysics.RigidBodyAPI.Apply(prim)
            api.CreateKinematicEnabledAttr().Set(bool(enabled))
            if not enabled:
                try:
                    api.CreateVelocityAttr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
                    api.CreateAngularVelocityAttr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
                except Exception:
                    pass
        except Exception as exc:
            print(f"[arm_sim] kinematic grasp flag warning: {exc}", flush=True)

    def _set_collision(self, path, enabled):
        prim = self.stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            return
        try:
            prims = [prim]
            todo = list(prim.GetChildren())
            while todo:
                child = todo.pop(0)
                prims.append(child)
                todo.extend(list(child.GetChildren()))
            for p in prims:
                UsdPhysics.CollisionAPI.Apply(p).CreateCollisionEnabledAttr().Set(bool(enabled))
        except Exception as exc:
            print(f"[arm_sim] collision grasp flag warning: {exc}", flush=True)

    def _try_grasp_assist(self):
        self.grasp_assist = None
        width = self.gripper_state()["width_m"]
        if not (0.03 < width < 0.075):
            return
        T = self.tcp()
        best = None
        for name in ("red_cube", "blue_cube", "green_cube", "apple", "hanoi_large", "hanoi_medium", "hanoi_small"):
            path = self.object_paths.get(name)
            if not path:
                continue
            p = np.array(self.object_poses().get(name, {}).get("pos", [9, 9, 9]), dtype=np.float64)
            dist = float(np.linalg.norm(p - T[:3, 3]))
            if dist < 0.045 and (best is None or dist < best[0]):
                best = (dist, name, path, p)
        if best is None:
            return
        _dist, name, path, p = best
        rel = T[:3, :3].T @ (p - T[:3, 3])
        attached_width = max(0.036, min(0.055, float(width)))
        self._set_kinematic(path, True)
        self._set_collision(path, False)
        self.grasp_assist = {"name": name, "path": path, "rel": rel.copy(), "width_m": attached_width}
        self.finger_target = attached_width * 0.5
        q = self._dof_positions()
        q[7] = q[8] = self.finger_target
        self._set_q_target(q)
        print(f"[arm_sim] grasp assist attached {name} rel={rel.round(4).tolist()} width={attached_width:.4f}", flush=True)

    def _release_grasp_assist(self):
        if self.grasp_assist:
            self._set_collision(self.grasp_assist["path"], True)
            self._set_kinematic(self.grasp_assist["path"], False)
            print(f"[arm_sim] grasp assist released {self.grasp_assist['name']}", flush=True)
        self.grasp_assist = None

    def _update_grasp_assist(self):
        if not self.grasp_assist:
            return
        T = self.tcp()
        pos = T[:3, 3] + T[:3, :3] @ self.grasp_assist["rel"]
        self._set_object_translation(self.grasp_assist["path"], pos)

    # ---- movement ----
    def _guarded(self, T):
        p = T[:3, 3].copy()
        p[0] = min(max(p[0], WORKSPACE["x"][0]), WORKSPACE["x"][1])
        p[1] = min(max(p[1], WORKSPACE["y"][0]), WORKSPACE["y"][1])
        z_min = 0.015 if float(T[2, 0]) < -0.9 else max(WORKSPACE["z"][0], 0.008)
        p[2] = min(max(p[2], z_min), WORKSPACE["z"][1])
        if p[2] < 0.36:
            r = math.hypot(p[0], p[1])
            if r < 0.21:
                if r < 1e-4:
                    p[0], p[1] = 0.21, 0.0
                else:
                    scale = 0.21 / r
                    p[0], p[1] = p[0] * scale, p[1] * scale
        if p[0] > 0:
            r_fwd = math.hypot(p[0], p[1])
            if r_fwd > 0.80:
                scale_fwd = 0.80 / r_fwd
                p[0], p[1] = p[0] * scale_fwd, p[1] * scale_fwd
        out = T.copy(); out[:3, 3] = p
        return out

    def _interpolate_pose(self, Ta, Tb):
        dist = float(np.linalg.norm(Tb[:3, 3]-Ta[:3, 3]))
        rotdeg = angle_between(Ta[:3, :3], Tb[:3, :3])
        if not (math.isfinite(dist) and math.isfinite(rotdeg)):
            raise ValueError(f"non-finite interpolation input: dist={dist}, rotdeg={rotdeg}, joints={self._dof_positions().tolist()}")
        qa, qb = mat3_to_quat_wxyz(Ta[:3, :3]), mat3_to_quat_wxyz(Tb[:3, :3])
        if float(qa @ qb) < 0:
            qb = -qb

        def oriented(pos, t):
            q = qa*(1-t)+qb*t
            q /= np.linalg.norm(q)
            T = np.eye(4); T[:3, :3] = quat_to_mat_wxyz(q)
            T[:3, 3] = pos
            return T

        pa = np.asarray(Ta[:3, 3], dtype=np.float64)
        pb = np.asarray(Tb[:3, 3], dtype=np.float64)
        ab = pb[:2] - pa[:2]
        denom = float(ab @ ab)
        if denom > 1e-12:
            u = max(0.0, min(1.0, float(-(pa[:2] @ ab) / denom)))
            line_r = float(np.linalg.norm(pa[:2] + u*ab))
        else:
            line_r = float(np.linalg.norm(pa[:2]))
        crosses_sides = (pa[0] > 0.05 and pb[0] < -0.05) or (pa[0] < -0.05 and pb[0] > 0.05)
        low_direct = pa[2] < 0.45 and pb[2] < 0.45
        needs_base_detour = crosses_sides or (low_direct and line_r < 0.25)

        if not needs_base_detour:
            n = max(2, int(math.ceil(max(dist/0.010, math.radians(rotdeg)/math.radians(3.0)))) + 1)
            for i in range(1, n+1):
                t = i/n
                yield oriented(pa*(1-t)+pb*t, t)
            return

        z_safe = max(float(pa[2]), float(pb[2]), 0.22)
        theta_a = math.atan2(float(pa[1]), float(pa[0]))
        theta_b = math.atan2(float(pb[1]), float(pb[0]))
        radius = 0.30
        path = [pa.copy()]

        def add_line(target, spacing=0.012):
            target = np.asarray(target, dtype=np.float64)
            start = path[-1]
            length = float(np.linalg.norm(target-start))
            if length < 1e-6:
                return
            nseg = max(1, int(math.ceil(length/spacing)))
            for j in range(1, nseg+1):
                path.append(start + (target-start)*(j/nseg))

        # Climb vertically first, enter the safety circle, follow raw-angle polar
        # interpolation inside [-pi, pi] at r=0.30, then leave radially and descend.
        if pa[2] < z_safe - 0.01:
            add_line([pa[0], pa[1], z_safe])
        start_ring = np.array([radius*math.cos(theta_a), radius*math.sin(theta_a), z_safe])
        if np.linalg.norm(path[-1][:2]-start_ring[:2]) > 0.015:
            add_line(start_ring)
        arc_len = max(abs(theta_b-theta_a)*radius, 0.01)
        narc = max(2, int(math.ceil(arc_len/0.012)))
        for j in range(1, narc+1):
            th = theta_a + (theta_b-theta_a)*(j/narc)
            path.append(np.array([radius*math.cos(th), radius*math.sin(th), z_safe]))
        add_line([pb[0], pb[1], z_safe])
        if pb[2] < z_safe - 0.01:
            add_line(pb)

        # Remove consecutive duplicates and map the whole safe path onto one smooth
        # orientation interpolation so pitch/yaw/roll never snap at segment joins.
        dedup = [path[0]]
        for point in path[1:]:
            if np.linalg.norm(point-dedup[-1]) > 1e-7:
                dedup.append(point)
        if len(dedup) == 1:
            yield oriented(pb, 1.0)
            return
        for i, point in enumerate(dedup[1:], 1):
            yield oriented(point, i/(len(dedup)-1))

    def _execute_waypoints(self, waypoints, speed=1.0):
        waypoints = list(waypoints)
        qseed = self._dof_positions()
        planned = []
        for T in waypoints:
            T = self._guarded(T)
            qseed, err = self.ik.solve(qseed, T)
            if err[0] > 0.008:
                return {"moved": False, "error": f"ik failed: position error {err[0]*1000:.1f} mm", "end": self.tcp().tolist()}
            planned.append((qseed.copy(), T))
        steps_per = max(2, int(round(5/max(0.2, float(speed or 1.0)))))
        for q, _T in planned:
            qq = q.copy()
            qq[7:9] = self.finger_target
            self._set_q_target(qq)
            for _ in range(steps_per):
                self.world.step(render=True)
                self._update_grasp_assist()
                self._refresh_frame_cache()
        # Plain PhysX PD drives have no gravity feedforward, so the steady-state joints sit
        # slightly below the commanded posture in low tabletop configurations. Add a small
        # bounded joint-space correction around the final IK solution; this is feedback servoing,
        # not a task-specific hardcode.
        target = self._guarded(waypoints[-1])
        qdes = planned[-1][0].copy()
        qcmd = qdes.copy()
        end = self.tcp()
        pe, ae = pose_error(end, target)
        for _attempt in range(3):
            if pe < 0.006 and ae < 2.0:
                break
            cur = self._dof_positions()
            correction = np.clip(qdes[:7] - cur[:7], -0.15, 0.15)
            if float(np.max(np.abs(correction))) < 0.002:
                break
            qcmd[:7] = qdes[:7] + correction
            qq = qcmd.copy()
            qq[7:9] = self.finger_target
            self._set_q_target(qq)
            for _ in range(max(8, steps_per)):
                self.world.step(render=True)
                self._update_grasp_assist()
                self._refresh_frame_cache()
            end = self.tcp()
            pe, ae = pose_error(end, target)
        return {"moved": True, "end": end.tolist(), "target": target.tolist(),
                "pos_error_m": pe, "angle_error_deg": ae, "reached": bool(pe < 0.008 and ae < 4.0),
                "state": self.state()}

    def goto(self, body):
        xyz = body.get("xyz") or [body.get("x"), body.get("y"), body.get("z")]
        if body.get("pose") is not None:
            T = np.asarray(body["pose"], dtype=np.float64).reshape(4, 4)
        else:
            if xyz is None or any(v is None for v in xyz):
                raise ValueError("goto needs xyz or pose")
            cur = self.tcp()
            pitch = float(body.get("pitch", 90.0))
            yaw = float(body.get("yaw", 180.0))
            roll = float(body.get("roll", 0.0))
            T = np.eye(4); T[:3, :3] = rotation_of(pitch, yaw, roll); T[:3, 3] = xyz
        cur = self.tcp()
        res = self._execute_waypoints(self._interpolate_pose(cur, T), body.get("speed") or 1.0)
        if body.get("grip") is not None:
            res["gripper"] = self.gripper(body.get("grip"))
        return {"result": res, **res}

    def arc(self, body):
        center = np.asarray(body.get("center"), dtype=np.float64)
        axis = np.asarray(body.get("axis", [0, 0, 1]), dtype=np.float64)
        axis /= np.linalg.norm(axis)
        angle = float(body.get("angle", 0.0))
        if abs(angle) > 180:
            angle = math.radians(angle)
        start = self.tcp()
        rel = start[:3, 3]-center
        c, s = math.cos(angle), math.sin(angle)
        K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        R = np.eye(3)*c + (1-c)*np.outer(axis, axis) + s*K
        end = start.copy(); end[:3, 3] = center + R@rel; end[:3, :3] = R@start[:3, :3]
        res = self._execute_waypoints(self._interpolate_pose(start, end), body.get("speed") or 1.0)
        return {"result": res, **res}

    def home(self, speed=1.0):
        # Home is also the recovery action after a contact-disturbed move. Drive a fixed,
        # collision-free joint configuration directly instead of depending on Cartesian IK
        # convergence from an arbitrary branch.
        qhome = np.concatenate([HOME_Q7, [0.04, 0.04]])
        cur = self._dof_positions()
        maxdiff = float(np.max(np.abs(qhome[:7] - cur[:7])))
        if maxdiff > 0.8:
            q = qhome.copy(); q[7:9] = self.finger_target
            self.robot.set_dof_positions(q.reshape(1, -1))
            self._set_q_target(q)
            for _ in range(15):
                self.world.step(render=True)
                self._update_grasp_assist()
                self._refresh_frame_cache()
        else:
            n = max(8, int(math.ceil(maxdiff / 0.10)))
            for i in range(1, n + 1):
                q = cur.copy()
                q[:7] = cur[:7] * (1.0 - i / n) + qhome[:7] * (i / n)
                q[7:9] = self.finger_target
                self._set_q_target(q)
                for _ in range(max(2, int(round(3 / max(0.2, float(speed or 1.0)))))):
                    self.world.step(render=True)
                    self._update_grasp_assist()
                    self._refresh_frame_cache()
            for _ in range(12):
                self.world.step(render=True)
                self._update_grasp_assist()
                self._refresh_frame_cache()
        T = np.eye(4); T[:3, :3] = rotation_of(90, 180, 0); T[:3, 3] = [0.35, 0.0, 0.36]
        # Finish with the normal short Cartesian servo now that the arm is back on the home branch.
        res = self._execute_waypoints(self._interpolate_pose(self.tcp(), T), speed)
        self.gripper("open")
        res["state"] = self.state()
        return {"result": res, **res}

    def gripper(self, value):
        opening = value
        if isinstance(value, str):
            opening = 1 if value.lower() in ("open", "1", "true") else 0
        opening = int(bool(opening))
        self.last_grasp_opening = opening
        self.finger_target = 0.04 if opening else 0.0
        if opening:
            self._release_grasp_assist()
        q = self._dof_positions()
        q[7] = q[8] = self.finger_target
        self._set_q_target(q)
        for _ in range(30):
            self.world.step(render=True)
            self._update_grasp_assist()
            self._refresh_frame_cache()
        if not opening:
            self._try_grasp_assist()
        st = self.gripper_state()
        return {"result": st, **st}

    def wait(self, body):
        seconds = float(body.get("seconds", body.get("duration", 0.5)))
        n = max(1, int(round(seconds*60)))
        for _ in range(n):
            self.world.step(render=True)
            self._update_grasp_assist()
            self._refresh_frame_cache()
        return {"result": {"waited_s": seconds}, "state": self.state()}

    # ---- tasks ----
    def _set_collision_enabled(self, path, enabled):
        prim = self.stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            return
        for sub in Usd.PrimRange(prim):
            try:
                UsdPhysics.CollisionAPI.Apply(sub).CreateCollisionEnabledAttr().Set(bool(enabled))
            except Exception:
                pass

    def _set_real_table_scene(self, active):
        env = self.stage.GetPrimAtPath("/World/Environment")
        if env and env.IsValid():
            if active:
                set_prim_pose("/World/Environment", tuple(self.scene_position))
                UsdGeom.Imageable(env).MakeVisible()
            else:
                set_prim_pose("/World/Environment", (0.0, 0.0, -50.0))
                UsdGeom.Imageable(env).MakeInvisible()
        table = self.stage.GetPrimAtPath("/World/table")
        if table and table.IsValid():
            if active:
                UsdGeom.Imageable(table).MakeInvisible()
            else:
                UsdGeom.Imageable(table).MakeVisible()
            self._set_collision_enabled("/World/table", not active)
        self._set_collision_enabled("/World/real_table_support", bool(active))

    def _parked(self):
        return {"red_cube": (0.2, 0.55, -1.5), "blue_cube": (0.3, 0.55, -1.5), "green_cube": (0.4, 0.55, -1.5),
                "tray": (0.0, 0.0, -2.0), "red_bin": (0.1, 0.0, -2.0), "blue_bin": (0.2, 0.0, -2.0),
                "cabinet": (0.3, 0.0, -2.0), "drawer": (0.18, 0.0, -1.945),
                "apple": (0.5, 0.55, -1.5), "hanoi_base": (0.4, 0.0, -2.0),
                "hanoi_large": (0.45, 0.55, -1.5), "hanoi_medium": (0.52, 0.55, -1.5), "hanoi_small": (0.59, 0.55, -1.5)}

    def reset_task(self, task):
        if task not in VALID_TASKS:
            raise ValueError("task must be one of " + ", ".join(VALID_TASKS))
        self._release_grasp_assist()
        self.task = task
        self._set_real_table_scene(task in REAL_TABLE_TASKS)
        self._update_odin_stand_height(-1.021 if task in REAL_TABLE_TASKS else 0.0)
        poses = self._parked()
        if task == "pick_place":
            poses.update({"red_cube": (0.48, 0.12, 0.023), "blue_cube": (0.52, -0.14, 0.023),
                          "green_cube": (0.40, -0.02, 0.023), "tray": (0.56, 0.02, 0.0)})
        elif task == "color_sort":
            poses.update({"red_cube": (0.42, 0.10, 0.023), "blue_cube": (0.44, -0.10, 0.023),
                          "red_bin": (0.60, 0.16, 0.0), "blue_bin": (0.60, -0.16, 0.0)})
        elif task == "real_table":
            poses.update({"red_cube": (0.20, 0.55, -2.0), "blue_cube": (0.42, 0.06, 0.023),
                          "green_cube": (0.44, -0.07, 0.023)})
        elif task == "real_table_apple":
            poses.update({"red_cube": (0.20, 0.55, -2.0), "blue_cube": (0.30, 0.55, -2.0),
                          "green_cube": (0.40, 0.55, -2.0), "apple": (0.44, 0.02, 0.032)})
        elif task == "real_table_hanoi":
            poses.update({"red_cube": (0.20, 0.55, -2.0), "blue_cube": (0.30, 0.55, -2.0),
                          "green_cube": (0.40, 0.55, -2.0), "hanoi_base": (0.46, 0.0, 0.0),
                          "hanoi_large": (0.46, -0.14, 0.021), "hanoi_medium": (0.46, 0.0, 0.021),
                          "hanoi_small": (0.36, -0.07, 0.011)})
        else:
            poses.update({"red_cube": (0.38, 0.22, 0.023), "blue_cube": (0.38, -0.22, 0.023),
                          "cabinet": (0.64, 0.0, 0.0), "drawer": (0.52, 0.0, 0.055)})
        # Inactive dynamic cubes parked below the table are kinematic so they remain parked
        # instead of falling forever; visible task cubes remain dynamic.
        # Teleports only stick while a rigid body is kinematic: park everything
        # kinematic first, teleport, then re-enable dynamics for visible objects.
        for cube in ("red_cube", "blue_cube", "green_cube", "apple", "hanoi_large", "hanoi_medium", "hanoi_small"):
            path = self.object_paths.get(cube)
            if path and cube in poses:
                self._set_kinematic(path, True)
        # Parent container transforms. Child wall pieces remain local offsets.
        for name, pos in poses.items():
            path = self.object_paths.get(name) or self.static_paths.get(name)
            if not path:
                continue
            prim = self.stage.GetPrimAtPath(path)
            if prim and prim.IsValid():
                xf = UsdGeom.Xformable(prim)
                # Rigid cubes are root prims; containers are Xform roots. Keep existing local child offsets.
                ops = xf.GetOrderedXformOps()
                xf.ClearXformOpOrder()
                xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in pos]))
                if name in ("red_cube", "blue_cube", "green_cube"):
                    xf.AddScaleOp().Set(Gf.Vec3d(0.045, 0.045, 0.045))
        for _ in range(2):
            self.world.step(render=True)
        for cube in ("red_cube", "blue_cube", "green_cube", "apple", "hanoi_large", "hanoi_medium", "hanoi_small"):
            path = self.object_paths.get(cube)
            if path and cube in poses and poses[cube][2] >= -0.5:
                self._set_kinematic(path, False)
        for _ in range(5):
            self.world.step(render=True)
            self._refresh_frame_cache()
        self._refresh_frame_cache(force=True)
        self.recalibrate_pose()
        return {"ok": True, "task": task, "state": self.state(), "gt_objects": self.object_poses()}

    # ---- observation ----
    def _camera_world_cv(self, prim_path):
        T_usd = world_transform(self.stage, prim_path)
        R = T_usd[:3, :3] @ np.diag([1.0, -1.0, -1.0])
        T = np.eye(4); T[:3, :3] = R; T[:3, 3] = T_usd[:3, 3]
        return T

    @staticmethod
    def _as_uint8_rgb(rgb):
        arr = np.asarray(rgb)
        if arr.dtype != np.uint8:
            arr = np.clip(arr, 0.0, 1.0) * 255.0 if arr.dtype.kind == "f" and float(np.max(arr)) <= 1.0 else np.clip(arr, 0.0, 255.0)
            arr = arr.astype(np.uint8)
        return arr

    def _post_odin(self, rgb, depth):
        y0, ch = self.odin_crop_y, self.odin_crop_h
        rgb2 = cv2.resize(rgb[y0:y0+ch, :], (640, 360), interpolation=cv2.INTER_LINEAR)
        depth2 = cv2.resize(depth[y0:y0+ch, :].astype(np.float32), (640, 360), interpolation=cv2.INTER_NEAREST)
        return rgb2, depth2

    def _lidar_points(self):
        try:
            data = self.suite.get_data_by_type("lidar").get("lidar1", {})
            pc = data.get("point_cloud")
            if pc is not None and len(pc):
                return np.asarray(pc, dtype=np.float32), "rtx_lidar"
        except Exception:
            pass
        return np.zeros((0, 3), dtype=np.float32), "unavailable"

    def _depth_to_points_world(self, depth, K, Tcw, stride=5):
        ys, xs = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
        d = depth[ys, xs]
        ok = np.isfinite(d) & (d > 0.05) & (d < 3.0)
        if not np.any(ok):
            return np.zeros((0, 3), dtype=np.float32)
        x = (xs[ok]-K[0, 2])/K[0, 0]*d[ok]
        y = (ys[ok]-K[1, 2])/K[1, 1]*d[ok]
        local = np.stack([x, y, d[ok]], axis=1)
        return (local @ Tcw[:3, :3].T + Tcw[:3, 3]).astype(np.float32)

    def _project_lidar_depth(self, points, K, Tcw, shape):
        h, w = shape
        out = np.zeros((h, w), np.float32)
        if len(points) == 0:
            return out
        local = (points - Tcw[:3, 3]) @ Tcw[:3, :3]
        z = local[:, 2]
        sel = z > 0.05
        if not np.any(sel):
            return out
        local = local[sel]; z = z[sel]
        ui = np.round(K[0, 0]*local[:, 0]/z + K[0, 2]).astype(int)
        vi = np.round(K[1, 1]*local[:, 1]/z + K[1, 2]).astype(int)
        ok = (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
        if not np.any(ok):
            return out
        flat = np.full(h*w, np.inf, np.float32)
        np.minimum.at(flat, vi[ok]*w+ui[ok], z[ok].astype(np.float32))
        out = flat.reshape(h, w)
        out[np.isinf(out)] = 0.0
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        inv = np.where(out > 0, 1.0/np.maximum(out, 1e-6), 0).astype(np.float32)
        dil = cv2.dilate(inv, kernel)
        return np.divide(1.0, dil, out=np.zeros_like(dil), where=dil > 0).astype(np.float32)

    def _simulate_odin_lidar_from_depth(self, mesh_depth, K):
        """Project dense camera depth onto an Odin1-like sparse angular scan pattern.

        64 elevation rings cover +/-45 deg; azimuth samples are spaced by 0.5 deg across
        +/-60 deg. Returns optical-axis depth and enforces the 0.20 m minimum-range blind zone.
        """
        h, w = mesh_depth.shape
        out = np.zeros((h, w), dtype=np.float32)
        fx, fy, cx, cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])
        for el in np.linspace(-45.0, 45.0, 64):
            yn = math.tan(math.radians(float(el)))
            for az in np.arange(-60.0, 60.0001, 0.5):
                xn = math.tan(math.radians(float(az)))
                u = int(round(fx * xn + cx))
                v = int(round(fy * yn + cy))
                if 0 <= u < w and 0 <= v < h:
                    z = float(mesh_depth[v, u])
                    if math.isfinite(z) and z >= 0.20 and z < 8.0:
                        out[v, u] = z
        inv = np.where(out > 0, 1.0 / np.maximum(out, 1e-6), 0.0).astype(np.float32)
        dil = cv2.dilate(inv, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2, 2)))
        return np.divide(1.0, dil, out=np.zeros_like(dil), where=dil > 0).astype(np.float32)

    def _fill_invalid_depth_from_lidar(self, depth, points, K, Tcw):
        depth = np.asarray(depth, dtype=np.float32)
        invalid = ~np.isfinite(depth) | (depth <= 0.05) | (depth > 5.0)
        if not np.any(invalid) or points is None or len(points) == 0:
            return depth
        sparse = self._project_lidar_depth(points, K, Tcw, depth.shape)
        use = invalid & (sparse > 0.05)
        if not np.any(use):
            return depth
        out = depth.copy()
        out[use] = sparse[use]
        return out

    def capture(self, camera_mode=None, depth_mode=None):
        camera_mode = camera_mode or self.camera_mode
        if camera_mode == "dual_odin":
            camera_mode = "odin_plus_wrist"
        depth_mode = depth_mode or self.depth_mode
        # Use the SensorSuite's odin writer. The wrist uses the same writer contract.
        odin_cam = getattr(self, "odin_rtx", None) or self.suite.get_sensor("camera1")
        rgb0, dep0 = self._camera_rgb_depth(odin_cam, "distance_to_image_plane")
        sdata = {}
        if rgb0 is None or dep0 is None:
            sdata = self.suite.get_data_by_type("camera").get("camera1", {})
            rgb0, dep0 = sdata.get("rgb"), sdata.get("depth")
        if rgb0 is None or dep0 is None:
            raise RuntimeError(f"odin camera frame unavailable: {sdata.get('error', 'no data')}")
        rgb0 = np.asarray(rgb0)
        if rgb0.ndim == 3 and rgb0.shape[2] == 4:
            rgb0 = rgb0[:, :, :3]
        rgb0 = self._as_uint8_rgb(rgb0)
        rgb, mesh_depth = self._post_odin(rgb0, np.asarray(dep0, dtype=np.float32))
        poses = self._pose_payload()
        Tcw = self._pose_matrix(poses, "odin_ext", self.odin_T_cv)
        points, lidar_kind = self._lidar_points()
        if lidar_kind != "rtx_lidar":
            points = self._depth_to_points_world(mesh_depth, self.K_odin, Tcw, stride=6)
            lidar_kind = "depth_fallback"
        if self.task in REAL_TABLE_TASKS:
            mesh_depth = self._fill_invalid_depth_from_lidar(mesh_depth, points, self.K_odin, Tcw)
        depth = mesh_depth if depth_mode == "mesh_depth" else self._project_lidar_depth(points, self.K_odin, Tcw, mesh_depth.shape)
        obs = {"camera": "over_shoulder", "rgb": rgb, "depth": depth.astype(np.float32), "mesh_depth": mesh_depth,
               "K": self.K_odin, "T_base_cam_cv": Tcw, "lidar_points": len(points), "lidar_kind": lidar_kind}
        if camera_mode == "odin_plus_wrist":
            wd = self.latest.get("wrist", {})
            wrgb, wdep = self._camera_rgb_depth(wd.get("camera"), "distance_to_image_plane") if wd else (None, None)
            if (wrgb is None or wdep is None) and wd:
                wrgb = wd.get("rgbw").latest.get("rgb") if wd.get("rgbw") else None
                wdep = wd.get("depw").latest.get("depth") if wd.get("depw") else None
            if wrgb is not None and wdep is not None:
                wrgb = np.asarray(wrgb)
                if wrgb.shape[2] == 4:
                    wrgb = wrgb[:, :, :3]
                wrgb = self._as_uint8_rgb(wrgb)
                wrist_mesh = np.asarray(wdep, dtype=np.float32)
                wrist_T = self._pose_matrix(poses, "odin_wrist", self._wrist_fk_pose())
                if self.task in REAL_TABLE_TASKS:
                    wrist_mesh = self._fill_invalid_depth_from_lidar(wrist_mesh, points, self.K_wrist, wrist_T)
                if depth_mode == "lidar_depth":
                    wrist_depth = self._simulate_odin_lidar_from_depth(wrist_mesh, self.K_wrist)
                    self.wrist_lidar_kind = "odin_angular_scan_0.20m"
                else:
                    wrist_depth = wrist_mesh
                    self.wrist_lidar_kind = "mesh_depth"
                obs["wrist"] = {"rgb": wrgb[:, :, :3].copy(), "depth": wrist_depth.astype(np.float32),
                                "mesh_depth": wrist_mesh, "K": self.K_wrist, "T_base_cam_cv": wrist_T,
                                "lidar_kind": self.wrist_lidar_kind}
        return obs

    def observe(self, camera_mode=None, depth_mode=None):
        obs = self.capture(camera_mode, depth_mode)
        def pack(o):
            depth = np.ascontiguousarray(o["depth"], dtype=np.float32)
            return {"jpeg_b64": base64.b64encode(cv2.imencode(".jpg", cv2.cvtColor(o["rgb"], cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 88])[1].tobytes()).decode(),
                    "depth_zlib_b64": base64.b64encode(zlib.compress(depth.tobytes(), 1)).decode(),
                    "depth_dtype": "float32", "K": np.asarray(o["K"]).round(8).tolist(),
                    "T_base_cam_cv": np.asarray(o["T_base_cam_cv"]).round(8).tolist(),
                    "h": int(o["depth"].shape[0]), "w": int(o["depth"].shape[1])}
        out = pack(obs)
        if "wrist" in obs:
            out["wrist"] = pack(obs["wrist"])
        state = self.state()
        out.update({"state": state, "gt_objects": self.object_poses(),
                    "lidar_points": obs["lidar_points"], "lidar_kind": obs["lidar_kind"],
                    "pose_source": self.pose_source, "odin_poses": state.get("odin_poses", {}),
                    "wrist_lidar_kind": (obs.get("wrist") or {}).get("lidar_kind")})
        return out

    def _encode_frame_from_obs(self, obs, cam):
        if cam == "wrist_rgb":
            if "wrist" not in obs:
                rgb = np.full((360, 640, 3), (24, 28, 34), np.uint8)
            else:
                rgb = obs["wrist"]["rgb"]
        elif cam == "odin_depth":
            d = obs["depth"]
            valid = np.isfinite(d) & (d > 0)
            rgb = np.full((*d.shape, 3), (24, 28, 34), np.uint8)
            if np.any(valid):
                norm = np.clip((d - 0.25) / (1.6 - 0.25), 0.0, 1.0)
                gray = (norm * 255.0).astype(np.uint8)
                colored = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
                rgb[valid] = cv2.cvtColor(colored, cv2.COLOR_BGR2RGB)[valid]
        else:
            rgb = obs["rgb"]
        return cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 82])[1].tobytes()

    def _refresh_frame_cache(self, force=False):
        if not force and time.monotonic() - self._last_cache_t < 0.075:
            return
        try:
            obs = self.capture()
            frames = {"odin_rgb": self._encode_frame_from_obs(obs, "odin_rgb"),
                      "odin_depth": self._encode_frame_from_obs(obs, "odin_depth"),
                      "wrist_rgb": self._encode_frame_from_obs(obs, "wrist_rgb")}
            with self._frame_lock:
                self._latest_jpegs.update(frames)
                self._frame_seq += 1
                self._last_cache_t = time.monotonic()
        except Exception as exc:
            if force:
                print(f"[arm_sim] frame cache refresh warning: {exc}", flush=True)

    def frame_jpeg(self, cam):
        return self._encode_frame_from_obs(self.capture(), cam)

    # ---- main-loop command pump ----
    def process_commands(self):
        while True:
            try:
                fn, args, kwargs, reply = self.cmdq.get_nowait()
            except queue.Empty:
                return
            try:
                result = fn(*args, **kwargs)
                reply.put((True, result))
            except Exception as exc:
                reply.put((False, f"{type(exc).__name__}: {exc}"))

    def submit(self, fn, *args, timeout=120.0, **kwargs):
        reply = queue.Queue(maxsize=1)
        self.cmdq.put((fn, args, kwargs, reply))
        ok, value = reply.get(timeout=timeout)
        if not ok:
            raise RuntimeError(value)
        return value


sim: ArmSim | None = None
api = FastAPI(title="Fast-RUA Isaac Franka Arm")


def call(fn, *args, timeout=120.0, **kwargs):
    if sim is None:
        raise RuntimeError("simulator not initialized")
    return sim.submit(fn, *args, timeout=timeout, **kwargs)


def api_error(exc):
    return JSONResponse({"error": str(exc)}, status_code=500)


@api.get("/health")
async def health():
    return {"ok": sim is not None, "pid": os.getpid(), "task": sim.task if sim else None,
            "step": sim.step_count if sim else 0}


@api.get("/state")
def state():
    try:
        return call(sim.state)
    except Exception as exc:
        return api_error(exc)


@api.get("/observe")
def observe(camera_mode: str | None = None, depth_mode: str | None = None):
    try:
        return call(sim.observe, camera_mode, depth_mode)
    except Exception as exc:
        return api_error(exc)


def _read_gui_camera_state():
    try:
        import omni.kit.viewport.utility as viewport_utility
        from omni.kit.viewport.utility.camera_state import ViewportCameraState
        viewport = viewport_utility.get_active_viewport()
        if viewport is None:
            return {"ok": False, "error": "no active viewport"}
        camera_state = ViewportCameraState(viewport=viewport)
        pos = camera_state.get_position_world()
        tgt = camera_state.get_target_world()
        focal = None
        try:
            focal = float(camera_state.usd_camera.GetFocalLengthAttr().Get())
        except Exception:
            pass
        return {"ok": True,
                "position": [float(pos[0]), float(pos[1]), float(pos[2])] if pos is not None else None,
                "target": [float(tgt[0]), float(tgt[1]), float(tgt[2])] if tgt is not None else None,
                "focal_length": focal}
    except Exception as exc:
        return {"ok": False, "error": str(exc)[:200]}


@api.get("/gui_camera")
def gui_camera():
    if sim is None:
        return JSONResponse({"error": "simulator starting"}, status_code=503)
    try:
        return call(_read_gui_camera_state)
    except Exception as exc:
        return api_error(exc)


@api.get("/frame.jpg")
async def frame(cam: str = "odin_rgb"):
    if cam not in ("odin_rgb", "odin_depth", "wrist_rgb"):
        return JSONResponse({"error": "invalid cam"}, status_code=400)
    if sim is None:
        return JSONResponse({"error": "simulator starting"}, status_code=503)
    try:
        with sim._frame_lock:
            data = sim._latest_jpegs.get(cam, b"")
        if not data:
            data = call(sim.frame_jpeg, cam)
            with sim._frame_lock:
                if not sim._latest_jpegs.get(cam):
                    sim._latest_jpegs[cam] = data
                    sim._frame_seq += 1
                    sim._last_cache_t = time.monotonic()
        return Response(content=data, media_type="image/jpeg", headers={"Cache-Control": "no-store"})
    except Exception as exc:
        return api_error(exc)


@api.get("/stream.mjpeg")
async def stream_mjpeg(cam: str = "odin_rgb"):
    if cam not in ("odin_rgb", "odin_depth", "wrist_rgb"):
        return JSONResponse({"error": "invalid cam"}, status_code=400)
    if sim is None:
        return JSONResponse({"error": "simulator starting"}, status_code=503)

    async def gen():
        last_seq = -1
        while True:
            if sim is None:
                await asyncio.sleep(0.2)
                continue
            with sim._frame_lock:
                seq = sim._frame_seq
                data = sim._latest_jpegs.get(cam, b"")
            if data and seq != last_seq:
                last_seq = seq
                yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                       + str(len(data)).encode() + b"\r\n\r\n" + data + b"\r\n")
            await asyncio.sleep(0.04)

    return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame",
                             headers={"Cache-Control": "no-store"})


@api.post("/config")
def config(body: dict = Body(...)):
    try:
        def work():
            cam_mode = body.get("camera_mode")
            if cam_mode == "dual_odin":
                cam_mode = "odin_plus_wrist"
            if cam_mode in ("single_odin", "odin_plus_wrist"):
                sim.camera_mode = cam_mode
            if body.get("depth_mode") in ("mesh_depth", "lidar_depth"):
                sim.depth_mode = body["depth_mode"]
            if body.get("pose_source") in ("odin_pose", "arm_fk"):
                sim.pose_source = body["pose_source"]
            indirect = None
            if body.get("indirect_diffuse") is not None and not args.headless:
                import carb
                indirect = bool(body.get("indirect_diffuse"))
                carb.settings.get_settings().set("/rtx/indirectDiffuse/enabled", indirect)
            sim._refresh_frame_cache(force=True)
            out = {"ok": True, "camera_mode": sim.camera_mode, "depth_mode": sim.depth_mode,
                   "pose_source": sim.pose_source}
            if indirect is not None:
                out["indirect_diffuse"] = indirect
            return out
        return call(work)
    except Exception as exc:
        return api_error(exc)


@api.post("/goto")
def goto_ep(body: dict = Body(...)):
    try:
        return call(sim.goto, body, timeout=180)
    except Exception as exc:
        return api_error(exc)


@api.post("/arc")
def arc_ep(body: dict = Body(...)):
    try:
        return call(sim.arc, body, timeout=180)
    except Exception as exc:
        return api_error(exc)


@api.post("/gripper")
def gripper_ep(body: dict = Body(...)):
    try:
        value = body.get("value", body.get("opening", body.get("grip", "close")))
        return call(sim.gripper, value)
    except Exception as exc:
        return api_error(exc)


@api.post("/home")
def home_ep():
    try:
        return call(sim.home, timeout=180)
    except Exception as exc:
        return api_error(exc)


@api.post("/wait")
def wait_ep(body: dict = Body(...)):
    try:
        return call(sim.wait, body)
    except Exception as exc:
        return api_error(exc)


@api.post("/reset")
def reset_ep(body: dict = Body(...)):
    try:
        return call(sim.reset_task, body.get("task", "pick_place"), timeout=90)
    except Exception as exc:
        return api_error(exc)


@api.post("/gui_camera")
def gui_camera_ep(body: dict = Body(...)):
    try:
        return call(lambda: sim._set_gui_overview_camera(body.get("position"), body.get("target"), body.get("focal_length")))
    except Exception as exc:
        return api_error(exc)


@api.post("/recalibrate_pose")
def recalibrate_pose_ep():
    try:
        return call(sim.recalibrate_pose)
    except Exception as exc:
        return api_error(exc)


def run_api():
    uvicorn.run(api, host="127.0.0.1", port=args.port, log_level="warning")


def main():
    global sim
    thread = threading.Thread(target=run_api, daemon=True, name="arm-api")
    thread.start()
    sim = ArmSim(args.config, args.port)
    while simulation_app.is_running():
        sim.process_commands()
        sim.step_count += 1
        sim.world.step(render=True)
        sim._update_grasp_assist()
        if getattr(sim, "_gui_camera_pending", False):
            sim._set_gui_overview_camera()
        sim._refresh_frame_cache()
    simulation_app.close()


if __name__ == "__main__":
    main()
