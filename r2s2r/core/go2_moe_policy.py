"""Go2 MoE-CTS + velocity PI adapter for the navigation simulator."""
from typing import Optional
import numpy as np

try:
    from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
    from isaacsim.core.utils.prims import define_prim
except ImportError:  # Isaac Sim 6.2: legacy core.prims/utils removed
    from r2s2r.core.isaac_compat import SingleArticulation, SingleXFormPrim, define_prim

from omni.physx import get_physx_scene_query_interface
from pxr import PhysxSchema, Usd, UsdPhysics
from r2s2r.core.go2_moe_runtime import (
    Go2MoeRuntime, JOINT_ORDER, DEFAULT_POS, TORQUE_LIMIT, POLICY_DT, PHYSICS_DT, ASSETS,
)

class Go2MoeCTSPolicy:
    def __init__(self, prim_path: str, name="go2", position: Optional[np.ndarray]=None,
                 orientation: Optional[np.ndarray]=None, usd_path=None, pi_enabled=True):
        if usd_path is None:
            usd_path = str(ASSETS/"usd/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd")
        prim = define_prim(prim_path, "Xform")
        prim.GetReferences().AddReference(usd_path)
        SingleXFormPrim(prim_path, position=position, orientation=orientation)
        root_path = None
        for child in Usd.PrimRange(prim):
            if child.HasAPI(UsdPhysics.ArticulationRootAPI):
                root_path = child.GetPath().pathString
                art = PhysxSchema.PhysxArticulationAPI.Apply(child)
                art.CreateSolverPositionIterationCountAttr(8)
                art.CreateSolverVelocityIterationCountAttr(4)
            if child.HasAPI(UsdPhysics.RigidBodyAPI):
                body = PhysxSchema.PhysxRigidBodyAPI.Apply(child)
                body.CreateLinearDampingAttr(0.)
                body.CreateAngularDampingAttr(0.)
                body.CreateMaxLinearVelocityAttr(1000.)
                body.CreateMaxAngularVelocityAttr(1000.)
                body.CreateMaxDepenetrationVelocityAttr(1.)
        if root_path is None:
            raise RuntimeError(f"No articulation root in {usd_path}")
        self.robot = SingleArticulation(prim_path=root_path, name=name)
        self.runtime = Go2MoeRuntime(pi_enabled=pi_enabled)
        self._robot_prefix = prim_path.rstrip("/")+"/"
        self._scene_query = get_physx_scene_query_interface()
        self.default_pos = None
        self._step = 0

    def initialize(self, physics_sim_view=None):
        self.robot.initialize(physics_sim_view=physics_sim_view)
        names = list(self.robot.dof_names)
        self._perm = np.array([names.index(j) for j in JOINT_ORDER])
        if len(names) != 12:
            raise ValueError(f"Expected 12 Go2 joints, found {names}")
        self.robot.get_articulation_controller().switch_control_mode("effort")
        view = self.robot._articulation_view
        # Disable implicit drives; calculate the verified 20/0.5 PD every physics step.
        view.set_gains(np.zeros((1,12),np.float32), np.zeros((1,12),np.float32))
        limits = np.zeros(12,np.float32)
        limits[self._perm] = TORQUE_LIMIT
        view.set_max_efforts(limits.reshape(1,-1))
        materials = view._physics_view.get_material_properties()
        materials[:] = (1.,1.,0.)
        view._physics_view.set_material_properties(materials, np.arange(view._physics_view.count,dtype=np.int32))
        # ---- 诊断：摩擦材质回读与物理设备 ----
        try:
            rb = view._physics_view.get_material_properties()
            print(f"[go2-dbg] material(readback) first={np.asarray(rb)[0].tolist() if np.asarray(rb).ndim>1 else np.asarray(rb).tolist()} count={view._physics_view.count}", flush=True)
        except Exception as _e:  # noqa: BLE001
            print(f"[go2-dbg] material readback failed: {_e}", flush=True)
        try:
            print(f"[go2-dbg] physics device: {getattr(view._physics_view, 'device', 'n/a')}", flush=True)
        except Exception as _e:  # noqa: BLE001
            print(f"[go2-dbg] device query failed: {_e}", flush=True)
        # ---- 诊断：隐式 PD 增益/力矩上限回读（若未清零会导致平地偶发绊倒）----
        try:
            g = view.get_gains()
            print(f"[go2-dbg] gains(readback) kp[0]={float(g[0][0][0]):.3f} kd[0]={float(g[1][0][0]):.3f}", flush=True)
        except Exception as _e:  # noqa: BLE001
            print(f"[go2-dbg] gains readback failed: {_e}", flush=True)
        try:
            me = view.get_max_efforts()
            print(f"[go2-dbg] max_efforts(readback) first={float(me[0][0]):.2f}", flush=True)
        except Exception as _e:  # noqa: BLE001
            print(f"[go2-dbg] max_efforts readback failed: {_e}", flush=True)
        self._dbg_last_log = 0.0
        self._dbg_last_trip = 0.0
        self.default_pos = np.zeros(12,np.float32)
        self.default_pos[self._perm] = DEFAULT_POS
        position,orientation = self.robot.get_world_pose()
        position = np.asarray(position).copy()
        distance = self._ground_distance(position)
        if distance is not None:
            position[2] = position[2]-distance+.4
        self.robot.set_world_pose(position,orientation)
        self.robot.set_linear_velocity(np.zeros(3))
        self.robot.set_angular_velocity(np.zeros(3))
        self.robot.set_joint_positions(self.default_pos)
        self.robot.set_joint_velocities(np.zeros(12))
        self.runtime.reset()
        self._step = 0
        print(f"  Go2 MoE-CTS: 45 observations, internal history=10, PI={self.runtime.pi_enabled}; dof={names}; z={position[2]:.3f}")

    def forward(self, dt, command):
        if not np.isfinite(dt) or abs(dt-PHYSICS_DT)>1e-6:
            raise ValueError(f"Go2 MoE-CTS requires physics_dt={PHYSICS_DT}, got {dt}")
        q = self.robot.get_joint_positions()[self._perm]
        dq = self.robot.get_joint_velocities()[self._perm]
        decimation = round(POLICY_DT/dt)
        if self._step and self._step % decimation == 0:
            _,orientation = self.robot.get_world_pose()
            self.runtime.infer(q,dq,orientation,self.robot.get_linear_velocity(),
                               self.robot.get_angular_velocity(),command,self._step*dt)
            # ---- 诊断：姿态/速度 1Hz 日志 + 摔跤事件 ----
            import math as _m
            _w,_x,_y,_z = (float(v) for v in orientation)
            _roll = _m.atan2(2*(_w*_x+_y*_z), 1-2*(_x*_x+_y*_y))
            _pitch = _m.asin(max(-1.0, min(1.0, 2*(_w*_y-_z*_x))))
            _vel = np.asarray(self.robot.get_linear_velocity(), dtype=float)
            _now = self._step*dt
            if _now - self._dbg_last_log >= 1.0:
                self._dbg_last_log = _now
                _dqmax = float(np.max(np.abs(dq)))
                print(f"[go2-dbg] t={_now:.1f} z={self.robot.get_world_pose()[0][2]:.3f} "
                      f"roll={_m.degrees(_roll):+.0f} pitch={_m.degrees(_pitch):+.0f} "
                      f"vel_world=({_vel[0]:+.2f},{_vel[1]:+.2f},{_vel[2]:+.2f}) "
                      f"cmd=({command[0]:+.2f},{command[1]:+.2f},{command[2]:+.2f}) dqmax={_dqmax:.1f}",
                      flush=True)
            if not hasattr(self, '_dbg_stuck'):
                self._dbg_stuck = 0
            if abs(command[0]) > 0.3 and float(np.linalg.norm(_vel[:2])) < 0.08:
                self._dbg_stuck += 1
                if self._dbg_stuck == 50:
                    _p = self.robot.get_world_pose()[0]
                    print(f"[go2-dbg] STUCK t={_now:.1f} xy=({_p[0]:.2f},{_p[1]:.2f}) z={_p[2]:.3f} "
                          f"cmd=({command[0]:+.2f},{command[2]:+.2f}) vel=({_vel[0]:+.2f},{_vel[1]:+.2f})",
                          flush=True)
            else:
                self._dbg_stuck = 0
            if (abs(_roll) > 0.5 or abs(_pitch) > 0.5 or _vel[2] < -0.8) and _now - self._dbg_last_trip >= 0.4:
                self._dbg_last_trip = _now
                _p = self.robot.get_world_pose()[0]
                print(f"[go2-dbg] TRIP t={_now:.1f} xy=({_p[0]:.2f},{_p[1]:.2f}) z={_p[2]:.3f} "
                      f"roll={_m.degrees(_roll):+.0f} pitch={_m.degrees(_pitch):+.0f} vz={_vel[2]:+.2f}", flush=True)
        efforts = np.empty(12,np.float32)
        efforts[self._perm] = self.runtime.effort(q,dq)
        self.robot.set_joint_efforts(efforts)
        self._step += 1

    def _ground_distance(self, position):
        origin = tuple(float(v) for v in position)
        hit = self._scene_query.raycast_closest(origin,(0.,0.,-1.),20.,bothSides=True)
        if not hit["hit"]:
            return None
        if not hit["rigidBody"].startswith(self._robot_prefix):
            return hit["distance"]
        nearest = []
        def keep_external(h):
            if not h.rigid_body.startswith(self._robot_prefix):
                nearest.append(h.distance)
            return True
        self._scene_query.raycast_all(origin,(0.,0.,-1.),20.,keep_external,bothSides=True)
        return min(nearest) if nearest else None
