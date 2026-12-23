"""Isaac Sim 6.2 experimental-API compatibility layer.

The project's primary target is Isaac Sim 5.1 (``isaacsim.core.api`` World,
``isaacsim.core.prims`` SingleArticulation/SingleXFormPrim, ``isaacsim.sensors.camera``,
``isaacsim.sensors.rtx`` LidarRtx, ``isaacsim.sensors.physics`` IMUSensor). Isaac Sim 6.2
removed those modules; this layer re-implements the exact surface the simulator uses on
top of ``isaacsim.core.experimental.*`` / ``isaacsim.sensors.experimental.*`` so the rest
of the code base keeps a single code path.

Only import the 6.2-only symbols lazily: this module itself is imported as a fallback.

Key mappings:
  World            -> SimulationManager.setup_simulation/initialize_physics/step + app.update
  SingleArticulation -> isaacsim.core.experimental.prims.Articulation
  LidarRtx         -> plain runtime render product on the OmniLidar prim (legacy
                      IsaacCreateRTXLidarScanBuffer annotator is still registered in 6.2)
  Camera           -> authored UsdGeom.Camera prim + Replicator render product
  IMUSensor        -> isaacsim.sensors.experimental.physics IMU authoring + IMUSensor runtime
"""

from __future__ import annotations

import os

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

_NO_PHYS = os.environ.get("SIM_COMPAT_NO_PHYS") == "1"
_NO_STEP = os.environ.get("SIM_COMPAT_NO_STEP") == "1"


# ---------------------------------------------------------------- utilities

def get_stage():
    import omni.usd

    return omni.usd.get_context().get_stage()


def define_prim(prim_path: str, type_name: str = "Xform"):
    stage = get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        prim = stage.DefinePrim(prim_path, type_name)
    return prim


def _gf_quatf_wxyz(quat) -> Gf.Quatf:
    w, x, y, z = (float(v) for v in quat)
    return Gf.Quatf(w, x, y, z)


def set_prim_pose(prim_path: str, position=None, orientation=None) -> None:
    """Apply translate + orient (wxyz) ops on an existing/new prim."""
    stage = get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        prim = stage.DefinePrim(prim_path, "Xform")
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    if position is not None:
        xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in position]))
    if orientation is not None:
        xf.AddOrientOp().Set(_gf_quatf_wxyz(orientation))


def add_reference_to_stage(usd_path: str, prim_path: str, prim_type: str = "Xform"):
    stage = get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        prim = stage.DefinePrim(prim_path, prim_type)
    prim.GetReferences().AddReference(usd_path)
    return prim


def reset_and_set_xform_ops(prim, translation, orientation) -> None:
    """Legacy isaacsim.core.utils.xforms.reset_and_set_xform_ops equivalent."""
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in translation]))
    q = orientation
    xf.AddOrientOp().Set(Gf.Quatf(float(q.GetReal()), *[float(v) for v in q.GetImaginary()]))


def wait_stage_loaded(app, max_updates: int = 12000) -> None:
    import omni.usd

    for i in range(max_updates):
        loading, _, errors = omni.usd.get_context().get_stage_loading_status()
        if i % 30 == 0:
            print(f"[compat] stage loading={loading} errors={errors}", flush=True)
        if loading == 0:
            if errors:
                print(f"[compat] stage loaded with {errors} non-fatal load errors", flush=True)
            return
        app.update()
    print(f"[compat] stage load wait timeout: loading={loading} errors={errors}", flush=True)


# ---------------------------------------------------------------- scene helpers

def create_default_ground_plane(z_position: float = 0.0) -> None:
    """Legacy World.scene.add_default_ground_plane equivalent.

    A large static box with a physics material (friction 0.8) at the requested height.
    """
    stage = get_stage()
    path = "/World/GroundPlane"
    cube = UsdGeom.Cube.Define(stage, path)
    cube.GetSizeAttr().Set(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(0.55, 0.55, 0.55)])
    xf = UsdGeom.Xformable(cube)
    xf.ClearXformOpOrder()
    # thin slab, top surface exactly at z_position
    xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(z_position) - 0.05))
    xf.AddScaleOp().Set(Gf.Vec3d(10000.0, 10000.0, 0.1))

    prim = stage.GetPrimAtPath(path)
    UsdPhysics.CollisionAPI.Apply(prim)

    mat_path = "/World/GroundPlane_PhysicsMat"
    mat = UsdShade.Material.Define(stage, mat_path)
    pmat = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pmat.CreateStaticFrictionAttr(0.8)
    pmat.CreateDynamicFrictionAttr(0.8)
    pmat.CreateRestitutionAttr(0.0)
    binder = UsdShade.MaterialBindingAPI.Apply(prim)
    binder.Bind(mat, materialPurpose="physics")


# ---------------------------------------------------------------- World

class _PhysicsContextCompat:
    def __init__(self, world):
        self._world = world

    def enable_gpu_dynamics(self, flag: bool = True):
        self._world._gpu_dynamics = bool(flag)
        if self._world._initialized:
            from isaacsim.core.simulation_manager import SimulationManager

            SimulationManager.enable_gpu_dynamics(flag=bool(flag))


class _SceneCompat:
    def add_default_ground_plane(self, z_position: float = 0.0):
        create_default_ground_plane(z_position=z_position)


class World:
    """Minimal drop-in for isaacsim.core.api.World (5.1) backed by SimulationManager (6.2).

    Physics stepping is driven manually: each ``step(render=True)`` advances
    ``rendering_dt / physics_dt`` physics ticks (invoking registered physics callbacks after
    every tick) and then renders one app frame, exactly like the 5.1 main loop expects.
    """

    def __init__(self, stage_units_in_meters: float = 1.0, physics_dt: float = 1.0 / 60.0,
                 rendering_dt: float = 1.0 / 60.0, device: str | None = None,
                 sim_params: dict | None = None, manual_step: bool = True, **kwargs):
        self._physics_dt = float(physics_dt)
        self._rendering_dt = float(rendering_dt)
        self._device = device
        self._sim_params = sim_params or {}
        self._callbacks: dict = {}
        self._callback_order: list = []
        self._playing = False
        self._initialized = False
        self._gpu_dynamics: bool | None = None
        self._manual_step = bool(manual_step)
        self._time = 0.0
        self.scene = _SceneCompat()

    # --- stage ---
    @property
    def stage(self):
        return get_stage()

    # --- lifecycle ---
    def reset(self):
        import omni.kit.app
        from isaacsim.core.simulation_manager import SimulationManager

        app = omni.kit.app.get_app()
        wait_stage_loaded(app, max_updates=12000 if self._manual_step else 5)
        if _NO_PHYS:
            self._initialized = True
            print("[compat] PHYSICS DISABLED by SIM_COMPAT_NO_PHYS", flush=True)
            return
        if self._gpu_dynamics is not None:
            SimulationManager.enable_gpu_dynamics(flag=self._gpu_dynamics)
        SimulationManager.setup_simulation(dt=self._physics_dt, device=self._device)
        if self._manual_step:
            SimulationManager.initialize_physics()
        self._initialized = True
        print(
            f"[compat] physics initialized (dt={self._physics_dt}, "
            f"render_dt={self._rendering_dt}, device={self._device or 'default'})",
            flush=True,
        )

    def close(self):
        self._playing = False

    def get_physics_context(self):
        return _PhysicsContextCompat(self)

    # --- play state ---
    def play(self):
        import omni.timeline

        omni.timeline.get_timeline_interface().play()
        self._playing = True

    def pause(self):
        import omni.timeline

        omni.timeline.get_timeline_interface().pause()
        self._playing = False

    def is_playing(self) -> bool:
        return self._playing

    def is_stopped(self) -> bool:
        return not self._initialized

    # --- time ---
    @property
    def current_time(self) -> float:
        # Accumulated from the fixed number of physics ticks stepped per frame; avoids
        # querying SimulationManager on the render path (6.2 tears the app down here).
        return self._time

    # --- callbacks ---
    def add_physics_callback(self, name: str, callback):
        if name not in self._callbacks:
            self._callback_order.append(name)
        self._callbacks[name] = callback

    def remove_physics_callback(self, name: str):
        if self._callbacks.pop(name, None) is not None:
            self._callback_order.remove(name)

    # --- stepping ---
    def step(self, render: bool = True):
        import omni.kit.app

        app = omni.kit.app.get_app()
        if self._initialized and self._playing:
            if _NO_PHYS or _NO_STEP or not self._manual_step:
                self._time += self._rendering_dt
            else:
                from isaacsim.core.simulation_manager import SimulationManager

                n = max(1, int(round(self._rendering_dt / self._physics_dt)))
                cbs = [self._callbacks[name] for name in self._callback_order]
                dt = self._physics_dt

                def _after_step(_step, _steps):
                    for cb in cbs:
                        cb(dt)

                SimulationManager.step(steps=n, callback=_after_step)
                self._time += n * dt
        app.update()
        if not app.is_running():
            print("[compat] app requested shutdown", flush=True)
            self._playing = False


# ---------------------------------------------------------------- articulation

class _PhysicsViewCompat:
    """No-op shim for the legacy USDRT ``_physics_view`` material-property override."""

    def __init__(self):
        self.count = 1

    def get_material_properties(self):
        return np.zeros(3, dtype=np.float32)

    def set_material_properties(self, *_args, **_kwargs):
        print("[compat] rigid-body material override skipped on Isaac 6.2", flush=True)


class _ArticulationControllerCompat:
    def __init__(self, art):
        self._art = art

    def switch_control_mode(self, mode: str):
        self._art.switch_dof_control_mode(str(mode))


class _ArticulationViewCompat:
    """Mimics the ``_articulation_view`` surface used by go2_moe_policy."""

    def __init__(self, owner: "SingleArticulation"):
        self._owner = owner
        self._physics_view = _PhysicsViewCompat()

    def set_gains(self, stiffnesses, dampings):
        self._owner._art.set_dof_gains(
            np.asarray(stiffnesses, dtype=np.float32), np.asarray(dampings, dtype=np.float32)
        )

    def set_max_efforts(self, max_efforts):
        self._owner._art.set_dof_max_efforts(np.asarray(max_efforts, dtype=np.float32))

    def set_joint_positions(self, positions):
        self._owner._art.set_dof_positions(np.asarray(positions, dtype=np.float32))

    def set_joint_velocities(self, velocities):
        self._owner._art.set_dof_velocities(np.asarray(velocities, dtype=np.float32))


class SingleArticulation:
    """Legacy SingleArticulation surface used by the Go2 MoE policy and reset paths."""

    def __init__(self, prim_path: str | None = None, name: str | None = None, **_ignored):
        self.prim_path = prim_path
        self.name = name
        self._art = None
        self._view = _ArticulationViewCompat(self)

    def initialize(self, physics_sim_view=None):
        from isaacsim.core.experimental.prims import Articulation

        self._art = Articulation(self.prim_path)
        return None

    @property
    def _articulation_view(self):
        return self._view

    @property
    def dof_names(self):
        return list(self._art.dof_names)

    def get_articulation_controller(self):
        return _ArticulationControllerCompat(self._art)

    # --- root pose / velocity ---
    def get_world_pose(self):
        positions, orientations = self._art.get_world_poses()
        return positions.numpy()[0].astype(np.float64), orientations.numpy()[0].astype(np.float64)

    def set_world_pose(self, position=None, orientation=None):
        self._art.set_world_poses(
            positions=None if position is None else np.asarray([position], dtype=np.float32),
            orientations=None if orientation is None else np.asarray([orientation], dtype=np.float32),
        )

    def set_linear_velocity(self, velocity):
        self._art.set_velocities(linear_velocities=np.asarray([velocity], dtype=np.float32))

    def set_angular_velocity(self, velocity):
        self._art.set_velocities(angular_velocities=np.asarray([velocity], dtype=np.float32))

    def get_linear_velocity(self):
        linear, _ = self._art.get_velocities()
        return linear.numpy()[0]

    def get_angular_velocity(self):
        _, angular = self._art.get_velocities()
        return angular.numpy()[0]

    # --- joint state / command ---
    def get_joint_positions(self):
        return self._art.get_dof_positions().numpy()[0]

    def get_joint_velocities(self):
        return self._art.get_dof_velocities().numpy()[0]

    def set_joint_positions(self, positions):
        self._art.set_dof_positions(np.asarray(positions, dtype=np.float32))

    def set_joint_velocities(self, velocities):
        self._art.set_dof_velocities(np.asarray(velocities, dtype=np.float32))

    def set_joint_efforts(self, efforts):
        self._art.set_dof_efforts(np.asarray(efforts, dtype=np.float32))


class SingleXFormPrim:
    """Placement-only subset used by go2_moe_policy."""

    def __init__(self, prim_path: str, position=None, orientation=None, **_ignored):
        self.prim_path = prim_path
        if position is not None or orientation is not None:
            set_prim_pose(prim_path, position, orientation)


# ---------------------------------------------------------------- sensors

class Camera:
    """Authored USD camera (pinhole). Replicator render products keep using the prim path."""

    def __init__(self, prim_path: str, name: str | None = None, resolution=(1280, 720),
                 translation=None, orientation=None, frequency=None, **_ignored):
        self.prim_path = prim_path
        self.name = name
        self._resolution = (int(resolution[0]), int(resolution[1]))
        stage = get_stage()
        if not stage.GetPrimAtPath(prim_path).IsValid():
            UsdGeom.Camera.Define(stage, prim_path)
        if translation is not None or orientation is not None:
            xf = UsdGeom.Xformable(stage.GetPrimAtPath(prim_path))
            xf.ClearXformOpOrder()
            if translation is not None:
                xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in translation]))
            if orientation is not None:
                xf.AddOrientOp().Set(_gf_quatf_wxyz(orientation))

    @property
    def prim(self):
        return get_stage().GetPrimAtPath(self.prim_path)

    def get_resolution(self):
        return self._resolution

    def get_clipping_range(self):
        return tuple(UsdGeom.Camera(self.prim).GetClippingRangeAttr().Get())

    def set_clipping_range(self, near: float, far: float):
        UsdGeom.Camera(self.prim).GetClippingRangeAttr().Set(Gf.Vec2f(float(near), float(far)))

    def set_ftheta_properties(self, **_kwargs):
        raise NotImplementedError(
            "fishpoly ftheta camera is not ported to Isaac Sim 6.2 yet; "
            "keep calibration model=pinhole on 6.2"
        )


class LidarRtx:
    """Legacy LidarRtx surface: own 128x128 render product on the OmniLidar prim.

    The 6.2 image still registers the IsaacCreateRTXLidarScanBuffer /
    IsaacReadSimulationTime annotators, so the existing writer/decode path is reused.
    """

    def __init__(self, prim_path: str | None = None, name: str | None = None,
                 translation=None, orientation=None, config_file_name=None, **_ignored):
        self.prim_path = prim_path
        self.name = name
        self._render_product = None
        self._render_product_path = None
        if translation is not None or orientation is not None:
            set_prim_pose(prim_path, translation, orientation)

    def initialize(self, physics_sim_view=None):
        import omni.replicator.core as rep

        # Author the 6.2 sensor schema on the existing prim (wrap, no attribute overrides).
        try:
            from isaacsim.sensors.experimental.rtx import Lidar

            Lidar(self.prim_path)
        except Exception as exc:  # noqa: BLE001 - schema authoring is best-effort
            print(f"[compat] Lidar schema wrap skipped: {exc}", flush=True)
        if self._render_product is None:
            self._render_product = rep.create.render_product(self.prim_path, resolution=(128, 128))
            self._render_product_path = self._render_product.path

    def get_render_product_path(self):
        return self._render_product_path


class IMUSensor:
    """Legacy IMUSensor surface used by SensorSuite._get_imu_data."""

    def __init__(self, prim_path: str | None = None, name: str | None = None, frequency=None,
                 translation=None, orientation=None, **_ignored):
        self.prim_path = prim_path
        self.name = name
        self._sensor = None
        self._translation = None if translation is None else np.asarray(translation, dtype=np.float64)
        self._orientation = None if orientation is None else np.asarray(orientation, dtype=np.float64)

    def initialize(self, physics_sim_view=None):
        from isaacsim.sensors.experimental.physics import IMU, IMUSensor as _IMUSensor

        stage = get_stage()
        if not stage.GetPrimAtPath(self.prim_path).IsValid():
            IMU.create(
                self.prim_path,
                translations=[self._translation if self._translation is not None else [0.0, 0.0, 0.0]],
                orientations=[self._orientation if self._orientation is not None else [1.0, 0.0, 0.0, 0.0]],
            )
        self._sensor = _IMUSensor(self.prim_path)

    def get_current_frame(self) -> dict:
        data = self._sensor.get_data()
        return {
            "lin_acc": np.asarray(data["linear_acceleration"], dtype=np.float32).flatten(),
            "ang_vel": np.asarray(data["angular_velocity"], dtype=np.float32).flatten(),
            "orientation": np.asarray(data["orientation"], dtype=np.float32).flatten(),
            "time": data.get("time"),
        }
