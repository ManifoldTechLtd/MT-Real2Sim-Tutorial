"""
scene_builder.py
场景搭建工具 — USDZ 环境导入、光照、地面、碰撞修复

迁移自 isaac_arm_sim/shared/scene_utils.py, 更新 import 路径.
"""

import os
import numpy as np
import yaml
from pathlib import Path


def load_config(config_path: str) -> dict:
    """加载 YAML 配置文件"""
    with open(config_path, "r") as f:
        return yaml.safe_load(f)


def get_assets_root_path() -> str:
    """获取 Isaac assets 根路径 (5.1: nucleus 模块; 6.2: storage.native)"""
    try:
        from isaacsim.core.utils.nucleus import get_assets_root_path as _get_root
    except ImportError:
        from isaacsim.storage.native import get_assets_root_path as _get_root
    return _get_root()


def create_lighting(world, cfg: dict = None):
    """
    添加场景光源: 一个 Dome Light (环境光) + 一个 Distant Light (主光)

    cfg 可选参数 (均有默认值):
      dome_intensity:    Dome Light 强度 (默认 500, 室内场景建议 1500~3000)
      distant_intensity: Distant Light 强度 (默认 3000, 室内场景建议 500~1000)
      distant_angle:     Distant Light 角直径 (默认 0.53)
      distant_rotation:  Distant Light 旋转角 [rx, ry, rz] (默认 [-45, 30, 0])
    """
    from pxr import UsdLux, Gf

    if cfg is None:
        cfg = {}

    stage = world.stage

    # Dome Light — 环境光，提供均匀基础照明
    dome_intensity = cfg.get("dome_intensity", 500.0)
    dome_light = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome_light.CreateIntensityAttr(dome_intensity)

    # Distant Light — 平行光，模拟太阳光，提供方向性照明和阴影
    distant_intensity = cfg.get("distant_intensity", 3000.0)
    distant_light = UsdLux.DistantLight.Define(stage, "/World/DistantLight")
    distant_light.CreateIntensityAttr(distant_intensity)
    distant_light.CreateAngleAttr(cfg.get("distant_angle", 0.53))
    # 设置光源方向 (从上方斜射)
    rot = cfg.get("distant_rotation", [-45.0, 30.0, 0.0])
    from pxr import UsdGeom
    xform = UsdGeom.Xformable(distant_light.GetPrim())
    xform.AddRotateXYZOp().Set(Gf.Vec3f(*rot))

    print(f"  光照: Dome={dome_intensity}, Distant={distant_intensity}, rot={rot}")


def create_ground_plane(world, z_offset: float = 0.0, invisible: bool = False):
    """添加地面; invisible=True 时仅保留 PhysX 碰撞, 视觉+RTX 不可见 (避免与 3DGS 地面 z-fighting 穿模)"""
    world.scene.add_default_ground_plane(z_position=z_offset)
    if invisible:
        import omni.usd
        from pxr import UsdGeom
        stage = omni.usd.get_context().get_stage()
        if stage is not None:
            prim = stage.GetPrimAtPath("/World/defaultGroundPlane")
            if prim and prim.IsValid():
                UsdGeom.Imageable(prim).MakeInvisible()
                print("[scene] defaultGroundPlane 已设为 invisible (保留物理碰撞)")


def create_environment(world, cfg: dict, physics_cfg: dict = None):
    """
    导入 USDZ 环境场景作为 USD Reference
    并为 mesh 添加碰撞体 (triangle mesh collision)

    physics_cfg 可选参数 (scene.physics):
      collision_approximation: "meshSimplification" | "sdf" | "none" | "convexDecomposition"
      sdf_resolution:          SDF 体素分辨率 (默认 256)
      sdf_subgrid_resolution:  SDF 子网格分辨率 (默认 6)
      sdf_bits_per_subgrid_pixel: 子网格像素位深 (默认 2)
      contact_offset:          碰撞检测提前量 (m, 默认 PhysX 内部值)
      rest_offset:             接触静息偏移 (m, 默认 PhysX 内部值)
    """
    from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf

    if physics_cfg is None:
        physics_cfg = {}

    usdz_path = os.path.expanduser(cfg["usdz_path"])
    if not os.path.isfile(usdz_path):
        raise FileNotFoundError(f"USDZ 文件不存在: {usdz_path}")

    stage = world.stage

    # 创建 /World/Environment Xform 作为容器
    env_prim_path = "/World/Environment"
    env_xform = UsdGeom.Xform.Define(stage, env_prim_path)

    # 添加 USDZ 作为 reference (只读引用)
    env_prim = stage.GetPrimAtPath(env_prim_path)
    env_prim.GetReferences().AddReference(usdz_path)

    # 设置位置
    pos = cfg.get("position", [0.0, 0.0, 0.0])
    env_xform.AddTranslateOp().Set(Gf.Vec3d(*pos))

    # 设置旋转 (欧拉角 → XYZ)
    orient = cfg.get("orientation", [0.0, 0.0, 0.0])
    if any(v != 0.0 for v in orient):
        env_xform.AddRotateXYZOp().Set(Gf.Vec3f(*orient))

    # 设置缩放
    scale = cfg.get("scale", [1.0, 1.0, 1.0])
    if any(v != 1.0 for v in scale):
        env_xform.AddScaleOp().Set(Gf.Vec3d(*scale))

    # ---- 物理碰撞参数 ----
    col_approx = physics_cfg.get("collision_approximation", "meshSimplification")
    contact_offset = physics_cfg.get("contact_offset", None)
    rest_offset = physics_cfg.get("rest_offset", None)
    use_sdf = (col_approx == "sdf")

    # 修复 USDZ prim 属性：可见性 + mesh 碰撞 / 渲染属性
    mesh_count = 0
    keep_collision_invisible = bool(cfg.get("keep_invisible_collision_meshes", False))
    hidden_proxies = {
        prim.GetPath() for prim in Usd.PrimRange(env_prim)
        if keep_collision_invisible and prim.IsA(UsdGeom.Mesh)
        and (prim.HasAPI(UsdPhysics.CollisionAPI) or cfg.get("add_collision", True))
        and UsdGeom.Imageable(prim).ComputeVisibility() == "invisible"
    }
    for prim in Usd.PrimRange(env_prim):
        img = UsdGeom.Imageable(prim)
        if img.ComputeVisibility() == "invisible":
            img.MakeVisible()

        if prim.IsA(UsdGeom.Mesh):
            if prim.GetPath() in hidden_proxies:
                # USD invisibility also removes RTX hits; hide only primary camera rays.
                UsdGeom.PrimvarsAPI(prim).CreatePrimvar(
                    "hideForCamera", Sdf.ValueTypeNames.Bool).Set(True)
            mesh = UsdGeom.Mesh(prim)
            # 设置双面渲染，使深度 pass 在 mesh 内侧也能命中
            mesh.CreateDoubleSidedAttr(True)
            # 关闭细分（2DGS mesh 不应使用 catmullClark 细分）
            mesh.GetSubdivisionSchemeAttr().Set("none")
            # 添加碰撞体
            if cfg.get("add_collision", True):
                if not prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI.Apply(prim)
                if not prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                    mesh_col = UsdPhysics.MeshCollisionAPI.Apply(prim)
                    mesh_col.CreateApproximationAttr(col_approx)

                # PhysX 扩展碰撞属性 (contact offset / rest offset)
                _apply_physx_collision(prim, contact_offset, rest_offset)

                # SDF 碰撞扩展属性
                if use_sdf:
                    _apply_physx_sdf(prim, physics_cfg)

            mesh_count += 1

    # ---- 碰撞代理（可选）：为扫描网格中的长椅/花坛等“可爬阶梯状”物体加平滑碰撞罩 ----
    proxies = cfg.get("collision_proxies") or []
    for i, proxy in enumerate(proxies):
        ptype = proxy.get("type", "cylinder")
        if ptype == "ramp":
            import math as _math
            x0, y0 = [float(v) for v in proxy["p0"]]
            x1, y1 = [float(v) for v in proxy["p1"]]
            width = float(proxy["width"])
            z0 = float(proxy["z0"]); z1 = float(proxy["z1"])
            thickness = float(proxy.get("thickness", 0.06))
            dx, dy = x1 - x0, y1 - y0
            horiz = _math.hypot(dx, dy); dz = z1 - z0
            slope_len = _math.hypot(horiz, dz)
            yaw = _math.atan2(dy, dx)
            theta = _math.atan2(dz, horiz)
            nx = -_math.sin(theta) * _math.cos(yaw)
            ny = -_math.sin(theta) * _math.sin(yaw)
            nz = _math.cos(theta)
            mid = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
            center = (mid[0] - 0.5 * thickness * nx,
                      mid[1] - 0.5 * thickness * ny,
                      mid[2] - 0.5 * thickness * nz)
            cube = UsdGeom.Cube.Define(stage, f"{env_prim_path}/collision_proxy_{i}")
            cube.GetSizeAttr().Set(1.0)
            xf = UsdGeom.Xformable(cube)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*center))
            xf.AddRotateZOp().Set(float(_math.degrees(yaw)))
            xf.AddRotateYOp().Set(float(-_math.degrees(theta)))
            xf.AddScaleOp().Set(Gf.Vec3d(slope_len, width, thickness))
            UsdGeom.Imageable(cube.GetPrim()).MakeInvisible()
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            print(f"  [proxy] 缓坡 #{i}: ({x0:.2f},{y0:.2f},z{z0:+.2f}) -> ({x1:.2f},{y1:.2f},z{z1:+.2f})"
                  f" 坡角={_math.degrees(theta):.1f}° 宽={width:.2f} 长={slope_len:.2f}")
            continue
        if ptype != "cylinder":
            print(f"  [proxy] 跳过未知类型 {ptype}")
            continue
        cx, cy = [float(v) for v in proxy["center"]]
        radius = float(proxy["radius"])
        z_min = float(proxy.get("z_min", 0.0))
        z_max = float(proxy.get("z_max", 0.5))
        cyl = UsdGeom.Cylinder.Define(stage, f"{env_prim_path}/collision_proxy_{i}")
        cyl.GetRadiusAttr().Set(radius)
        cyl.GetHeightAttr().Set(max(z_max - z_min, 0.05))
        cyl.GetAxisAttr().Set("Z")
        xf = UsdGeom.Xformable(cyl)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, (z_min + z_max) / 2.0))
        UsdGeom.Imageable(cyl.GetPrim()).MakeInvisible()
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
        print(f"  [proxy] 圆柱碰撞罩 #{i}: center=({cx:.2f},{cy:.2f}) r={radius:.2f} z[{z_min:.2f},{z_max:.2f}]")

    col_desc = col_approx
    if contact_offset is not None:
        col_desc += f", contactOffset={contact_offset}"
    if rest_offset is not None:
        col_desc += f", restOffset={rest_offset}"
    print(f"  环境修复: {mesh_count} 个 mesh (visible + doubleSided + subdivision=none + {col_desc})")

    print(f"  环境场景已加载: {usdz_path}")
    return env_prim


def _apply_physx_collision(prim, contact_offset=None, rest_offset=None):
    """
    应用 PhysxCollisionAPI 设置 contactOffset / restOffset.
    增大 contactOffset 可减少高速穿模; 正 restOffset 让物体在接触面略上方静止, 减少抖动.
    """
    if contact_offset is None and rest_offset is None:
        return

    try:
        from pxr import PhysxSchema
    except ImportError:
        print("  [WARN] PhysxSchema 不可用, 跳过 contact/rest offset 设置")
        return

    if not prim.HasAPI(PhysxSchema.PhysxCollisionAPI):
        PhysxSchema.PhysxCollisionAPI.Apply(prim)
    physx_col = PhysxSchema.PhysxCollisionAPI(prim)

    if contact_offset is not None:
        physx_col.CreateContactOffsetAttr(float(contact_offset))
    if rest_offset is not None:
        physx_col.CreateRestOffsetAttr(float(rest_offset))


def _apply_physx_sdf(prim, physics_cfg: dict):
    """
    应用 PhysxSDFMeshCollisionAPI 设置 SDF 碰撞参数.
    SDF 对重建 mesh 的薄面片和小漏洞鲁棒性远优于 meshSimplification.
    """
    try:
        from pxr import PhysxSchema
    except ImportError:
        print("  [WARN] PhysxSchema 不可用, 跳过 SDF 碰撞设置")
        return

    if not prim.HasAPI(PhysxSchema.PhysxSDFMeshCollisionAPI):
        PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(prim)
    sdf_api = PhysxSchema.PhysxSDFMeshCollisionAPI(prim)

    sdf_resolution = physics_cfg.get("sdf_resolution", 256)
    sdf_api.CreateSdfResolutionAttr(int(sdf_resolution))

    sdf_subgrid = physics_cfg.get("sdf_subgrid_resolution", 6)
    sdf_api.CreateSdfSubgridResolutionAttr(int(sdf_subgrid))

    sdf_bits = physics_cfg.get("sdf_bits_per_subgrid_pixel", 2)
    sdf_api.CreateSdfBitsPerSubgridPixelAttr(
        "BitsPerPixel%d" % int(sdf_bits) if int(sdf_bits) in (1, 2, 4) else "BitsPerPixel2"
    )
