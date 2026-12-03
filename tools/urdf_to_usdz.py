#!/usr/bin/env python3
"""URDF 机器人 → USDZ 视觉模型转换 (Isaac Sim 用)。

只处理 <visual> 网格 (忽略 collision/inertial)，按 URDF 关节树在零位姿态下
计算每个 link/visual 的世界变换，合成单个 USDZ。用于把 Gazebo/RoboMaster
模型 (DAE/STL + 贴图) 转成可被 Isaac 场景引用 (reference) 的视觉资产。

材质:
  - 每个几何体用 DAE 的 baseColorFactor 作为 diffuse 颜色;
  - 网格文件名等于 --armor-mesh-stem (默认 small_armor) 的装甲板，若提供
    --armor-texture 则按主平面生成平面 UV 并贴号码图 (原始 DAE 无 TEXCOORD)。

用法:
  PYTHONPATH=.pydeps-scene python3 tools/urdf_to_usdz.py \
    --urdf <robot.urdf> --out <visual.usdz> \
    --armor-texture <small_num3.png>
"""
import argparse
import os
import shutil
import tempfile
import xml.etree.ElementTree as ET

import numpy as np


def _rpy_to_mat(r, p, y):
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _origin(elem):
    if elem is None:
        return np.zeros(3), np.zeros(3)
    o = elem.find("origin")
    if o is None:
        return np.zeros(3), np.zeros(3)
    xyz = np.array([float(v) for v in o.get("xyz", "0 0 0").split()])
    rpy = np.array([float(v) for v in o.get("rpy", "0 0 0").split()])
    return xyz, rpy


def _compose(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = _rpy_to_mat(*rpy)
    T[:3, 3] = xyz
    return T


def _rpy_to_quat(r, p, y):
    cr, sr = np.cos(r / 2), np.sin(r / 2)
    cp, sp = np.cos(p / 2), np.sin(p / 2)
    cy, sy = np.cos(y / 2), np.sin(y / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def parse_urdf(path):
    root = ET.parse(path).getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = []
    for j in root.findall("joint"):
        parent = j.find("parent").get("link")
        child = j.find("child").get("link")
        xyz, rpy = _origin(j)
        joints.append((parent, child, _compose(xyz, rpy)))
    return links, joints


def link_transforms(links, joints):
    T = {name: np.eye(4) for name in links}
    for _ in range(len(links) + len(joints)):
        for parent, child, Tj in joints:
            T[child] = T[parent] @ Tj
    return T


def planar_uv(verts):
    """按 PCA 主平面生成 [0,1]² UV (装甲板号码贴图用; 原 DAE 无 TEXCOORD)。"""
    c = verts.mean(axis=0)
    d = verts - c
    cov = d.T @ d
    w, v = np.linalg.eigh(cov)
    u_axis, v_axis = v[:, 2], v[:, 1]  # 最大/次大方差方向
    u = d @ u_axis
    vv = d @ v_axis
    u = (u - u.min()) / max(float(np.ptp(u)), 1e-9)
    vv = (vv - vv.min()) / max(float(np.ptp(vv)), 1e-9)
    return np.stack([u, vv], axis=1).astype(np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--armor-texture", default="")
    ap.add_argument("--armor-mesh-stem", default="small_armor")
    ap.add_argument("--skip-substr", default="", help="逗号分隔, 跳过网格路径含这些子串的 visual")
    ap.add_argument("--scale", type=float, default=1.0)
    args = ap.parse_args()

    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, UsdUtils, Vt
    import trimesh

    urdf_dir = os.path.dirname(os.path.abspath(args.urdf))
    links, joints = parse_urdf(args.urdf)
    link_T = link_transforms(links, joints)
    skip = [s for s in args.skip_substr.split(",") if s]

    stage = Usd.Stage.CreateInMemory()
    root = UsdGeom.Xform.Define(stage, "/RoboMaster")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    usd_dir = tempfile.mkdtemp(prefix="robomaster_usd_")
    tex_rel = ""
    if args.armor_texture:
        os.makedirs(os.path.join(usd_dir, "textures"), exist_ok=True)
        tex_rel = f"textures/{os.path.basename(args.armor_texture)}"
        shutil.copy(args.armor_texture, os.path.join(usd_dir, tex_rel))

    shader_cache = {"n": 0}

    def make_material(color, texture):
        key = (tuple(np.round(color, 3)), texture)
        prim = stage.GetPrimAtPath(f"/RoboMaster/Looks/{key[0]}_{os.path.basename(texture)}")
        if prim.IsValid():
            return UsdShade.Material(prim)
        idx = shader_cache["n"]
        shader_cache["n"] += 1
        mpath = f"/RoboMaster/Looks/mat{idx}"
        mat = UsdShade.Material.Define(stage, mpath)
        sh = UsdShade.Shader.Define(stage, f"{mpath}/shader")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
        diff = sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f)
        if texture:
            reader = UsdShade.Shader.Define(stage, f"{mpath}/tex")
            reader.CreateIdAttr("UsdUVTexture")
            reader.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(texture)
            reader.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
            reader.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
            diff.ConnectToSource(reader.ConnectableAPI(), "rgb")
        else:
            diff.Set(Gf.Vec3f(*[float(c) for c in color]))
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        return mat

    n_mesh = 0
    n_armor = 0
    bounds = [np.full(3, np.inf), np.full(3, -np.inf)]
    for link_name, link in links.items():
        T_link = link_T[link_name]
        for vi, vis in enumerate(link.findall("visual")):
            mesh_elem = vis.find("geometry/mesh")
            if mesh_elem is None:
                continue
            fname = mesh_elem.get("filename")
            if any(s in fname for s in skip):
                continue
            mesh_path = os.path.normpath(os.path.join(urdf_dir, fname))
            if not os.path.isfile(mesh_path):
                print(f"  [skip] missing mesh {mesh_path}")
                continue
            basename = os.path.splitext(os.path.basename(fname))[0]
            is_armor = basename == args.armor_mesh_stem and tex_rel

            xyz, rpy = _origin(vis)
            T_vis = T_link @ _compose(xyz, rpy)
            scene = trimesh.load(mesh_path, force="scene")
            for gi, (gname, geom) in enumerate(scene.geometry.items()):
                gx = scene.graph.get(gname)
                T_geom = gx[0] if gx is not None and gx[0] is not None else np.eye(4)
                V = np.asarray(geom.vertices, dtype=np.float64) @ T_geom[:3, :3].T + T_geom[:3, 3]
                F = np.asarray(geom.faces, dtype=np.int32)
                if len(F) == 0:
                    continue

                mat = getattr(geom.visual, "material", None)
                col = getattr(mat, "baseColorFactor", None)
                color = np.array(col[:3], dtype=np.float64) / 255.0 if col is not None \
                    else np.array([0.6, 0.6, 0.6])
                if color.max() < 0.02:
                    color = np.array([0.12, 0.12, 0.12])

                uv = planar_uv(V) if is_armor else None
                if uv is not None:
                    n_armor += 1

                mesh = UsdGeom.Mesh.Define(stage, f"/RoboMaster/{link_name}/v{vi}_g{gi}")
                mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(V.astype(np.float32)))
                mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(
                    np.full(len(F), 3, dtype=np.int32)))
                mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(F.ravel()))
                mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
                mesh.CreateOrientationAttr(UsdGeom.Tokens.rightHanded)
                try:
                    nrm = np.asarray(geom.vertex_normals, dtype=np.float32)
                    if len(nrm) == len(V):
                        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(nrm))
                        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
                except Exception:
                    pass
                if uv is not None and len(uv) == len(V):
                    pv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
                        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
                    pv.Set(Vt.Vec2fArray.FromNumpy(uv))

                m = make_material(color, tex_rel if uv is not None else "")
                UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(m)
                bounds[0] = np.minimum(bounds[0], V.min(axis=0))
                bounds[1] = np.maximum(bounds[1], V.max(axis=0))
                n_mesh += 1

    usda = os.path.join(usd_dir, "robot.usda")
    stage.GetRootLayer().Export(usda)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    ok = UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(usda), args.out)
    print(f"[urdf_to_usdz] {args.urdf}")
    print(f"  meshes={n_mesh} (armor textured={n_armor}) links={len(links)} "
          f"-> {args.out} (usdz ok={ok})")
    print(f"  bbox min={np.round(bounds[0], 3)} max={np.round(bounds[1], 3)}")
    if tex_rel:
        print(f"  armor texture packed: {tex_rel}")


if __name__ == "__main__":
    main()