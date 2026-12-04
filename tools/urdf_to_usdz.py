#!/usr/bin/env python3
"""机器人视觉模型 → USDZ 转换 (Isaac Sim 用)。

支持 URDF 与 SDF (SDFormat 1.7+ 的 <pose relative_to=...> 位姿语义):
只处理视觉网格 (忽略 collision/inertial)，按关节/位姿图在零位姿态下计算每个
visual 的世界变换，合成单个 USDZ。用于把 Gazebo/RoboMaster 模型 (DAE/STL +
贴图) 转成可被 Isaac 场景引用 (reference) 的视觉资产。

材质:
  - 每个几何体用 DAE 的 baseColorFactor 作为 diffuse 颜色;
  - 网格文件名等于 --armor-mesh-stem (默认 small_armor) 的装甲板，若提供
    --armor-texture 则按主平面生成平面 UV 并贴号码图 (原始 DAE 无 TEXCOORD)。

用法:
  PYTHONPATH=.pydeps-scene python3 tools/urdf_to_usdz.py \
    --urdf <robot.urdf|robot.sdf> --out <visual.usdz> \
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


def _sdf_pose(elem):
    """<pose relative_to="...">x y z r p y</pose> -> (T, relative_to 或 None)."""
    p = elem.find("pose")
    if p is None or not (p.text or "").strip():
        return None, None
    vals = [float(v) for v in (p.text or "").split()]
    return _compose(vals[0:3], vals[3:6]), p.get("relative_to")


def parse_sdf(path):
    """返回 (model 元素, frame 表 name -> (relative_to|None, T_local))."""
    root = ET.parse(path).getroot()
    model = root.find("model")
    if model is None:
        raise ValueError(f"no <model> in {path}")
    entities = {}
    for link in model.findall("link"):
        T, rel = _sdf_pose(link)
        entities[link.get("name")] = (rel, T if T is not None else np.eye(4))
    for joint in model.findall("joint"):
        T, rel = _sdf_pose(joint)
        if rel is None:  # SDF 默认: 关节位姿相对父 link
            parent = joint.find("parent")
            rel = (parent.text or "").strip() if parent is not None else None
        entities[joint.get("name")] = (rel, T if T is not None else np.eye(4))
    for frame in model.findall("frame"):
        T, rel = _sdf_pose(frame)
        entities[frame.get("name")] = (rel, T if T is not None else np.eye(4))
    return model, entities


def resolve_frame(name, entities, cache, stack=()):
    if name in cache:
        return cache[name]
    if name in stack:
        raise RuntimeError(f"pose cycle at SDF frame '{name}'")
    if name not in entities:
        raise KeyError(f"unknown SDF frame: {name}")
    rel, T = entities[name]
    world = resolve_frame(rel, entities, cache, stack + (name,)) @ T if rel else T
    cache[name] = world
    return world


def _resolve_mesh_uri(uri, pkg_root):
    if uri.startswith("model://"):
        return os.path.normpath(os.path.join(pkg_root, "models", uri[len("model://"):]))
    if uri.startswith("file://"):
        return uri[len("file://"):]
    return os.path.normpath(os.path.join(pkg_root, uri))


def apply_link_offsets(entities, offsets):
    """对指定 frame 追加平移 (同时作用于其子链). offsets: {name: (dx, dy, dz)}."""
    for name, (dx, dy, dz) in offsets.items():
        if name not in entities:
            raise KeyError(f"--link-offset: unknown link/frame '{name}'")
        rel, T = entities[name]
        S = np.eye(4)
        S[:3, 3] = (dx, dy, dz)
        entities[name] = (rel, S @ T)


def collect_visuals(path, skip, link_offsets=None):
    """收集所有视觉网格: [(link, visual_index, mesh_path, T_link, T_local)].

    T_link 为 link 世界变换, T_local 为 visual 相对 link 的变换;
    普通 link 直接烘焙 T_link @ T_local, 旋转件 (--spin-links) 保留层级.
    """
    visuals = []
    if os.path.splitext(path)[1].lower() == ".sdf":
        pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(path)))
        model, entities = parse_sdf(path)
        if link_offsets:
            apply_link_offsets(entities, link_offsets)
        cache = {}
        for link in model.findall("link"):
            lname = link.get("name")
            T_link = resolve_frame(lname, entities, cache)
            for vi, vis in enumerate(link.findall("visual")):
                mesh_elem = vis.find("geometry/mesh")
                uri_elem = mesh_elem.find("uri") if mesh_elem is not None else None
                if uri_elem is None or not (uri_elem.text or "").strip():
                    continue
                uri = uri_elem.text.strip()
                if any(s in uri for s in skip):
                    continue
                T_vis, vrel = _sdf_pose(vis)
                if T_vis is None:
                    T_local = np.eye(4)
                elif vrel:
                    T_local = np.linalg.inv(T_link) @ (resolve_frame(vrel, entities, cache) @ T_vis)
                else:
                    T_local = T_vis
                visuals.append((lname, vi, _resolve_mesh_uri(uri, pkg_root), T_link, T_local))
        return visuals

    urdf_dir = os.path.dirname(os.path.abspath(path))
    links, joints = parse_urdf(path)
    link_T = link_transforms(links, joints)
    for lname, link in links.items():
        for vi, vis in enumerate(link.findall("visual")):
            mesh_elem = vis.find("geometry/mesh")
            if mesh_elem is None:
                continue
            fname = mesh_elem.get("filename")
            if not fname or any(s in fname for s in skip):
                continue
            xyz, rpy = _origin(vis)
            visuals.append((lname, vi, os.path.normpath(os.path.join(urdf_dir, fname)),
                            link_T[lname], _compose(xyz, rpy)))
    return visuals


def _mat_to_quat(R):
    """旋转矩阵 -> (w, x, y, z) 四元数."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return (w, x, y, z)


def box_between(p0, p1, width):
    """沿 p0->p1 的方形柱体 (24 顶点/12 三角, 每面独立法线)."""
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    d = p1 - p0
    L = np.linalg.norm(d)
    if L < 1e-9:
        return None
    z = d / L
    up = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    h = width / 2.0
    corners = [p0 + u * h * x + v * h * y for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    top = [c + d for c in corners]
    faces = [((0, 1, 2, 3), (0, 0, -1)), ((4, 5, 6, 7), (0, 0, 1))]
    for i in range(4):
        j = (i + 1) % 4
        n = np.cross(corners[j] - corners[i], d)
        n /= np.linalg.norm(n)
        faces.append(((i, j, 4 + j, 4 + i), tuple(n)))
    V, N, F = [], [], []
    for quad, n in faces:
        base = len(V)
        for idx in quad:
            V.append(corners[idx] if idx < 4 else top[idx - 4])
            N.append(n)
        F += [(base, base + 1, base + 2), (base, base + 2, base + 3)]
    return np.array(V), np.array(N), np.array(F, dtype=np.int32)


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
    ap.add_argument("--urdf", required=True, help="输入关节模型: .urdf 或 .sdf")
    ap.add_argument("--out", required=True)
    ap.add_argument("--armor-texture", default="")
    ap.add_argument("--armor-mesh-stem", default="small_armor")
    ap.add_argument("--skip-substr", default="", help="逗号分隔, 跳过网格路径含这些子串的 visual")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--link-offset", action="append", default=[],
                    help="对 SDF frame 追加平移 'name,dx,dy,dz' (可多次; 子链随之移动)")
    ap.add_argument("--connector", action="append", default=[],
                    help="附加方形支柱 'x0,y0,z0,x1,y1,z1,width' (可多次, 深灰色)")
    ap.add_argument("--spin-links", default="",
                    help="逗号分隔, 这些 link 生成独立 Xform 节点(轮子滚动用), 几何保留局部坐标")
    args = ap.parse_args()

    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, UsdUtils, Vt
    import trimesh

    skip = [s for s in args.skip_substr.split(",") if s]
    link_offsets = {}
    for spec in args.link_offset:
        parts = [p.strip() for p in spec.split(",")]
        if len(parts) != 4:
            ap.error(f"--link-offset 格式应为 name,dx,dy,dz: {spec}")
        link_offsets[parts[0]] = tuple(float(v) for v in parts[1:])
    visuals = collect_visuals(args.urdf, skip, link_offsets)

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
    material_by_key = {}

    def make_material(color, texture):
        key = (tuple(np.round(color, 3)), texture)
        if key in material_by_key:
            return material_by_key[key]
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
        material_by_key[key] = mat
        return mat

    spin_links = {s.strip() for s in args.spin_links.split(",") if s.strip()}
    spun = set()
    n_mesh = 0
    n_armor = 0
    bounds = [np.full(3, np.inf), np.full(3, -np.inf)]
    for link_name, vi, mesh_path, T_link, T_local in visuals:
        if not os.path.isfile(mesh_path):
            print(f"  [skip] missing mesh {mesh_path}")
            continue
        if link_name in spin_links:
            if link_name not in spun:
                xf = UsdGeom.Xform.Define(stage, f"/RoboMaster/{link_name}")
                tr = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
                tr.Set(Gf.Vec3d(float(T_link[0, 3]), float(T_link[1, 3]), float(T_link[2, 3])))
                qw, qx, qy, qz = _mat_to_quat(T_link[:3, :3])
                xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(
                    Gf.Quatf(qw, qx, qy, qz))
                spun.add(link_name)
            T_base = T_local  # 几何保留 link 局部坐标, 运行时旋转 Xform
        else:
            T_base = T_link @ T_local
        basename = os.path.splitext(os.path.basename(mesh_path))[0]
        is_armor = basename == args.armor_mesh_stem and tex_rel

        scene = trimesh.load(mesh_path, force="scene")
        for gi, (gname, geom) in enumerate(scene.geometry.items()):
            gx = scene.graph.get(gname)
            T_geom = gx[0] if gx is not None and gx[0] is not None else np.eye(4)
            T = T_base @ T_geom
            if args.scale != 1.0:
                T = np.diag([args.scale, args.scale, args.scale, 1.0]) @ T
            V = np.asarray(geom.vertices, dtype=np.float64) @ T[:3, :3].T + T[:3, 3]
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
                nrm = np.asarray(geom.vertex_normals, dtype=np.float64)
                if len(nrm) == len(V):
                    nrm = nrm @ T[:3, :3].T
                    norm = np.linalg.norm(nrm, axis=1, keepdims=True)
                    nrm = nrm / np.maximum(norm, 1e-9)
                    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(nrm.astype(np.float32)))
                    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
            except Exception:
                pass
            if uv is not None and len(uv) == len(V):
                pv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
                    "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
                pv.Set(Vt.Vec2fArray.FromNumpy(uv))

            m = make_material(color, tex_rel if uv is not None else "")
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(m)
            Vb = V + T_link[:3, 3] if link_name in spin_links else V
            bounds[0] = np.minimum(bounds[0], Vb.min(axis=0))
            bounds[1] = np.maximum(bounds[1], Vb.max(axis=0))
            n_mesh += 1

    for ci, spec in enumerate(args.connector):
        parts = [p.strip() for p in spec.split(",")]
        if len(parts) != 7:
            ap.error(f"--connector 格式应为 x0,y0,z0,x1,y1,z1,width: {spec}")
        vals = [float(v) for v in parts]
        box = box_between(vals[0:3], vals[3:6], vals[6])
        if box is None:
            continue
        V, N, F = box
        mesh = UsdGeom.Mesh.Define(stage, f"/RoboMaster/connector_{ci}")
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(V.astype(np.float32)))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(
            np.full(len(F), 3, dtype=np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(F.ravel()))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateOrientationAttr(UsdGeom.Tokens.rightHanded)
        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(N.astype(np.float32)))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        m = make_material((0.12, 0.12, 0.12), "")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(m)
        bounds[0] = np.minimum(bounds[0], V.min(axis=0))
        bounds[1] = np.maximum(bounds[1], V.max(axis=0))
        n_mesh += 1

    usda = os.path.join(usd_dir, "robot.usda")
    stage.GetRootLayer().Export(usda)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    ok = UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(usda), args.out)
    print(f"[urdf_to_usdz] {args.urdf}")
    print(f"  meshes={n_mesh} (armor textured={n_armor}) links={len(visuals)} "
          f"-> {args.out} (usdz ok={ok})")
    print(f"  bbox min={np.round(bounds[0], 3)} max={np.round(bounds[1], 3)}")
    if tex_rel:
        print(f"  armor texture packed: {tex_rel}")


if __name__ == "__main__":
    main()
