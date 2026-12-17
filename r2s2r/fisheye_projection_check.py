"""FishPoly LUT 端到端投影验证 (headless, 容器内运行)。

在已知 (θ,φ) 方向放置自发光小球, 断言渲染像素命中 FishPoly 预测位置,
且不命中 pinhole 预测位置 → 证明 OmniLensDistortionLutAPI 在渲染器中生效。

运行: /isaac-sim/python.sh r2s2r/fisheye_projection_check.py
"""
import sys

import numpy as np
import yaml

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from r2s2r.core.sensor_suite import SensorSuite  # noqa: E402
from r2s2r.core.fishpoly_lut import fishpoly_r  # noqa: E402

CALIB = "/workspace/r2s2r/configs/calibration/odin1_fisheye_test"
SCALE = 0.5
DIST = 3.0
COLORS = [(1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 0), (1, 0, 1), (0, 1, 1)]


def main():
    with open(f"{CALIB}/intrinsics_camera1.yaml") as f:
        intr = yaml.safe_load(f)
    W = int(round(intr["image_width"] * SCALE))
    H = int(round(intr["image_height"] * SCALE))
    A11, A12, A22 = (intr[k] * SCALE for k in ("A11", "A12", "A22"))
    u0, v0 = intr["u0"] * SCALE, intr["v0"] * SCALE
    coeffs = tuple(intr[k] for k in ("k2", "k3", "k4", "k5", "k6", "k7"))

    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    suite = SensorSuite(CALIB, "/World", camera_render_scale=SCALE)
    suite.build(world)

    import omni.usd
    stage = omni.usd.get_context().get_stage()

    cam = suite.get_sensor("camera1")
    M = UsdGeom.Xformable(cam.prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    rot = M.ExtractRotation()
    cam_pos = np.array(M.ExtractTranslation())

    targets = []
    i = 0
    for theta_deg in (15, 30, 45, 60):
        for phi_deg in (0, 90, 180, 270):
            theta, phi = np.deg2rad(theta_deg), np.deg2rad(phi_deg)
            r = float(fishpoly_r(theta, coeffs))
            u = A11 * r * np.cos(phi) + A12 * r * np.sin(phi) + u0
            v = A22 * r * np.sin(phi) + v0
            if not (6 <= u <= W - 6 and 6 <= v <= H - 6):
                continue
            st = np.sin(theta)
            dir_view = Gf.Vec3d(st * np.cos(phi), -st * np.sin(phi), -np.cos(theta))
            wd = rot.TransformDir(dir_view)
            pos = cam_pos + np.array([wd[0], wd[1], wd[2]]) * DIST
            if pos[2] < 0.08:
                continue  # 埋入地面以下, 不可见
            color = COLORS[i % len(COLORS)]
            path = f"/World/Target{i}"
            sphere = UsdGeom.Sphere.Define(stage, path)
            sphere.CreateRadiusAttr(0.06)
            UsdGeom.XformCommonAPI(sphere).SetTranslate(Gf.Vec3d(*pos))
            mat = UsdShade.Material.Define(stage, f"/World/Look{i}")
            shader = UsdShade.Shader.Define(stage, f"/World/Look{i}/shader")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0, 0, 0))
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            UsdShade.MaterialBindingAPI.Apply(sphere.GetPrim()).Bind(mat)
            pu = W * 0.5 + (intr["A11"] * SCALE) * np.tan(theta) * np.cos(phi) + (u0 - W * 0.5)
            pv = H * 0.5 + (intr["A22"] * SCALE) * np.tan(theta) * np.sin(phi) + (v0 - H * 0.5)
            targets.append(dict(i=i, theta=theta_deg, phi=phi_deg, u=u, v=v,
                                pu=pu, pv=pv, color=color))
            i += 1

    world.reset()
    suite.initialize()
    for _ in range(15):
        world.step(render=True)
    cam_data = suite.get_data_by_type("camera")
    rgb = np.asarray(cam_data["camera1"]["rgb"])
    if rgb.ndim != 3 or rgb.shape[0] != H:
        print(f"unexpected camera frame shape: {rgb.shape}", flush=True)
        app.close()
        sys.exit(1)
    rgb = rgb[:, :, :3]
    import cv2
    import os
    os.makedirs("/tmp/fisheye_test", exist_ok=True)
    cv2.imwrite("/tmp/fisheye_test/projection_check.png", rgb[:, :, ::-1])

    def matches(px, color):
        c = px.astype(float)
        m = c.max()
        if m < 30:
            return False
        return np.max(np.abs(c / m - np.array(color))) < 0.3

    def hit(x, y, color, win):
        x, y = int(round(x)), int(round(y))
        for dy in range(-win, win + 1):
            for dx in range(-win, win + 1):
                yy, xx = y + dy, x + dx
                if 0 <= yy < H and 0 <= xx < W and matches(rgb[yy, xx], color):
                    return (xx, yy)
        return None

    failures = []
    for t in targets:
        fp = hit(t["u"], t["v"], t["color"], 4)
        ok = fp is not None
        neg = ""
        pp = None
        if 6 <= t["pu"] <= W - 6 and 6 <= t["pv"] <= H - 6 and \
                np.hypot(t["pu"] - t["u"], t["pv"] - t["v"]) > 15:
            pp = hit(t["pu"], t["pv"], t["color"], 2)
            if pp is not None:
                ok = False
                neg = " (pinhole 位置也命中 → LUT 未生效!)"
        print(f"target{t['i']:02d} θ={t['theta']:2d}° φ={t['phi']:3d}° "
              f"fishpoly=({t['u']:6.1f},{t['v']:6.1f}) pinhole=({t['pu']:6.1f},{t['pv']:6.1f}) "
              f"hit_fp={fp} hit_ph={pp} {'PASS' if ok else 'FAIL'}{neg}", flush=True)
        if not ok:
            failures.append(t["i"])

    print(f"\n{len(targets) - len(failures)}/{len(targets)} targets verified", flush=True)
    app.close()
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()