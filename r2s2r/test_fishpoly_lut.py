"""FishPoly LUT 数学与 NVIDIA OmniLensDistortionLutAPI 约定测试。

约定 (docs.omniverse.nvidia.com/materials-and-rendering/latest/cameras.html):
  - view space: 相机朝 −Z, Y 向上; NDC Y 向下。
  - direction 纹理: texel 中心 NDC → 单位方向; 域外哨兵 (0,0,+1); 光心 (0,0,−1)。
  - position 纹理: texel 中心 octahedral UV → 解码后 Z 取反 → 投影 NDC; 无哨兵。
"""
import importlib.util
import json
import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np

from r2s2r.core import fishpoly_lut as fl

ROOT = Path(__file__).resolve().parent.parent

# 真机 Odin1 标定值 (calibration/odin1/intrinsics_camera1.yaml)
COEFFS = (5.0379242441551616e-05, -7.4415257914767799e-03,
          -4.1365539417288134e-02, 5.5346546592564667e-02,
          -3.3479736619860797e-02, 5.9355751390599035e-03)
PARAMS = {
    "coeffs": COEFFS,
    "A11": 7.3735683773268692e+02,
    "A12": -4.0977897450998052e-01,
    "A22": 7.3729158717678535e+02,
    "u0": 7.9437192080462398e+02,
    "v0": 6.6625886729029014e+02,
    "width": 1600, "height": 1296,
    "max_theta": np.deg2rad(120),
}
INTRINSICS = {
    "image_width": 1600, "image_height": 1296,
    "A11": PARAMS["A11"], "A12": PARAMS["A12"], "A22": PARAMS["A22"],
    "u0": PARAMS["u0"], "v0": PARAMS["v0"],
    "k2": COEFFS[0], "k3": COEFFS[1], "k4": COEFFS[2],
    "k5": COEFFS[3], "k6": COEFFS[4], "k7": COEFFS[5],
    "maxIncidentAngle": 120,
}


def _read_exr(path):
    """测试专用: 读取 _save_exr 写出的未压缩 scanline EXR。"""
    data = Path(path).read_bytes()
    assert data[:4] == struct.pack('<I', 0x01312F76)
    pos = 8
    attrs = {}
    while True:
        e = data.index(b'\x00', pos)
        name = data[pos:e].decode()
        pos = e + 1
        if name == '':
            break
        e = data.index(b'\x00', pos)
        pos = e + 1
        size = struct.unpack_from('<I', data, pos)[0]
        pos += 4
        attrs[name] = data[pos:pos + size]
        pos += size
    ch = attrs['channels']
    names = []
    p = 0
    while ch[p] != 0:
        e = ch.index(b'\x00', p)
        names.append(ch[p:e].decode())
        p = e + 1 + 16
    x0, y0, x1, y1 = struct.unpack('<iiii', attrs['dataWindow'])
    width, height = x1 - x0 + 1, y1 - y0 + 1
    pos += 8 * height
    out = {n: np.zeros((height, width), np.float32) for n in names}
    for _ in range(height):
        yy = struct.unpack_from('<i', data, pos)[0]
        pos += 4
        size = struct.unpack_from('<I', data, pos)[0]
        pos += 4
        for i, n in enumerate(names):
            out[n][yy] = np.frombuffer(data, np.float32, width, pos + i * width * 4)
        pos += size
    return out


def _view_dirs(theta, phi_img):
    """图像方位角 φ (v 向下) → view space 方向 (Y 向上, −Z 前)。"""
    st = np.sin(theta)
    return st * np.cos(phi_img), -st * np.sin(phi_img), -np.cos(theta)


class FishPolyMathTest(unittest.TestCase):
    def test_inverse_r_roundtrip(self):
        theta = np.linspace(0, np.deg2rad(120), 500)
        r = fl.fishpoly_r(theta, COEFFS)
        np.testing.assert_allclose(fl.fishpoly_inverse_r(r, COEFFS), theta, atol=1e-8)

    def test_calibrated_domain_monotonic(self):
        # Newton 反求依赖 [0,120°] 内 dr/dθ>0; 系数变更时此测试预警回折
        theta = np.linspace(0, np.deg2rad(120), 1000)
        self.assertTrue((fl.fishpoly_dr(theta, COEFFS) > 0).all())

    def test_fit_ftheta_inverse_subpixel_in_sensor_domain(self):
        # 真机角像素半径 1045.4px (θ_corner≈86.87°); 域内拟合误差须 <1.5px
        coeffs, err = fl.fit_ftheta_inverse(COEFFS, PARAMS["A11"], 1045.4)
        self.assertEqual(coeffs[0], 0.0)
        self.assertLess(err * PARAMS["A11"], 1.5)

    def test_fit_ftheta_inverse_roundtrip(self):
        coeffs, _ = fl.fit_ftheta_inverse(COEFFS, PARAMS["A11"], 1045.4)
        theta = np.linspace(0, np.deg2rad(86.87), 300)
        r = PARAMS["A11"] * fl.fishpoly_r(theta, COEFFS)
        recon = sum(coeffs[p] * r ** p for p in range(1, 5))
        np.testing.assert_allclose(recon, theta, atol=np.deg2rad(0.1))

    def test_project_optical_axis(self):
        ndc_x, ndc_y = fl._fishpoly_project(
            np.array([0.0]), np.array([0.0]), np.array([-1.0]), PARAMS)
        self.assertAlmostEqual(ndc_x[0], PARAMS["u0"] / 1600, places=9)
        self.assertAlmostEqual(ndc_y[0], PARAMS["v0"] / 1296, places=9)

    def test_unproject_optical_center(self):
        dx, dy, dz = fl._fishpoly_unproject(
            np.array([[PARAMS["u0"] / 1600]]),
            np.array([[PARAMS["v0"] / 1296]]), PARAMS)
        np.testing.assert_allclose([dx[0, 0], dy[0, 0], dz[0, 0]], [0, 0, -1], atol=1e-9)

    def test_project_matches_affine_formula(self):
        theta = np.deg2rad([10.0, 30.0, 60.0, 85.0])
        phi = np.deg2rad([0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0])
        T, P = np.meshgrid(theta, phi)
        dx, dy, dz = _view_dirs(T, P)
        ndc_x, ndc_y = fl._fishpoly_project(dx, dy, dz, PARAMS)
        r = fl.fishpoly_r(T, COEFFS)
        u = PARAMS["A11"] * r * np.cos(P) + PARAMS["A12"] * r * np.sin(P) + PARAMS["u0"]
        v = PARAMS["A22"] * r * np.sin(P) + PARAMS["v0"]
        np.testing.assert_allclose(ndc_x * 1600, u, atol=1e-6)
        np.testing.assert_allclose(ndc_y * 1296, v, atol=1e-6)

    def test_project_unproject_roundtrip(self):
        theta = np.deg2rad([0.0, 5.0, 20.0, 45.0, 70.0, 85.0])
        phi = np.deg2rad([0.0, 60.0, 120.0, 180.0, 240.0, 300.0])
        T, P = np.meshgrid(theta, phi)
        dx, dy, dz = _view_dirs(T, P)
        ndc_x, ndc_y = fl._fishpoly_project(dx, dy, dz, PARAMS)
        rx, ry, rz = fl._fishpoly_unproject(ndc_x, ndc_y, PARAMS)
        np.testing.assert_allclose(rx, dx, atol=1e-7)
        np.testing.assert_allclose(ry, dy, atol=1e-7)
        np.testing.assert_allclose(rz, dz, atol=1e-7)

    def test_skew_shifts_u(self):
        theta = np.deg2rad(40.0)
        phi = np.deg2rad(90.0)
        dx, dy, dz = _view_dirs(np.array([[theta]]), np.array([[phi]]))
        p0 = dict(PARAMS, A12=0.0)
        p5 = dict(PARAMS, A12=5.0)
        u0_, _ = fl._fishpoly_project(dx, dy, dz, p0)
        u5_, _ = fl._fishpoly_project(dx, dy, dz, p5)
        r = fl.fishpoly_r(theta, COEFFS)
        self.assertAlmostEqual((u5_[0, 0] - u0_[0, 0]) * 1600, 5.0 * r, places=6)

    def test_out_of_domain_sentinel(self):
        # 多项式在 ~124° 回折, 须用超过 r(120°) 的半径才能触发域外哨兵
        r_max = fl.fishpoly_r(np.deg2rad(120.0), COEFFS)
        r_px = PARAMS["A11"] * r_max * 1.05
        ndc_x = np.array([[(PARAMS["u0"] + r_px) / 1600]])
        ndc_y = np.array([[PARAMS["v0"] / 1296]])
        dx, dy, dz = fl._fishpoly_unproject(ndc_x, ndc_y, PARAMS)
        np.testing.assert_allclose([dx[0, 0], dy[0, 0], dz[0, 0]], [0, 0, 1], atol=1e-9)

    def test_backward_direction_projects_offscreen(self):
        ndc_x, ndc_y = fl._fishpoly_project(
            np.array([0.0]), np.array([0.0]), np.array([1.0]), PARAMS)
        self.assertFalse(0.0 <= ndc_x[0] <= 1.0 and 0.0 <= ndc_y[0] <= 1.0)

    def test_scale_invariance(self):
        theta = np.deg2rad([15.0, 50.0, 80.0])
        phi = np.deg2rad([30.0, 150.0, 270.0])
        T, P = np.meshgrid(theta, phi)
        dx, dy, dz = _view_dirs(T, P)
        nx, ny = fl._fishpoly_project(dx, dy, dz, PARAMS)
        s = 0.5
        scaled = dict(PARAMS, A11=PARAMS["A11"] * s, A12=PARAMS["A12"] * s,
                      A22=PARAMS["A22"] * s, u0=PARAMS["u0"] * s, v0=PARAMS["v0"] * s,
                      width=800, height=648)
        sx, sy = fl._fishpoly_project(dx, dy, dz, scaled)
        np.testing.assert_allclose(sx, nx, atol=1e-9)
        np.testing.assert_allclose(sy, ny, atol=1e-9)


class LutConventionTest(unittest.TestCase):
    def test_texel_center_coordinates(self):
        np.testing.assert_allclose(fl.texel_center_coordinates(4),
                                   [0.125, 0.375, 0.625, 0.875])

    def test_octahedral_forward_at_center(self):
        dx, dy, dz = fl.octahedral_view_directions(9, 9)
        np.testing.assert_allclose([dx[4, 4], dy[4, 4], dz[4, 4]], [0, 0, -1], atol=1e-9)

    def test_octahedral_encode_decode_roundtrip(self):
        x = np.linspace(-0.9, 0.9, 7)
        y = np.linspace(-0.9, 0.9, 7)
        dx, dy, dz = fl._oct_to_unit_vector(x, y)
        ox, oy = fl._unit_vector_to_oct(dx, dy, dz)
        X, Y = np.meshgrid(x, y)
        np.testing.assert_allclose(ox, X, atol=1e-9)
        np.testing.assert_allclose(oy, Y, atol=1e-9)

    def test_generate_lut_textures_follow_contract(self):
        with tempfile.TemporaryDirectory() as tmp:
            dir_path, ndc_path = fl.generate_fishpoly_lut(INTRINSICS, tmp, 17, 17)
            d = _read_exr(dir_path)
            n = _read_exr(ndc_path)
            # direction: 全幅像素均在有效域内 → 单位向量且朝前 (−Z)
            norm = np.sqrt(d['R'] ** 2 + d['G'] ** 2 + d['B'] ** 2)
            np.testing.assert_allclose(norm, 1.0, atol=1e-5)
            self.assertTrue((d['B'] < 0).all())
            # 最接近光心的 texel 几乎沿光轴
            self.assertLess(d['B'][8, 8], -0.999)
            # position: 中心 texel = 前向光轴 → 光心 NDC (Z-flip 生效)
            self.assertAlmostEqual(float(n['R'][8, 8]), PARAMS["u0"] / 1600, places=5)
            self.assertAlmostEqual(float(n['G'][8, 8]), PARAMS["v0"] / 1296, places=5)
            meta = json.loads(Path(dir_path).parent.joinpath(
                f"fishpoly_meta_{Path(dir_path).stem.split('_')[-1]}.json").read_text())
            self.assertEqual(meta["tex_width"], 17)

    def test_generate_lut_sentinel_outside_domain(self):
        intr = dict(INTRINSICS, maxIncidentAngle=30)
        with tempfile.TemporaryDirectory() as tmp:
            dir_path, _ = fl.generate_fishpoly_lut(intr, tmp, 17, 17)
            d = _read_exr(dir_path)
            # 角像素远超 30° 有效域 → 哨兵 (0,0,+1)
            np.testing.assert_allclose([d['R'][0, 0], d['G'][0, 0], d['B'][0, 0]],
                                       [0, 0, 1], atol=1e-6)
            # 中心仍有效
            self.assertLess(d['B'][8, 8], 0)


if __name__ == "__main__":
    unittest.main()