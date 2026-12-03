"""
GS 深度图着色工具：减少 3DGS 加权平均深度导致的表面深度波动伪影。

3DGS 渲染深度时使用有效高斯球的加权平均深度，同一平面因颜色/纹理不同
会产生微小的深度不一致。本模块通过以下手段抑制可视化中的伪影：

  1. 双边滤波 — 平滑同表面深度波动，保留深度边缘
  2. 深度曲线映射 — log/sqrt 压缩近距离色差，避免逆深度放大近距离噪声
  3. 色阶量化 — 合并微小差异，减少彩色条纹
"""

import cv2
import numpy as np


def colorize_gs_depth(
    depth: np.ndarray,
    colormap: int = cv2.COLORMAP_TURBO,
    depth_curve: str = "sqrt",
    bilateral_d: int = 9,
    bilateral_sigma_depth: float = 0.30,
    bilateral_sigma_space: float = 15.0,
    quantize_levels: int = 256,
) -> np.ndarray:
    """将 GS 原始深度图转换为着色可视化图像。

    Args:
        depth: (H, W) float32 深度图（米），无效像素 ≤ 0
        colormap: OpenCV colormap ID (默认 COLORMAP_TURBO)
        depth_curve: 深度→颜色映射曲线
            "log"     — 对数深度，压缩近距离色差 (推荐)
            "sqrt"    — 平方根，更强压缩
            "linear"  — 线性，各距离等敏感
            "inverse" — 逆深度 1/d，放大近距离 (不推荐，会加重表面噪声)
        bilateral_d: 双边滤波核直径（像素），0=跳过滤波
        bilateral_sigma_depth: 深度域 sigma（米），
            控制多大的深度差被认为是"同一平面"，推荐 0.10~0.30
        bilateral_sigma_space: 空间域 sigma（像素），推荐 10~20
        quantize_levels: 量化色阶数（32~256），越少同平面越一致；
            0 或 >=256 = 不量化

    Returns:
        (H, W, 3) uint8 BGR 着色图
    """
    valid = depth > 0
    if not valid.any():
        return np.zeros((*depth.shape, 3), dtype=np.uint8)

    # ---- 1. 双边滤波 ----
    if bilateral_d > 0:
        d_work = depth.copy()
        d_max_raw = depth[valid].max()
        d_work[~valid] = d_max_raw          # 填充无效像素
        d_work = cv2.bilateralFilter(
            d_work, bilateral_d,
            bilateral_sigma_depth, bilateral_sigma_space,
        )
        d_work[~valid] = 0                  # 恢复无效标记
    else:
        d_work = depth

    # ---- 2. 深度曲线映射 → 归一化 [0, 1] ----
    vs = d_work[valid]
    mapped = np.zeros_like(d_work)

    if depth_curve == "log":
        mapped[valid] = np.log(vs)
    elif depth_curve == "sqrt":
        mapped[valid] = np.sqrt(vs)
    elif depth_curve == "inverse":
        mapped[valid] = 1.0 / vs
    else:  # "linear"
        mapped[valid] = vs

    mv = mapped[valid]
    v_min, v_max = mv.min(), mv.max()

    if v_max <= v_min:
        gray = np.full((*depth.shape, 3), 128, dtype=np.uint8)
        gray[~valid] = 0
        return gray

    norm = np.zeros_like(d_work)
    norm[valid] = (mv - v_min) / (v_max - v_min)

    # ---- 3. 量化 ----
    if 0 < quantize_levels < 256:
        L = quantize_levels - 1
        norm[valid] = np.round(norm[valid] * L) / L

    # ---- 4. 着色 ----
    u8 = (norm * 255).astype(np.uint8)
    colored = cv2.applyColorMap(u8, colormap)
    colored[~valid] = 0
    return colored
