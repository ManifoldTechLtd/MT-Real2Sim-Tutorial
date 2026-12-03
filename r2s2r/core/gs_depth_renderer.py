"""
gs_depth_renderer.py
GS 深度渲染器 — 从 USDZ (NuRec) 或 PLY 加载 Gaussian 模型, 异步渲染深度图.

数据源:
  - USDZ (首选): 直接从 USDZ zip 中提取 .nurec 文件, 解压得到完整 3DGS 参数
  - PLY (fallback): 从标准 3DGS PLY 文件加载

性能优化策略:
  1. 异步渲染: 单独 worker 线程执行 GS 渲染, 不阻塞 Isaac Sim 主循环
  2. 双缓冲: 主线程读取上一帧结果, worker 线程渲染当前帧
  3. 可配置帧率: 独立于仿真帧率 (推荐 5-10 Hz)
  4. GPU 驻留: Gaussian 数据常驻 GPU, 避免反复搬运
  5. 低分辨率: 深度图可以渲染为 RGB 的 1/4 分辨率

坐标系约定:
  - USDZ/PLY 数据在 metric 世界坐标系 (Z-up)
  - 相机位姿需从 USD 坐标系转换到 gsplat/OpenCV 坐标系
    USD camera:  X-right, Y-up,   -Z-forward
    gsplat/CV:   X-right, Y-down,  Z-forward
    转换: gsplat_c2w = usd_c2w @ diag(1, -1, -1, 1)
"""

import time
import threading
import numpy as np
import torch

from r2s2r.core.perf_timer import NULL_TIMER


# USD → gsplat 相机坐标系翻转矩阵
_FLIP = np.diag([1.0, -1.0, -1.0, 1.0]).astype(np.float32)


class GSDepthRenderer:
    """从 USDZ (NuRec) 或 PLY 加载 Gaussian 模型, 异步渲染深度图."""

    def __init__(self, source_path: str, sh_degree: int = 3, device: str = "cuda",
                 depth_scale: float = 0.25):
        """
        Args:
            source_path: USDZ 文件路径 (自动提取 NuRec) 或 PLY 文件路径
            sh_degree: SH 阶数 (默认 3)
            device: torch 设备
            depth_scale: 深度图相对于 RGB 的分辨率比例 (默认 0.25 = 1/4)
        """
        import torch

        self.device = device
        self.sh_degree = sh_degree
        self.depth_scale = depth_scale

        # 根据扩展名选择加载方式
        ext = source_path.rsplit('.', 1)[-1].lower()
        if ext in ('usdz', 'usdc', 'usda'):
            attrs = self._load_from_usdz(source_path, sh_degree)
        elif ext == 'ply':
            attrs = self._load_ply(source_path, sh_degree)
        else:
            raise ValueError(f"Unsupported file format: .{ext} (expected .usdz or .ply)")

        self.means = torch.from_numpy(attrs["means"]).to(device)          # (N, 3)
        self.quats = torch.from_numpy(attrs["quats"]).to(device)          # (N, 4) wxyz
        self.scales = torch.from_numpy(attrs["scales"]).to(device)        # (N, 3) log-space
        self.opacities = torch.from_numpy(attrs["opacities"]).to(device)  # (N,) logit-space
        self.colors = torch.from_numpy(attrs["colors"]).to(device)        # (N, K, 3)

        # 预计算 exp/sigmoid (避免每帧重复计算)
        self._scales_exp = torch.exp(self.scales)
        self._opacities_sig = torch.sigmoid(self.opacities)

        self.num_gaussians = len(self.means)
        self.perf_timer = NULL_TIMER

        # 异步渲染状态
        self._worker_thread = None
        self._running = False
        self._request_lock = threading.Lock()
        self._result_lock = threading.Lock()
        self._pending_request = None   # (usd_c2w, K, width, height)
        self._latest_result = None     # (depth_np, timestamp)
        self._render_event = threading.Event()

        print(f"  [GSDepth] 模型已加载: {self.num_gaussians} Gaussians, "
              f"SH degree {sh_degree}, depth_scale={depth_scale}, device={device}")

    @staticmethod
    def _load_from_usdz(path: str, max_sh_degree: int = 3) -> dict:
        """从 USDZ 文件中提取 NuRec 格式的 3DGS 参数.

        USDZ 是 zip 包, 内含 .nurec 文件 (gzip + msgpack),
        存储 positions, rotations, scales, densities, albedo, specular.
        """
        import gzip
        import zipfile
        import msgpack

        # 从 USDZ zip 中找到 .nurec 文件
        with zipfile.ZipFile(path, 'r') as zf:
            nurec_names = [n for n in zf.namelist() if n.endswith('.nurec')]
            if not nurec_names:
                raise FileNotFoundError(
                    f"No .nurec file found in USDZ: {path}. "
                    f"Contents: {zf.namelist()}")
            nurec_bytes = zf.read(nurec_names[0])

        # 解压 gzip → msgpack
        nurec_data = gzip.decompress(nurec_bytes)
        template = msgpack.unpackb(nurec_data, raw=False)
        state_dict = template["nre_data"]["state_dict"]

        # 提取 tensor 数据 (float16 bytes → float32 ndarray)
        def _get_tensor(key):
            raw = state_dict[key]
            shape = state_dict[key + ".shape"]
            return np.frombuffer(raw, dtype=np.float16).reshape(shape).astype(np.float32)

        prefix = ".gaussians_nodes.gaussians."
        positions = _get_tensor(prefix + "positions")    # (N, 3)
        rotations = _get_tensor(prefix + "rotations")    # (N, 4) wxyz
        scales = _get_tensor(prefix + "scales")          # (N, 3) log-space
        densities = _get_tensor(prefix + "densities")    # (N, 1) logit-space
        albedo = _get_tensor(prefix + "features_albedo")     # (N, 3) SH DC
        specular = _get_tensor(prefix + "features_specular") # (N, K*3) feature-major

        n = positions.shape[0]
        opacities = densities.ravel()  # (N,)

        # 组装 colors: (N, K, 3) where K = (sh_degree+1)^2
        K = (max_sh_degree + 1) ** 2
        colors = np.zeros((n, K, 3), dtype=np.float32)
        colors[:, 0, :] = albedo
        # specular is feature-major interleaved: (N, num_speculars*3)
        # → reshape to (N, num_speculars, 3)
        num_speculars = specular.shape[1] // 3 if specular.shape[1] > 0 else 0
        if num_speculars > 0:
            spec_reshaped = specular[:, :num_speculars * 3].reshape(n, num_speculars, 3)
            actual_higher = min(num_speculars, K - 1)
            colors[:, 1:1 + actual_higher, :] = spec_reshaped[:, :actual_higher, :]

        print(f"  [GSDepth] Loaded from USDZ: {path} ({n} Gaussians)")
        return {
            "means": positions,
            "quats": rotations,
            "scales": scales,
            "opacities": opacities,
            "colors": colors,
        }

    @staticmethod
    def _load_ply(path: str, max_sh_degree: int = 3) -> dict:
        """从标准 3DGS PLY 文件加载 Gaussian 参数 (fallback)."""
        from plyfile import PlyData

        plydata = PlyData.read(path)
        el = plydata.elements[0]
        n = el.count

        # Positions
        means = np.stack([el["x"], el["y"], el["z"]], axis=1).astype(np.float32)

        # Opacities (logit-space)
        opacities = el["opacity"].astype(np.float32)

        # Quaternions (wxyz)
        rot_names = sorted(
            [p.name for p in el.properties if p.name.startswith("rot_")],
            key=lambda x: int(x.split("_")[-1]),
        )
        quats = np.stack([el[r].astype(np.float32) for r in rot_names], axis=1)

        # Scales (log-space)
        scale_names = sorted(
            [p.name for p in el.properties if p.name.startswith("scale_")],
            key=lambda x: int(x.split("_")[-1]),
        )
        scales = np.stack([el[s].astype(np.float32) for s in scale_names], axis=1)

        # SH coefficients → (N, K, 3) where K = (max_sh_degree+1)^2
        K = (max_sh_degree + 1) ** 2
        sh0 = np.stack([el["f_dc_0"], el["f_dc_1"], el["f_dc_2"]], axis=1)

        extra_f_names = sorted(
            [p.name for p in el.properties if p.name.startswith("f_rest_")],
            key=lambda x: int(x.split("_")[-1]),
        )
        if len(extra_f_names) > 0:
            extra = np.zeros((n, len(extra_f_names)), dtype=np.float32)
            for idx, name in enumerate(extra_f_names):
                extra[:, idx] = el[name].astype(np.float32)
            num_coeffs_per_ch = len(extra_f_names) // 3
            extra = extra.reshape(n, 3, num_coeffs_per_ch).transpose(0, 2, 1)
        else:
            extra = np.zeros((n, 0, 3), dtype=np.float32)

        colors = np.zeros((n, K, 3), dtype=np.float32)
        colors[:, 0, :] = sh0
        actual_higher = min(extra.shape[1], K - 1)
        if actual_higher > 0:
            colors[:, 1:1 + actual_higher, :] = extra[:, :actual_higher, :]

        return {
            "means": means,
            "quats": quats,
            "scales": scales,
            "opacities": opacities,
            "colors": colors,
        }

    @staticmethod
    def compute_intrinsics(focal_length_mm: float, h_aperture_mm: float,
                           v_aperture_mm: float, width: int, height: int) -> np.ndarray:
        """从 USD 相机属性计算 3x3 内参矩阵 K."""
        fx = focal_length_mm / h_aperture_mm * width
        fy = focal_length_mm / v_aperture_mm * height
        cx = width / 2.0
        cy = height / 2.0
        return np.array([[fx, 0, cx],
                         [0, fy, cy],
                         [0,  0,  1]], dtype=np.float32)

    @staticmethod
    def usd_to_gsplat_c2w(usd_c2w: np.ndarray) -> np.ndarray:
        """将 USD 相机的 camera-to-world 矩阵转换为 gsplat/OpenCV 约定."""
        return (usd_c2w @ _FLIP).astype(np.float32)

    # ---- 同步渲染 (gsplat CUDA 光栅化) ----

    @torch.no_grad()
    def render_depth_sync(self, usd_c2w: np.ndarray, K: np.ndarray,
                          width: int, height: int) -> np.ndarray:
        """渲染 GS 深度图 (使用 gsplat CUDA 光栅化器).

        Args:
            usd_c2w: (4, 4) USD 相机 camera-to-world 矩阵
            K: (3, 3) 相机内参矩阵
            width, height: 渲染分辨率

        Returns:
            (H, W) float32 深度图 (米), 无效像素为 0
        """
        from gsplat.rendering import rasterization

        _t = self.perf_timer

        _ts = time.perf_counter()
        gsplat_c2w = self.usd_to_gsplat_c2w(usd_c2w)
        c2w_t = torch.from_numpy(gsplat_c2w).unsqueeze(0).to(self.device)
        K_t = torch.from_numpy(K).unsqueeze(0).to(self.device)
        viewmat = torch.linalg.inv(c2w_t)
        _t.record("gs.prepare", (time.perf_counter() - _ts) * 1000)

        _ts = time.perf_counter()
        renders, _, _ = rasterization(
            means=self.means,
            quats=self.quats,
            scales=self._scales_exp,
            opacities=self._opacities_sig,
            colors=self.colors,
            viewmats=viewmat,
            Ks=K_t,
            width=width,
            height=height,
            sh_degree=self.sh_degree,
            render_mode="ED",
        )
        _t.record("gs.rasterize", (time.perf_counter() - _ts) * 1000)

        # renders shape: (1, H, W, 1) — expected depth
        _ts = time.perf_counter()
        depth = renders[0, ..., 0].cpu().numpy()
        _t.record("gs.cpu_xfer", (time.perf_counter() - _ts) * 1000)

        return depth

    # ---- 异步渲染 (推荐, 不阻塞主循环) ----

    def start_async(self):
        """启动异步渲染 worker 线程."""
        if self._running:
            return
        self._running = True
        self._worker_thread = threading.Thread(
            target=self._render_worker, daemon=True, name="gs_depth_worker")
        self._worker_thread.start()
        print("  [GSDepth] 异步渲染 worker 已启动")

    def stop_async(self):
        """停止异步渲染 worker."""
        self._running = False
        self._render_event.set()
        if self._worker_thread:
            self._worker_thread.join(timeout=2.0)
            self._worker_thread = None

    def request_render(self, usd_c2w: np.ndarray, K: np.ndarray,
                       width: int, height: int):
        """提交渲染请求 (非阻塞, 覆盖式 — 只保留最新请求)."""
        with self._request_lock:
            self._pending_request = (
                usd_c2w.copy(), K.copy(), width, height)
        self._render_event.set()

    def get_latest_depth(self):
        """获取最新渲染结果 (非阻塞).

        Returns:
            (depth_np, timestamp) 或 None (无新结果)
            depth_np: (H, W) float32 米
        """
        with self._result_lock:
            result = self._latest_result
            self._latest_result = None
        return result

    def _render_worker(self):
        """Worker 线程: 等待请求, 执行渲染, 写入结果."""
        # 确保此线程使用独立 CUDA stream (避免与主线程争抢)
        stream = torch.cuda.Stream(device=self.device)

        while self._running:
            # 等待新请求 (带超时避免无法退出)
            self._render_event.wait(timeout=0.5)
            self._render_event.clear()

            if not self._running:
                break

            # 取出最新请求
            with self._request_lock:
                request = self._pending_request
                self._pending_request = None

            if request is None:
                continue

            usd_c2w, K, width, height = request

            try:
                t0 = time.perf_counter()
                with torch.cuda.stream(stream):
                    depth = self.render_depth_sync(usd_c2w, K, width, height)
                stream.synchronize()
                dt_ms = (time.perf_counter() - t0) * 1000

                with self._result_lock:
                    self._latest_result = (depth, time.time())
                    self._frame_count = getattr(self, '_frame_count', 0) + 1
                if self._frame_count <= 5 or self._frame_count % 50 == 0:
                    print(f"  [GSDepth] frame {self._frame_count}: "
                          f"{width}x{height}, {dt_ms:.1f}ms")
            except Exception as e:
                print(f"  [GSDepth] 渲染异常: {e}")
