"""
sensor_suite.py
传感器套件模块 - 通过内外参配置文件组合 Camera + LiDAR + IMU

迁移自 isaac_arm_sim/shared/sensor_suite.py, 更新 import 路径和日志位置.

用法:
    suite = SensorSuite(calibration_dir, parent_prim_path)
    suite.build(world)
    world.reset()
    suite.initialize()
    ...
    data = suite.get_data()
"""

import os
import logging
import tempfile
import numpy as np
import yaml
from r2s2r.core.observation import rigid_transform, decode_lidar_frame, decode_camera_frame, decode_lidar_gmo

# ---- Isaac 版本兼容导入 (5.1 legacy API -> 6.2 experimental API) ----
try:
    from isaacsim.sensors.camera import Camera as _Camera
except ImportError:
    from r2s2r.core.isaac_compat import Camera as _Camera

try:
    from isaacsim.sensors.rtx import LidarRtx as _LidarRtx
except ImportError:
    from r2s2r.core.isaac_compat import LidarRtx as _LidarRtx

try:
    from isaacsim.sensors.physics import IMUSensor as _IMUSensor
except ImportError:
    from r2s2r.core.isaac_compat import IMUSensor as _IMUSensor

try:
    from isaacsim.core.utils.stage import add_reference_to_stage as _add_reference_to_stage
    from isaacsim.core.utils.xforms import reset_and_set_xform_ops as _reset_and_set_xform_ops
except ImportError:
    from r2s2r.core.isaac_compat import add_reference_to_stage as _add_reference_to_stage
    from r2s2r.core.isaac_compat import reset_and_set_xform_ops as _reset_and_set_xform_ops

# 文件日志
_log_path = os.path.join(tempfile.gettempdir(), "sensor_suite_debug.log")
_log_path = os.path.abspath(_log_path)
_log = logging.getLogger("sensor_suite")
_log.setLevel(logging.DEBUG)
_log.propagate = False
_fh = logging.FileHandler(_log_path, mode="w")
_fh.setFormatter(logging.Formatter("%(asctime)s [%(levelname)s] %(message)s"))
_log.addHandler(_fh)


def _load_yaml(path: str) -> dict:
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _intrinsics_to_usd_camera_params(fx, fy, width, height):
    """
    从 pinhole 内参 (fx, fy, width, height) 反算 USD 相机的 focalLength 和 aperture.
    USD 相机约定:
        fx = focalLength / horizontalAperture * width
        fy = focalLength / verticalAperture * height
    固定 horizontalAperture = 20.955 mm (USD 默认值), 反算 focalLength.
    """
    h_aperture = 20.955  # mm, USD 默认
    focal_length = fx * h_aperture / width  # mm
    v_aperture = focal_length * height / fy  # mm
    return focal_length, h_aperture, v_aperture


def scale_pinhole_intrinsics(width, height, fx, fy, scale):
    """Scale rendered camera intrinsics for a lower-resolution render product."""
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError('camera render scale must be positive and finite')
    scaled_w = max(2, int(round(float(width) * scale)))
    scaled_h = max(2, int(round(float(height) * scale)))
    return scaled_w, scaled_h, float(fx) * scale, float(fy) * scale


def _set_or_create_attr(prim, attr_name, value, type_name):
    """设置或创建 USD prim 属性"""
    attr = prim.GetAttribute(attr_name)
    if not attr.IsValid():
        attr = prim.CreateAttribute(attr_name, type_name)
    attr.Set(value)


def create_lidar_writer(render_product, fov_az=None, fov_el=None):
    """Collect cloud, scan pose and simulation time in one render-product batch."""
    import omni.replicator.core as rep

    try:
        from isaacsim.sensors.experimental.rtx import parse_generic_model_output_data  # noqa: F401
        _gmo_available = True
    except (ImportError, ModuleNotFoundError):
        _gmo_available = False

    if _gmo_available:
        # Isaac Sim 6.2+: 官方推荐 GenericModelOutput, 绕开已废弃且对
        # odin1 solidState 零输出的 legacy IsaacCreateRTXLidarScanBuffer.
        class LidarWriter(rep.Writer):
            def __init__(self):
                self.annotators = [
                    rep.AnnotatorRegistry.get_annotator('GenericModelOutput'),
                    rep.AnnotatorRegistry.get_annotator('IsaacReadSimulationTime',
                        init_params={'resetOnStop': True}),
                ]
                self.latest = {}
                self.last_scan_ns = -1
                self._diag_writes = 0

            def write(self, data):
                try:
                    if self._diag_writes < 3:
                        self._diag_writes += 1
                        try:
                            obs = decode_lidar_gmo(data)
                            if obs and len(obs['point_cloud']):
                                import numpy as _np
                                pc = obs['point_cloud']
                                print(f"    [gmo-diag] lidar OK: pts={len(pc)}"
                                      f" min={_np.round(pc.min(0), 2).tolist()}"
                                      f" max={_np.round(pc.max(0), 2).tolist()}", flush=True)
                                self._diag_writes = 3
                        except Exception as _dg_err:  # noqa: BLE001 - diag only
                            print(f"    [gmo-diag] diag failed: {_dg_err}", flush=True)
                    observation = decode_lidar_gmo(data, fov_az=fov_az, fov_el=fov_el)
                    if observation and observation['scan_stamp_ns'] > self.last_scan_ns:
                        self.last_scan_ns = observation['scan_stamp_ns']
                        self.latest = observation
                except (ValueError, KeyError, TypeError) as error:
                    self.latest = {'error': str(error)}
    else:
        class LidarWriter(rep.Writer):
            def __init__(self):
                self.annotators = [
                    rep.AnnotatorRegistry.get_annotator('IsaacCreateRTXLidarScanBuffer',
                        init_params={'enablePerFrameOutput': True,
                                     'outputTimestamp': True, 'outputDistance': True}),
                    rep.AnnotatorRegistry.get_annotator('IsaacReadSimulationTime',
                        init_params={'resetOnStop': True}),
                ]
                self.latest = {}
                self.last_scan_ns = -1

            def write(self, data):
                try:
                    observation = decode_lidar_frame(data)
                    if observation and observation['scan_stamp_ns'] > self.last_scan_ns:
                        self.last_scan_ns = observation['scan_stamp_ns']
                        self.latest = observation
                except (ValueError, KeyError, TypeError) as error:
                    self.latest = {'error': str(error)}

    writer = LidarWriter()
    writer.attach([render_product])
    return writer


def create_camera_writer(render_product):
    """Cache only the latest frame-delivered RGB and simulation time."""
    import omni.replicator.core as rep

    class CameraWriter(rep.Writer):
        def __init__(self):
            self.annotators = [
                rep.AnnotatorRegistry.get_annotator('rgb', device='cpu'),
                rep.AnnotatorRegistry.get_annotator('IsaacReadSimulationTime',
                    init_params={'resetOnStop': True}),
            ]
            self.latest = {}

        def write(self, data):
            try:
                self.latest = decode_camera_frame(data)
            except (ValueError, KeyError, TypeError) as error:
                self.latest = {'error': str(error)}

    writer = CameraWriter()
    writer.attach([render_product])
    return writer


def create_camera_depth_writer(render_product, depth_mode="distance_to_camera"):
    """Cache only the latest depth frame (meters, float32) and its simulation stamp."""
    import omni.replicator.core as rep

    class CameraDepthWriter(rep.Writer):
        def __init__(self):
            self.annotators = [
                rep.AnnotatorRegistry.get_annotator(depth_mode, device='cpu'),
                rep.AnnotatorRegistry.get_annotator('IsaacReadSimulationTime',
                    init_params={'resetOnStop': True}),
            ]
            self.latest = {}

        def write(self, data):
            try:
                depth = data.get(depth_mode)
                if depth is None:
                    # 某些版本 annotator 输出键名不同, 记录键名便于诊断
                    self.latest = {'error': f"no {depth_mode}; keys={sorted(data.keys())}"}
                    return
                stamp = 0.0
                sim_time = data.get('IsaacReadSimulationTime')
                if isinstance(sim_time, dict):
                    stamp = float(sim_time.get('stamp', 0.0) or 0.0)
                elif sim_time is not None:
                    try:
                        stamp = float(sim_time)
                    except (TypeError, ValueError):
                        stamp = 0.0
                self.latest = {'depth': depth, 'depth_stamp': stamp}
            except (ValueError, KeyError, TypeError) as error:
                self.latest = {'error': str(error)}

    writer = CameraDepthWriter()
    writer.attach([render_product])
    return writer


class SensorSuite:
    """
    传感器套件: 从 calibration 目录读取外参 + 内参文件,
    在指定的 parent prim 下创建所有传感器.

    支持两种 extrinsics.yaml 格式:
      1. 分层格式 (新): 顶层 ref_imu 定义套件安装变换 T_body_rimu,
         sensors 中各传感器 extrinsics 为 T_rimu_sensor.
         USD 层级: parent_prim / sensor_suite (Xform, T_body_rimu) / {rimu, camera1, ...}
      2. 扁平格式 (旧): 所有传感器直接挂在 parent_prim 下, extrinsics 相对于 body.
    """

    def __init__(self, calibration_dir: str, parent_prim_path: str,
                 sim_z_offset: float = 0.0, camera_render_scale: float = 1.0,
                 camera_clip_near: float = 0.05, camera_clip_far: float = 1000.0,
                 camera_depth: bool = False, camera_depth_mode: str = "distance_to_camera"):
        """
        Args:
            calibration_dir: calibration/ 目录的绝对路径
            parent_prim_path: 传感器挂载的父 prim 路径 (如 "/World/Quadruped/body")
            sim_z_offset: (仅旧格式) 仿真中所有传感器统一 z 偏移 (米).
                          新格式不需要此参数, 偏移已包含在 mount_extrinsics 中.
            camera_render_scale: 相机渲染分辨率比例 (1.0=标定分辨率; 0.5=半分辨率).
            camera_clip_near/far: 相机裁剪距离; 默认 near=0.05 防止近地/机器人被 USD 默认 1m 裁掉.
        """
        self._calibration_dir = calibration_dir
        self._parent_prim_path = parent_prim_path
        self._camera_render_scale = float(camera_render_scale)
        self._camera_clip_near = camera_clip_near
        self._camera_clip_far = camera_clip_far

        # 读取外参配置
        ext_path = os.path.join(calibration_dir, "extrinsics.yaml")
        self._ext_cfg = _load_yaml(ext_path)

        # 传感器实例字典
        self._sensors = {}
        self._lidar_writers = {}
        self._camera_writers = {}
        self._camera_render_products = {}
        self._camera_intrinsics = {}
        self._camera_depth = bool(camera_depth)
        self._camera_depth_mode = str(camera_depth_mode)
        self._camera_depth_writers = {}
        # 传感器配置字典 (解析后)
        self._sensor_configs = {}

        # 检测格式: ref_imu 顶层键 → 新分层格式
        self._use_rimu = "ref_imu" in self._ext_cfg
        self._ref_imu_name = None       # rimu 的传感器名称 (e.g. "imu_center")
        self._suite_prim_path = None    # sensor_suite Xform 的 prim 路径

        if self._use_rimu:
            self._parse_rimu_format()
        else:
            self._parse_legacy_format(sim_z_offset)

    def _parse_rimu_format(self):
        """解析分层格式: ref_imu + sensors (T_rimu_sensor)"""
        rimu_cfg = self._ext_cfg["ref_imu"]
        self._ref_imu_name = rimu_cfg["name"]

        # T_body_rimu: 套件安装变换
        mount_ext = rimu_cfg.get("mount_extrinsics", {})
        self._mount_translation = np.array(
            mount_ext.get("translation", [0, 0, 0]), dtype=np.float64)
        self._mount_rotation = np.array(
            mount_ext.get("rotation", [1, 0, 0, 0]), dtype=np.float64)

        # ref_imu 自身: identity 变换 (它就是参考系原点)
        rimu_name = self._ref_imu_name
        self._sensor_configs[rimu_name] = {
            "type": "imu",
            "translation": np.zeros(3, dtype=np.float64),
            "rotation": np.array([1, 0, 0, 0], dtype=np.float64),
            "intrinsics": {},
            "raw_cfg": rimu_cfg,  # 含 frequency 等参数
        }

        # 其余传感器: T_rimu_sensor
        for name, cfg in self._ext_cfg.get("sensors", {}).items():
            sensor_type = cfg["type"]
            extrinsics = cfg.get("extrinsics", {})
            translation = np.array(
                extrinsics.get("translation", [0, 0, 0]), dtype=np.float64)
            rotation = np.array(
                extrinsics.get("rotation", [1, 0, 0, 0]), dtype=np.float64)

            intrinsics = self._load_intrinsics(cfg)

            self._sensor_configs[name] = {
                "type": sensor_type,
                "translation": translation,
                "rotation": rotation,  # wxyz
                "intrinsics": intrinsics,
                "raw_cfg": cfg,
            }

        _log.info("分层格式: ref_imu='%s', mount_t=%s, mount_r=%s, sensors=%s",
                  rimu_name, self._mount_translation.tolist(),
                  self._mount_rotation.tolist(),
                  [n for n in self._sensor_configs if n != rimu_name])

    def _parse_legacy_format(self, sim_z_offset: float):
        """解析旧扁平格式: 所有传感器相对于 body"""
        for name, cfg in self._ext_cfg.get("sensors", {}).items():
            sensor_type = cfg["type"]
            extrinsics = cfg.get("extrinsics", {})
            translation = np.array(
                extrinsics.get("translation", [0, 0, 0]), dtype=np.float64)
            translation[2] += sim_z_offset  # 仿真 z 偏移 (统一上移)
            rotation = np.array(
                extrinsics.get("rotation", [1, 0, 0, 0]), dtype=np.float64)

            intrinsics = self._load_intrinsics(cfg)

            self._sensor_configs[name] = {
                "type": sensor_type,
                "translation": translation,
                "rotation": rotation,  # wxyz
                "intrinsics": intrinsics,
                "raw_cfg": cfg,
            }

    def _load_intrinsics(self, cfg: dict) -> dict:
        """读取内参文件 (如果有)"""
        intrinsics = {}
        intrinsics_file = cfg.get("intrinsics_file")
        if intrinsics_file:
            int_path = os.path.join(self._calibration_dir, intrinsics_file)
            if os.path.isfile(int_path):
                intrinsics = _load_yaml(int_path)
            else:
                print(f"  警告: 内参文件不存在: {int_path}")
        return intrinsics

    @property
    def ref_imu_name(self) -> str | None:
        """返回 ref_imu 的传感器名称, 旧格式返回 None"""
        return self._ref_imu_name

    @property
    def _sensor_parent_path(self) -> str:
        """传感器 prim 的父路径: 新格式为 sensor_suite Xform, 旧格式为 parent_prim_path"""
        if self._use_rimu and self._suite_prim_path:
            return self._suite_prim_path
        return self._parent_prim_path

    def build(self, world):
        """
        根据配置在 world 中创建所有传感器 prim.
        必须在 world.reset() 之前调用.
        """
        print("  [SensorSuite] 开始创建传感器...")
        _log.info("=== build() 开始, configs: %s", list(self._sensor_configs.keys()))

        if self._use_rimu:
            self._build_rimu_xform()

        for name, cfg in self._sensor_configs.items():
            if not cfg["raw_cfg"].get("enabled", True):
                print(f"  [SensorSuite] 已禁用: {name}")
                continue
            sensor_type = cfg["type"]
            _log.info("创建 sensor: name=%s, type=%s, translation=%s, rotation=%s",
                      name, sensor_type, cfg["translation"], cfg["rotation"])
            try:
                if sensor_type == "camera":
                    self._sensors[name] = self._create_camera(world, name, cfg)
                elif sensor_type == "lidar":
                    self._sensors[name] = self._create_lidar(world, name, cfg)
                elif sensor_type == "imu":
                    self._sensors[name] = self._create_imu(world, name, cfg)
                else:
                    print(f"  警告: 未知传感器类型 '{sensor_type}' (sensor: {name})")
                _log.info("  -> 创建成功: %s = %s", name, self._sensors.get(name))
            except Exception as e:
                _log.error("  -> 创建失败: %s: %s", name, e, exc_info=True)
                print(f"  错误: 创建 {name} 失败: {e}")
        print(f"  [SensorSuite] 共创建 {len(self._sensors)} 个传感器")
        _log.info("=== build() 完成, sensors: %s", list(self._sensors.keys()))

    def _build_rimu_xform(self):
        """创建 sensor_suite Xform prim, 承载 T_body_rimu 安装变换."""
        from pxr import UsdGeom, Gf
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        self._suite_prim_path = f"{self._parent_prim_path}/sensor_suite"
        xform = UsdGeom.Xform.Define(stage, self._suite_prim_path)

        # 设置 T_body_rimu 变换
        t = self._mount_translation
        q = self._mount_rotation  # wxyz
        xform.AddTranslateOp().Set(Gf.Vec3d(float(t[0]), float(t[1]), float(t[2])))
        xform.AddOrientOp().Set(Gf.Quatf(float(q[0]), float(q[1]), float(q[2]), float(q[3])))

        _log.info("创建 sensor_suite Xform: %s, T_body_rimu: t=%s, q=%s",
                  self._suite_prim_path, t.tolist(), q.tolist())
        print(f"  [SensorSuite] Xform '{self._suite_prim_path}' "
              f"T_body_rimu: t={t.tolist()}, q={q.tolist()}")

    def initialize(self):
        """
        初始化所有传感器. 必须在 world.reset() 之后调用.
        """
        for name, sensor in self._sensors.items():
            sensor_type = self._sensor_configs[name]["type"]
            _log.info("initialize: %s (%s)", name, sensor_type)
            if sensor_type == "camera":
                import omni.replicator.core as rep

                if name in self._camera_writers:
                    self._camera_writers.pop(name).detach()
                if name in self._camera_render_products:
                    self._camera_render_products.pop(name).destroy()
                render_product = rep.create.render_product(
                    sensor.prim_path, sensor.get_resolution(), force_new=True)
                self._camera_render_products[name] = render_product
                self._camera_writers[name] = create_camera_writer(render_product)
                if self._camera_depth:
                    if name in self._camera_depth_writers:
                        self._camera_depth_writers.pop(name).detach()
                    self._camera_depth_writers[name] = create_camera_depth_writer(render_product, self._camera_depth_mode)
            else:
                sensor.initialize()
            print(f"  [SensorSuite] 已初始化: {name} ({sensor_type})")

            if sensor_type == "lidar":
                if name in self._lidar_writers:
                    self._lidar_writers[name].detach()
                self._lidar_writers[name] = create_lidar_writer(sensor.get_render_product_path(),
                                                fov_az=getattr(self, "_lidar_fov", (None, None))[0],
                                                fov_el=getattr(self, "_lidar_fov", (None, None))[1])

    def close(self):
        """Detach owned writers before destroying owned camera render products."""
        for writers in (self._camera_writers, self._camera_depth_writers,
                        self._lidar_writers):
            for writer in writers.values():
                writer.detach()
            writers.clear()
        for render_product in self._camera_render_products.values():
            render_product.destroy()
        self._camera_render_products.clear()

    def get_data(self) -> dict:
        """
        获取所有传感器的当前帧数据.

        Returns:
            dict: {sensor_name: data_dict}
                camera data_dict: {"rgb": ndarray, "measurement_stamp": float}
                lidar data_dict:  {"point_cloud": ndarray(N,3), "intensities": ndarray(N,)}
                imu data_dict:    {"lin_acc": ndarray(3,), "ang_vel": ndarray(3,), "orientation": ndarray(4,)}
        """
        result = {}
        for name, sensor in self._sensors.items():
            sensor_type = self._sensor_configs[name]["type"]
            try:
                if sensor_type == "camera":
                    data = dict(self._camera_writers[name].latest)
                    depth_writer = self._camera_depth_writers.get(name)
                    if depth_writer is not None and depth_writer.latest:
                        data.update(depth_writer.latest)
                    result[name] = data
                elif sensor_type == "lidar":
                    result[name] = self._lidar_writers[name].latest
                elif sensor_type == "imu":
                    result[name] = self._get_imu_data(sensor)
            except Exception as e:
                result[name] = {"error": str(e)}
        return result

    def sensor_to_body(self, name):
        """Return the composed sensor extrinsics used by the USD hierarchy."""
        config = self._sensor_configs[name]
        transform = rigid_transform(config['translation'], config['rotation'])
        if self._use_rimu:
            transform = rigid_transform(self._mount_translation, self._mount_rotation) @ transform
        return transform

    def camera_intrinsics(self, name):
        """Rendered pinhole intrinsics for projection; None when not modellable."""
        return self._camera_intrinsics.get(name)

    def get_data_by_type(self, sensor_type: str) -> dict:
        """
        只获取指定类型传感器的数据 (避免不必要的 GPU readback).

        Args:
            sensor_type: "camera", "lidar", 或 "imu"

        Returns:
            dict: {sensor_name: data_dict}
        """
        result = {}
        for name, sensor in self._sensors.items():
            if self._sensor_configs[name]["type"] != sensor_type:
                continue
            try:
                if sensor_type == "camera":
                    data = dict(self._camera_writers[name].latest)
                    depth_writer = self._camera_depth_writers.get(name)
                    if depth_writer is not None and depth_writer.latest:
                        data.update(depth_writer.latest)
                    result[name] = data
                elif sensor_type == "lidar":
                    result[name] = self._lidar_writers[name].latest
                elif sensor_type == "imu":
                    result[name] = self._get_imu_data(sensor)
            except Exception as e:
                result[name] = {"error": str(e)}
        return result

    def get_sensor(self, name: str):
        """获取指定名称的传感器实例"""
        return self._sensors.get(name)

    def get_sensor_names(self) -> list:
        """获取所有传感器名称"""
        return list(self._sensors.keys())

    def get_sensors_by_type(self, sensor_type: str) -> dict:
        """获取指定类型的所有传感器"""
        return {
            name: sensor
            for name, sensor in self._sensors.items()
            if self._sensor_configs[name]["type"] == sensor_type
        }

    def sync_transforms(self):
        """No-op: 保留接口兼容性."""
        pass

    # ---- 内部创建方法 ----

    def _create_camera(self, world, name: str, cfg: dict):
        """创建 Camera 传感器 (支持 pinhole 和 fishpoly 模型)"""
        intrinsics = cfg["intrinsics"]
        model = intrinsics.get("model", "pinhole")

        if model == "fishpoly":
            camera = self._create_camera_fishpoly(world, name, cfg)
        else:
            camera = self._create_camera_pinhole(world, name, cfg)
        self._apply_camera_clipping(camera, name)
        return camera

    def _apply_camera_clipping(self, camera, name):
        try:
            before = camera.get_clipping_range()
        except Exception as error:  # noqa: BLE001 - diagnostic for Isaac builds
            before = ('unavailable', str(error))
        print(f"    Camera '{name}' clipping before: {before}")
        if self._camera_clip_near is None and self._camera_clip_far is None:
            return
        near = self._camera_clip_near if self._camera_clip_near is not None else before[0]
        far = self._camera_clip_far if self._camera_clip_far is not None else before[1]
        camera.set_clipping_range(float(near), float(far))
        try:
            after = camera.get_clipping_range()
        except Exception as error:  # noqa: BLE001
            after = ('unavailable', str(error))
        print(f"    Camera '{name}' clipping after: {after}")

    def _create_camera_pinhole(self, world, name: str, cfg: dict):
        """创建 Pinhole 相机"""
        intrinsics = cfg["intrinsics"]
        width = intrinsics.get("width", intrinsics.get("image_width", 640))
        height = intrinsics.get("height", intrinsics.get("image_height", 480))
        fx = intrinsics.get("fx", intrinsics.get("A11", 320.0))
        fy = intrinsics.get("fy", intrinsics.get("A22", 320.0))
        width, height, fx, fy = scale_pinhole_intrinsics(
            width, height, fx, fy, self._camera_render_scale)

        focal_length, h_aperture, v_aperture = _intrinsics_to_usd_camera_params(
            fx, fy, width, height
        )

        prim_path = f"{self._sensor_parent_path}/{name}"
        camera = _Camera(
            prim_path=prim_path,
            name=name,
            resolution=(width, height),
            translation=cfg["translation"],
            orientation=cfg["rotation"],
        )

        camera.prim.GetAttribute("focalLength").Set(focal_length)
        camera.prim.GetAttribute("horizontalAperture").Set(h_aperture)
        camera.prim.GetAttribute("verticalAperture").Set(v_aperture)

        # 实际渲染的针孔投影：主点固定在图像中心 (USD 相机语义)
        self._camera_intrinsics[name] = {
            'model': 'pinhole',
            'fx': float(focal_length / h_aperture * width),
            'fy': float(focal_length / v_aperture * height),
            'width': int(width),
            'height': int(height),
            'cx': float(width) * 0.5,
            'cy': float(height) * 0.5,
        }

        print(f"    Camera '{name}' [pinhole]: {width}x{height}, fl={focal_length:.2f}mm, "
              f"pos={cfg['translation'].tolist()}")
        return camera

    def _create_camera_fishpoly(self, world, name: str, cfg: dict):
        """创建 FishPoly 鱼眼相机

        使用 Isaac Sim 5.1 新 OmniLensDistortionFthetaAPI (camera.set_ftheta_properties).

        ftheta 模型: θ(r) = k0 + k1·r + k2·r² + k3·r³ + k4·r⁴
        其中 r 是像素半径 (从光心), θ 是入射角.

        为避免中心畸变突变, 使用约束最小二乘拟合强制 k0=0:
            θ(r) = k1·r + k2·r² + k3·r³ + k4·r⁴
        """
        import math

        intrinsics = cfg["intrinsics"]
        width = intrinsics.get("image_width", 1600)
        height = intrinsics.get("image_height", 1296)
        A11 = intrinsics["A11"]
        A12 = intrinsics.get("A12", 0.0)
        A22 = intrinsics["A22"]
        u0 = intrinsics["u0"]
        v0 = intrinsics["v0"]
        scale = self._camera_render_scale
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError('camera render scale must be positive and finite')
        if abs(scale - 1.0) > 1e-6:
            width = max(2, int(round(width * scale)))
            height = max(2, int(round(height * scale)))
            A11 *= scale
            A12 *= scale
            A22 *= scale
            u0 *= scale
            v0 *= scale
        if intrinsics.get("projection", "ftheta") == "lut":
            raise ValueError(
                "projection: lut 不可用: Isaac 5.1 RTX 渲染器对 OmniLensDistortionLutAPI "
                "静默回退 pinhole (实测)。请使用 projection: ftheta。")
        max_angle_deg = intrinsics.get("maxIncidentAngle", 120)
        max_fov = max_angle_deg * 2.0  # 单侧→全角

        # 用 A11 作为等效焦距; 强制 v_aperture 匹配像素宽高比 (避免 Isaac Sim 警告)
        h_aperture = 20.955  # mm, USD 默认
        focal_length = A11 * h_aperture / width
        v_aperture = h_aperture * height / width  # square pixels

        prim_path = f"{self._sensor_parent_path}/{name}"
        camera = _Camera(
            prim_path=prim_path,
            name=name,
            resolution=(width, height),
            translation=cfg["translation"],
            orientation=cfg["rotation"],
        )

        prim = camera.prim
        prim.GetAttribute("focalLength").Set(focal_length)
        prim.GetAttribute("horizontalAperture").Set(h_aperture)
        prim.GetAttribute("verticalAperture").Set(v_aperture)

        # ---- ftheta 逆多项式: 按传感器实际视场域拟合 (亚像素误差) ----
        # ftheta 为径向模型, 忽略 A12 skew (|A12|·r_max < 1px, 可忽略)
        from r2s2r.core.fishpoly_lut import fit_ftheta_inverse
        coeffs = tuple(intrinsics.get(f"k{j}", 0.0) for j in range(2, 8))
        corner_radius = max(np.hypot(cx - u0, cy - v0)
                            for cx in (0, width) for cy in (0, height))
        fit_coeffs, fit_err_max = fit_ftheta_inverse(coeffs, A11, corner_radius)
        c_k0, c_k1, c_k2, c_k3, c_k4 = fit_coeffs
        _log.info("ftheta constrained fit (k0=0): k1=%.6e, k2=%.6e, k3=%.6e, k4=%.6e",
                  c_k1, c_k2, c_k3, c_k4)
        _log.info("ftheta fit error in sensor domain: max=%.4e rad (%.4f°)",
                  fit_err_max, math.degrees(fit_err_max))

        # ---- 使用新 ftheta API ----
        camera.set_ftheta_properties(
            nominal_width=float(width),
            nominal_height=float(height),
            optical_center=(float(u0), float(v0)),
            max_fov=float(max_fov),
            distortion_coefficients=[c_k0, c_k1, c_k2, c_k3, c_k4],
        )

        # 诊断输出到文件
        diag_lines = [
            f"=== FishPoly Camera Diagnostic (ftheta API, k0=0) ===",
            f"camera name: {name}",
            f"prim_path: {prim_path}",
            f"resolution: {width}x{height}",
            f"A11={A11}, A22={A22}, u0={u0}, v0={v0}",
            f"maxIncidentAngle: {max_angle_deg}°, maxFov: {max_fov}°",
            f"focal_length: {focal_length}",
            f"h_aperture: {h_aperture}, v_aperture: {v_aperture}",
            f"",
            f"--- ftheta Coefficients (constrained k0=0) ---",
            f"k0={c_k0:.10e} (forced 0)",
            f"k1={c_k1:.10e}",
            f"k2={c_k2:.10e}",
            f"k3={c_k3:.10e}",
            f"k4={c_k4:.10e}",
            f"fit_err_max={math.degrees(fit_err_max):.4f}°",
            f"",
            f"--- All Prim Attributes ---",
        ]
        for attr in prim.GetAttributes():
            diag_lines.append(f"  {attr.GetName()} = {attr.Get()}")

        import tempfile
        diag_dir = os.path.join(tempfile.gettempdir(), "fishpoly_diag")
        os.makedirs(diag_dir, exist_ok=True)
        diag_path = os.path.join(diag_dir, "fishpoly_diag.txt")
        with open(diag_path, "w") as f:
            f.write("\n".join(diag_lines))
        print(f"    [diag] 诊断已写入: {diag_path}")

        print(f"    Camera '{name}' [fishpoly/ftheta]: {width}x{height}, "
              f"A11={A11:.1f}, A22={A22:.1f}, u0={u0:.1f}, v0={v0:.1f}")
        print(f"    Projection: ftheta (k0=0), maxFov={max_fov:.0f}°")
        print(f"    θ(r): k1={c_k1:.6e}, k2={c_k2:.6e}, k3={c_k3:.6e}, k4={c_k4:.6e}")

        return camera

    def _create_lidar(self, world, name: str, cfg: dict):
        """创建并配置一个 RTX LiDAR 传感器.

        支持三种 config 来源:
          1. 内置配置名: config_name: "ZVISION_ML30S"
          2. 自定义 JSON/USD 文件: config_name: "lidar_configs/My_Lidar.json"
          3. 内联参数自动生成: config_name: "auto" (暂未迁移)
        """
        self._lidar_fov = (None, None)
        intrinsics = cfg["intrinsics"]
        model = intrinsics.get("model", "rtx_lidar")

        if model == "rtx_lidar":
            config_name = intrinsics.get("config_name", "Example_Rotary")
        else:
            print(f"    警告: LiDAR model '{model}' 暂不支持, 回退到 Example_Rotary")
            config_name = "Example_Rotary"

        prim_path = f"{self._sensor_parent_path}/{name}"

        # 自定义 JSON/USD 文件 → 通过 USD reference 加载
        if config_name.endswith(".json"):
            usd_path = self._resolve_custom_lidar_usd(config_name)
            use_qt64 = False
            if usd_path and any(k in os.path.basename(usd_path).lower() for k in ('odin1', 'mlxs', 'raster', 'scatter')):
                try:
                    from isaacsim.sensors.experimental.rtx import parse_generic_model_output_data  # noqa: F401
                    use_qt64 = True
                except (ImportError, ModuleNotFoundError):
                    use_qt64 = False
            if use_qt64:
                # 6.2: 5.1 导出的 odin1 固态 USD 87,242 射线全部零命中;
                # 回退内置 Hesai_QT64 (垂直 [-52,+52]° 覆盖 odin1 ±45°, 10Hz),
                # 由 decode_lidar_gmo 按 az±60°/el±45° 裁剪出 odin1 120°x90° 视场.
                lidar = _LidarRtx(
                    prim_path=prim_path, name=name,
                    translation=cfg["translation"],
                    orientation=cfg["rotation"],
                    config_file_name="Hesai_QT64",
                )
                self._lidar_fov = ((-60.0, 60.0), (-45.0, 45.0))
                print(f"    LiDAR '{name}': 6.2 回退 Hesai_QT64 + Odin1 FOV 裁剪 "
                      f"az±60°/el±45°, pos={cfg['translation'].tolist()}")
            elif usd_path:
                lidar = self._create_lidar_from_usd(
                    usd_path, prim_path, name, cfg)
                print(f"    LiDAR '{name}': custom USD={usd_path}, "
                      f"pos={cfg['translation'].tolist()}")
            else:
                print(f"    警告: 找不到 USD, 回退到 Example_Rotary")
                lidar = _LidarRtx(
                    prim_path=prim_path, name=name,
                    translation=cfg["translation"],
                    orientation=cfg["rotation"],
                    config_file_name="Example_Rotary",
                )
        else:
            # 内置配置名 → 走官方 LidarRtx 流程
            lidar = _LidarRtx(
                prim_path=prim_path, name=name,
                translation=cfg["translation"],
                orientation=cfg["rotation"],
                config_file_name=config_name,
            )
            print(f"    LiDAR '{name}': config={config_name}, "
                  f"pos={cfg['translation'].tolist()}")

        attr_overrides = dict(intrinsics.get("attr_overrides") or {})
        # SENSOR + NONCOMPENSATED: odin1 固态同时激发(fireTimeNs=0)无需运动补偿;
        # 6.2 legacy scan buffer 的 WORLD/COMPENSATED 路径会把无效槽位零向量
        # 变换到传感器原点且 xyz/distance 错位(点云坍缩 bug), SENSOR 系输出已实测正确.
        attr_overrides.update({
            "outputFrameOfReference": "SENSOR",
            "outputMotionCompensationState": "NONCOMPENSATED",
            "skipDroppingInvalidPoints": False,
        })
        self._apply_attr_overrides(prim_path, attr_overrides)

        self._dump_lidar_prim_attrs(prim_path)

        return lidar

    def _resolve_custom_lidar_usd(self, json_path: str) -> str | None:
        """解析自定义 JSON 路径, 查找对应的 .usd 文件."""
        print(f"    [LiDAR Debug] 输入 config_name: {json_path}")
        print(f"    [LiDAR Debug] calibration_dir: {self._calibration_dir}")
        if not os.path.isabs(json_path):
            # calibration_dir is .../configs/calibration/pinhole/, need to go up 2 levels to reach configs/
            calibration_parent = os.path.dirname(self._calibration_dir)  # .../calibration
            configs_dir = os.path.dirname(calibration_parent)              # .../configs
            project_root = os.path.dirname(configs_dir)                     # .../r2s2r
            workspace_root = os.path.dirname(project_root)                # .../isaac_real2sim2real_go2
            print(f"    [LiDAR Debug] 搜索目录: configs_dir={configs_dir}")
            print(f"    [LiDAR Debug] 搜索目录: project_root={project_root}")
            print(f"    [LiDAR Debug] 搜索目录: workspace_root={workspace_root}")
            for root in [configs_dir, project_root, workspace_root]:
                candidate = os.path.join(root, json_path)
                print(f"    [LiDAR Debug] 检查: {candidate} -> 存在: {os.path.isfile(candidate)}")
                if os.path.isfile(candidate):
                    json_path = candidate
                    print(f"    [LiDAR Debug] 找到 JSON: {json_path}")
                    break
            else:
                json_path = os.path.join(configs_dir, json_path)
                print(f"    [LiDAR Debug] 未找到，默认使用: {json_path}")
        json_path = os.path.abspath(json_path)
        print(f"    [LiDAR Debug] 最终 JSON 绝对路径: {json_path}")

        stem = os.path.splitext(os.path.basename(json_path))[0]
        json_dir = os.path.dirname(json_path)

        candidates = [
            os.path.join(json_dir, f"{stem}.usd"),
            os.path.join(json_dir, f"{stem}.usda"),
            os.path.join(os.path.dirname(json_dir), "usd", f"{stem}.usd"),
            os.path.join(os.path.dirname(json_dir), "usd", f"{stem}.usda"),
        ]
        for p in candidates:
            if os.path.isfile(p):
                print(f"    自定义 LiDAR USD: {p}")
                return p

        print(f"    警告: 找不到对应的 USD 文件, 已搜索: {candidates}")
        return None

    @staticmethod
    def _create_lidar_from_usd(
        usd_path: str, prim_path: str, name: str, cfg: dict,
    ):
        """从自定义 .usd 文件创建 OmniLidar prim 并包装为 LidarRtx."""
        from pxr import Gf
        import omni.usd

        _add_reference_to_stage(
            usd_path=usd_path, prim_path=prim_path, prim_type="OmniLidar")

        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(prim_path)
        t = cfg["translation"]
        q = cfg["rotation"]
        _reset_and_set_xform_ops(prim, Gf.Vec3d(float(t[0]), float(t[1]), float(t[2])),
            Gf.Quatd(float(q[0]), float(q[1]), float(q[2]), float(q[3])))

        # True: COMPENSATED + skip=True 是 6.2 中 odin1 稳定产出 GMO 数据的组合;
        # 无效点全部由 decode_lidar_gmo 用 flags & ElementFlags.VALID 过滤
        attr = prim.GetAttribute("omni:sensor:Core:skipDroppingInvalidPoints")
        if attr.IsValid():
            attr.Set(True)
            print(f"    [USD] skipDroppingInvalidPoints=True")

        lidar = _LidarRtx(prim_path=prim_path, name=name)
        return lidar

    @staticmethod
    def _apply_attr_overrides(prim_path: str, overrides: dict):
        """对 omni:sensor:Core:* 标量属性做最小修改."""
        import omni.usd
        from pxr import Usd

        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(prim_path)
        if not prim.IsValid():
            print(f"    [attr_overrides] prim {prim_path} 无效, 跳过")
            return

        if prim.GetTypeName() != "OmniLidar":
            for child in Usd.PrimRange(prim):
                if child.GetTypeName() == "OmniLidar":
                    prim = child
                    break

        for key, value in overrides.items():
            attr_name = f"omni:sensor:Core:{key}"
            attr = prim.GetAttribute(attr_name)
            if attr.IsValid():
                old_val = attr.Get()
                attr.Set(value)
                new_val = attr.Get()
                print(f"    [attr_overrides] {attr_name}: {old_val} → {new_val}")
                if key in ('outputFrameOfReference', 'outputMotionCompensationState') and new_val != value:
                    raise RuntimeError(f"Required lidar attribute {attr_name} did not accept {value}")
            else:
                if key in ('outputFrameOfReference', 'outputMotionCompensationState'):
                    raise RuntimeError(f"Required lidar attribute {attr_name} is missing")
                print(f"    [attr_overrides] {attr_name} 不存在, 跳过")

    @staticmethod
    def _dump_lidar_prim_attrs(prim_path: str):
        """诊断: 打印 OmniLidar prim 的关键属性."""
        from pxr import Usd
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(prim_path)
        if not prim.IsValid():
            print(f"    [LiDAR Diag] prim {prim_path} 无效")
            return

        target = prim
        if prim.GetTypeName() != "OmniLidar":
            for child in Usd.PrimRange(prim):
                if child.GetTypeName() == "OmniLidar":
                    target = child
                    break

        print(f"    [LiDAR Diag] prim={target.GetPath()}, type={target.GetTypeName()}")

        keywords = ["sensor", "model", "config", "return", "emitter",
                     "maxReturn", "profile", "scan", "lidar", "Lidar"]
        for attr in target.GetAttributes():
            name = attr.GetName()
            if any(kw.lower() in name.lower() for kw in keywords):
                try:
                    val = attr.Get()
                    val_str = str(val)
                    if len(val_str) > 120:
                        val_str = val_str[:120] + "..."
                    print(f"      {name} = {val_str}")
                except Exception:
                    print(f"      {name} = <error reading>")

    def _create_imu(self, world, name: str, cfg: dict):
        """创建 IMU 传感器"""
        raw_cfg = cfg["raw_cfg"]
        frequency = raw_cfg.get("frequency", 200)

        prim_path = f"{self._sensor_parent_path}/{name}"
        imu = _IMUSensor(
            prim_path=prim_path,
            name=name,
            frequency=frequency,
            translation=cfg["translation"],
            orientation=cfg["rotation"],
        )

        print(f"    IMU '{name}': freq={frequency}Hz, pos={cfg['translation'].tolist()}")
        return imu

    # ---- 内部数据获取方法 ----

    @staticmethod
    def _get_imu_data(imu) -> dict:
        """获取 IMU 的加速度、角速度、姿态数据"""
        cf = imu.get_current_frame()
        data = {}
        lin_acc = cf.get("lin_acc")
        if lin_acc is not None:
            data["lin_acc"] = np.array(lin_acc, dtype=np.float32).flatten()
        ang_vel = cf.get("ang_vel")
        if ang_vel is not None:
            data["ang_vel"] = np.array(ang_vel, dtype=np.float32).flatten()
        orientation = cf.get("orientation")
        if orientation is not None:
            data["orientation"] = np.array(orientation, dtype=np.float32).flatten()
        return data
