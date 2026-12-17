"""Validation and body filtering for synchronized RTX lidar observations."""
import math

import numpy as np


def rigid_transform(translation, quaternion):
    """Return a rigid transform from translation and a normalized wxyz quaternion."""
    q = np.asarray(quaternion, dtype=float)
    t = np.asarray(translation, dtype=float)
    if q.shape != (4,) or t.shape != (3,) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(t)):
        raise ValueError("invalid sensor extrinsics")
    norm = np.linalg.norm(q)
    if norm < 1e-9:
        raise ValueError("zero sensor quaternion")
    w, x, y, z = q / norm
    out = np.eye(4)
    out[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                   [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                   [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    out[:3, 3] = t
    return out


def filter_body_returns(points, lidar_to_world, lidar_to_body, size, margin=0.01,
                        body_shape="box", cylinder_radius=0.25, cylinder_offset=0.18):
    """Remove body returns using the scan pose, without clearing rays behind them."""
    body_to_world = lidar_to_world @ np.linalg.inv(lidar_to_body)
    local = (points - body_to_world[:3, 3]) @ body_to_world[:3, :3]
    if body_shape == "double_cylinder":
        dx = np.abs(local[:, 0]) - cylinder_offset
        inside = ((dx * dx + local[:, 1] ** 2 <= (cylinder_radius + margin) ** 2)
                  & (np.abs(local[:, 2]) <= size[2] * 0.5 + margin))
    elif body_shape == "box":
        inside = np.all(np.abs(local) <= np.asarray(size) * 0.5 + margin, axis=1)
    else:
        raise ValueError("unsupported body shape")
    return points[~inside]


def fresh_scan(observation, last_scan_ns, now, not_before, timeout=1.0):
    stamp = observation.get('measurement_stamp', float('nan'))
    return (math.isfinite(stamp) and not_before < stamp <= now
            and now-stamp <= timeout and observation.get('scan_stamp_ns', -1) > last_scan_ns)


def decode_camera_frame(frame):
    """Own the RGB pixels and capture time from one render-product batch."""
    rgb = np.asarray(frame['rgb'])
    if (rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] not in (3, 4)
            or rgb.shape[0] == 0 or rgb.shape[1] == 0):
        raise ValueError('invalid camera RGB array')
    stamp = float(frame['IsaacReadSimulationTime']['simulationTime'])
    if not math.isfinite(stamp) or stamp < 0:
        raise ValueError('invalid camera measurement time')
    return {'rgb': rgb[:, :, :3].copy(order='C'), 'measurement_stamp': stamp}


def fresh_camera_frame(observation, last_stamp, now, not_before, timeout=1.0):
    stamp = observation.get('measurement_stamp', float('nan'))
    return (math.isfinite(stamp) and not_before < stamp <= now
            and now - stamp <= timeout and stamp > last_stamp)


def decode_lidar_frame(frame):
    """Decode one render-product writer batch; do not infer times from polling.

    The selected solid-state profile fires together. Frames spanning more than
    1 ms are rejected because the local map uses a single ray origin.
    """
    scan = frame.get('IsaacCreateRTXLidarScanBuffer', {})
    points = np.asarray(scan.get('data', []), dtype=np.float32)
    if points.size == 0:
        return {}
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('invalid lidar point array')
    timestamps = np.asarray(scan.get('timestamp', []))
    distances = np.asarray(scan.get('distance', []))
    # Isaac 5.1's timestamp buffer need not contain one entry per XYZ return.
    # This simultaneous-fire profile needs only scan identity and time span;
    # never invent a per-point mapping by repeating or truncating timestamps.
    if (timestamps.ndim != 1 or timestamps.size == 0 or timestamps.dtype != np.dtype('uint64')
            or distances.shape != (len(points),)):
        raise ValueError('lidar requires uint64 scan timestamps and point-aligned distances')
    valid = np.all(np.isfinite(points), axis=1) & np.isfinite(distances) & (distances > 0.05)
    if not np.any(valid):
        return {}
    if np.any(timestamps == 0):
        raise ValueError('lidar scan contains zero timestamps')
    first, last = int(timestamps.min()), int(timestamps.max())
    if last - first > 1_000_000:
        raise ValueError('lidar frame spans more than 1 ms; per-ray origins required')
    pose = np.asarray(scan.get('info', {}).get('transform', []), dtype=float)
    if pose.size != 16:
        raise ValueError('missing scan measurement pose')
    pose = pose.reshape(4,4).T.copy()
    if (not np.all(np.isfinite(pose)) or not np.allclose(pose[3], [0,0,0,1], atol=1e-6)
            or not np.allclose(pose[:3,:3].T @ pose[:3,:3], np.eye(3), atol=1e-4)
            or np.linalg.det(pose[:3,:3]) < 0):
        raise ValueError('invalid scan measurement pose')
    stamp = float(frame['IsaacReadSimulationTime']['simulationTime'])
    if not math.isfinite(stamp) or stamp < 0:
        raise ValueError('invalid lidar measurement time')
    # SENSOR 局部系输出(见 sensor_suite attr_overrides): 用 scan pose 转世界系,
    # 下游 map 世界系契约不变.
    pts_valid = points[valid]
    pts_world = (pts_valid @ pose[:3, :3].T + pose[:3, 3]).astype(np.float32, copy=False)
    return {'point_cloud': pts_world, 'lidar_to_world': pose,
            'scan_stamp_ns': last, 'measurement_stamp': stamp}


def decode_lidar_gmo(frame, fov_az=None, fov_el=None, max_points=45000):
    """Decode a GenericModelOutput (GMO) RTX lidar batch (Isaac Sim 6.2+).

    GMO x/y/z are azimuth/elevation/range in SPHERICAL mode; converted to
    Cartesian sensor-frame here, then to world frame via frameEnd pose.
    """
    gmo_buf = frame.get('GenericModelOutput')
    if isinstance(gmo_buf, dict):
        gmo_buf = gmo_buf.get('data')
    if gmo_buf is None:
        return {}
    from isaacsim.sensors.experimental.rtx import parse_generic_model_output_data
    gmo = parse_generic_model_output_data(gmo_buf)
    if gmo.numElements == 0:
        return {}
    x = np.asarray(gmo.x, dtype=np.float32)
    y = np.asarray(gmo.y, dtype=np.float32)
    z = np.asarray(gmo.z, dtype=np.float32)
    valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    flags = getattr(gmo, 'flags', None)
    if flags is not None and len(flags) == gmo.numElements:
        valid &= (np.asarray(flags) & 64) != 0  # ElementFlags.VALID
    spherical = str(gmo.elementsCoordsType).endswith('SPHERICAL')
    if spherical and str(gmo.frameOfReference).endswith('SENSOR') and (fov_az or fov_el):
        # odin1 120°x90° 视场裁剪: az 归一化到 [-180,180] 后按范围过滤
        az_deg = (x + 180.0) % 360.0 - 180.0
        if fov_az:
            valid &= (az_deg >= fov_az[0]) & (az_deg <= fov_az[1])
        if fov_el:
            valid &= (y >= fov_el[0]) & (y <= fov_el[1])
    if spherical:
        az = np.deg2rad(x[valid])
        el = np.deg2rad(y[valid])
        r = z[valid]
        rxy = r * np.cos(el)
        pts = np.stack([rxy * np.cos(az), rxy * np.sin(az), r * np.sin(el)],
                       axis=1).astype(np.float32)
    else:
        pts = np.stack([x[valid], y[valid], z[valid]], axis=1).astype(np.float32)
    if len(pts) == 0:
        return {}
    # FrameAtTime.orientation 实测为 (x, y, z, w): 静止机器人近单位旋转时
    # ori=[0.0136, 0.0113, -0.0035, 0.9998], 标量 w 在第 4 位
    pos = np.asarray(gmo.frameEnd.posM, dtype=float)
    ori = np.asarray(gmo.frameEnd.orientation, dtype=float)
    quat_wxyz = np.array([ori[3], ori[0], ori[1], ori[2]])
    pose = rigid_transform(pos, quat_wxyz)
    if str(gmo.frameOfReference).endswith('SENSOR'):
        pts = (pts @ pose[:3, :3].T + pose[:3, 3]).astype(np.float32, copy=False)
    # 按到传感器位置的距离二次过滤, 杜绝任何原点坍缩点漏网
    d_sensor = np.linalg.norm(pts - pose[:3, 3], axis=1)
    keep = (d_sensor > 0.2) & (d_sensor < 249.0)
    pts = pts[keep]
    if len(pts) == 0:
        return {}
    stamp = float(frame['IsaacReadSimulationTime']['simulationTime'])
    if not math.isfinite(stamp) or stamp < 0:
        raise ValueError('invalid lidar measurement time')
    scan_ns = int(getattr(gmo, 'timestampNs', 0) or 0)
    if scan_ns == 0:
        scan_ns = int(getattr(gmo.frameEnd, 'timestampNs', 0) or 0)
    if scan_ns == 0:
        scan_ns = int(round(stamp * 1e9))
    if len(pts) > max_points:
        step = max(2, len(pts) // max_points)
        pts = pts[::step]
    return {'point_cloud': pts, 'lidar_to_world': pose,
            'scan_stamp_ns': scan_ns, 'measurement_stamp': stamp}


def fill_depth_from_lidar(depth_m, pts_world, cam_to_world, intrinsics, max_m=20.0):
    """用 LiDAR 世界系点云填充深度图中的无效像素(3DGS 墙面等 hideForCamera 区域).

    坐标约定与 camera_projection.py 一致: cam_to_world 4x4, 相机系 +X 前 +Y 左 +Z 上.
    仅替换 depth_m 中非有限/非正的像素, 保留 GroundPlane 等原始精确深度.
    """
    depth_m = np.asarray(depth_m)
    if depth_m.ndim != 2 or pts_world is None or len(pts_world) == 0:
        return depth_m
    h, w = depth_m.shape
    fx = float(intrinsics['fx']); fy = float(intrinsics['fy'])
    cx = float(intrinsics['cx']); cy = float(intrinsics['cy'])
    cam = (np.asarray(pts_world, dtype=np.float32) - cam_to_world[:3, 3]) @ cam_to_world[:3, :3]
    x = cam[:, 0]; y = cam[:, 1]; z = cam[:, 2]
    sel = (x > 0.15) & (x < max_m)
    if not np.any(sel):
        return depth_m
    x = x[sel]; y = y[sel]; z = z[sel]
    u = cx - fx * y / x
    v = cy - fy * z / x
    ui = np.round(u).astype(np.int32)
    vi = np.round(v).astype(np.int32)
    inside = (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
    if not np.any(inside):
        return depth_m
    ui = ui[inside]; vi = vi[inside]; x = x[inside]
    lidar_depth = np.full((h, w), np.inf, dtype=np.float32)
    flat = lidar_depth.ravel()
    idx = vi * w + ui
    np.minimum.at(flat, idx, x.astype(np.float32))
    lidar_depth[np.isinf(lidar_depth)] = 0.0
    if not np.any(lidar_depth):
        return depth_m
    import cv2
    inv = np.where(lidar_depth > 0, 1.0 / np.maximum(lidar_depth, 1e-6), 0.0).astype(np.float32)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    dilated = cv2.dilate(inv, kernel)
    filled = np.where(dilated > 0, 1.0 / dilated, 0.0).astype(np.float32)
    invalid = ~np.isfinite(depth_m) | (depth_m <= 0)
    out = np.asarray(depth_m, dtype=np.float32).copy()
    use = invalid & (filled > 0)
    out[use] = filled[use]
    return out
