# Odin1 鱼眼仿真 — 参数获取指南与占位清单（内部文档，勿推公开仓库）

状态：隔离测试环境已跑通（ftheta 路径）。本文列出每个参数的来源、现状、
以及"拿不到时找谁/怎么测"。稳定多次运行并经你确认后，才合并进导航栈仿真。

## 1. 本轮实测结论（先读）

- **Isaac 5.1 的 RTX 渲染器不支持 OmniLensDistortionLutAPI**：schema 能应用、
  属性齐全、无报错，但渲染静默回退 pinhole（球标实验：渲染落点=pinhole 预测）。
  同实验下 `OmniLensDistortionFthetaAPI`（`camera.set_ftheta_properties`）7/7 命中
  FishPoly 预测落点 → **当前唯一可用的精确鱼眼路径是 ftheta**。
- ftheta 是径向模型，表达不了 A12 skew 与任意仿射：本设备 |A12|·r_max ≈ 0.6px，可忽略。
- ftheta 逆多项式只有 4 阶可用（5/6 阶 lstsq 病态，误差 42/95px）。
  **拟合区间必须按传感器实际视场域（≈90°）而非 120° 全有效域**：
  120° 拟合在视场边缘误差 0.78°≈10px；域内拟合 0.074°≈0.95px（已固化进代码+单测）。
- 精确 LUT 数学（含 NVIDIA 契约：−Z 视向、texel 中心、octahedral Z-flip、哨兵 (0,0,+1)）
  已实现并有 17 项单测，保留在 `r2s2r/core/fishpoly_lut.py`，待渲染器升级后启用；
  现在配置 `projection: lut` 会直接报错提示改用 ftheta。
- 官方公开规格（已查到）：RGB 1600×1296、**全局曝光**、FOV 129°H×104°V×173°D；
  LiDAR 120°×90°、最高 15FPS；整机 100×62×43mm、约 280g。
  全幅鱼眼（角像素 θ≈86.9° < 90°），**无圆形黑边**，与真机图像一致。
- **公开渠道没有 Odin1 的 STP/STEP 模型**（官网/wiki/GitHub 均无下载入口）。

## 2. 参数逐项：现状 / 怎么获得

| 参数 | 现用值 | 状态 | 获取方法 |
|---|---|---|---|
| A11,A12,A22,u0,v0,k2..k7 | 见 `calibration/odin1/intrinsics_camera1.yaml` | 待确认是否本台设备 | 找感知/硬件同事要**本台序列号**的出厂标定文件；或真机跑官方 `odin_ros_driver`，echo 相机 info/标定话题 dump 出来比对。SDK 投影源码已核对（`manifoldsdk/odin_ros_driver` `include/polynomial_camera.hpp`，偶次幂 FishPoly，A11=fx、A22=fy、A12=skew） |
| maxIncidentAngle=120 | 120° | 占位语义待确认 | 问标定同事：120° 是模型有效域还是标定时覆盖的最大入射角。实际传感器只用到 ≈86.9°，两者都不影响当前渲染 |
| 有效 FOV / 像素掩膜 | 全幅 129×104×173 | 官网已确认 | 真机拍一张含边缘直线的图核对四角是否成像（应无黑边）；如有掩膜文件一并要 |
| 曝光方式 | 全局曝光 | 官网已确认 | 无需动作；RTX 默认全局快门，与真机一致 |
| 曝光时间/增益/读出时间 | 未建模 | 占位 | 问硬件同事或 SDK 配置项；只影响亮度/运动模糊，不影响几何。仿真侧用曝光补偿旋钮对齐亮度即可 |
| 相机-LiDAR 时间偏移 | 0 | 占位 | 问固件/SDK 同事要硬件同步说明（wiki 有"Odin1时间同步"页）；或录一段真机 bag 用运动边缘互相关估偏移 |
| 相机帧率 | 仿真 image_rate=5 | 仿真降载旋钮 | 真机帧率问 SDK/数据输出页；5Hz 是为 GUI 流畅设的仿真值，不是设备声明 |
| T_body_rimu / T_rimu_camera1 | 见 `odin1_go2/extrinsics.yaml` | 待确认来源 | 要出厂外参文件（CAD 基准）；若只有手测量，注明误差量级 |
| Odin1 外壳 STP/STEP | 无（仿真不建外壳网格） | 缺失 | 找机械/硬件同事要 STEP + 安装支架模型；拿到后转 USD 挂到传感器父 prim 下（仅视觉+遮挡，注意对 RTX LiDAR 的可见性设置） |
| SDK/固件版本 | main 分支源码 | 待确认 | 问同事真机固件版本与 SDK tag，确认投影模型与系数阶数一致 |
| 验证 bag | 无 | 缺失 | 要一段真机 rosbag：`/odin1/image`、`/odin1/cloud_slam`、odometry、TF；用于离线比对仿真渲染与真机畸变/着色 |

## 3. 隔离测试怎么跑

```bash
# 启动（独立容器配置，bridge 端口 9091，不影响 9090 的导航栈）
DISPLAY=:1 DATASET_DIR=<含 office_0923.usdz 的目录> \
SIM_CONFIG=r2s2r/configs/go2_fisheye_test.yaml ROBOT_TYPE=go2 \
docker compose -f docker/docker-compose.yml up -d isaac-sim

# 收图取证（宿主机）
python3 tools/fisheye_test/capture_image.py --port 9091 --frames 3 --out /tmp/fisheye_test

# 球标投影验证（容器内，headless）
docker exec isaac_nav_isaac sh -c 'cd /workspace && /isaac-sim/python.sh r2s2r/fisheye_projection_check.py'

# 单测（宿主机，64 项）
python3 -m pytest r2s2r/test_fishpoly_lut.py r2s2r/test_camera_scale.py \
  r2s2r/test_camera_projection.py r2s2r/test_scene_visibility.py r2s2r/test_pcd_colors.py \
  r2s2r/test_camera_observation.py r2s2r/test_observation.py r2s2r/test_sim_clock.py -q
```

隔离点：标定副本 `calibration/odin1_fisheye_test/`（原 odin1/odin1_go2 未动）、
场景 `go2_fisheye_test.yaml`、端口 9091；fishpoly 分支只在该副本启用，
现有 pinhole 传感器路径零改动（回归 47 项全过）。

## 4. 占位清单（汇总，供你去问/去测）

1. 本台设备出厂内参文件（比对现用系数）— 找感知/硬件同事。
2. maxIncidentAngle 语义 — 找标定同事。
3. 出厂外参文件（CAD 基准）— 找硬件同事。
4. 曝光时间/增益、相机-LiDAR 时间偏移、真机帧率 — 找固件/SDK 同事。
5. Odin1 + 支架 STEP 模型 — 找机械同事（公开渠道无）。
6. 真机验证 bag — 找测试同事录一段。
7. SDK/固件版本号 — 找同事确认与 main 源码模型一致。

以上 1/3/6 影响几何精度验收；2/4/7 影响语义确认；5 只影响外观。
当前占位不阻塞隔离测试：几何已由球标实验闭环（7/7，亚像素拟合）。

## 5. 后续路线

- 多次运行隔离场景（办公室/园区）确认稳定 → 你批准后才把 fishpoly 默认路径
  合入导航栈在用的标定与配置（届时相机着色需扩展协议与投影为 FishPoly，另做）。
- 渲染器升级支持 LUT 后：启用 `fishpoly_lut.generate_fishpoly_lut`（契约已单测覆盖），
  可恢复 skew/偏心精确表达。
- 本文与测试脚本均为内部资产，**不随公开分支推送**。