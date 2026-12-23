[English](tuning-and-maintenance.md) | 简体中文

# 调参、场景转换与排障指南

本文介绍 **MT-Real2Sim（Isaac Sim 6.2）** 的 3DGS 场景转换、物理与传感器调参、ROS 2 传输配置及常见排障方法。

> **适用范围**：标准的场景转换、启动、bag/视频录制与冻结重启都可以直接在 Web 控制台完成——见 [`Web 控制台可视化指南`](../guides/webui-guide.zh-CN.md)。本文面向**深入调参、Foxglove 调试与 ROS 2 开发**。

---

## 1. 将 3DGS + Mesh + PCD 转换为仿真场景

> **数据采集**：三个输入文件（`3dgs.ply`、`mesh.ply`、`cloud.pcd`）由 **留形科技（ManifoldTech）Q9000** 在真实世界采集，并经 **MindCloudX AI（XAI）** 训练/导出。转换前请先阅读 [`docs/guides/q9000-scanning-guide.zh-CN.md`](../guides/q9000-scanning-guide.zh-CN.md) 中的完整扫描与导出流程。

推荐使用 Web 控制台中的 **批量场景转换** 卡片，也可以使用等价命令行 `python3 tools/convert_q9000_scene.py --input-dir ./map-pack --batch`：

1. 准备每个场景包含 `(3dgs.ply, mesh.ply, cloud.pcd)` 的目录。
2. 点击 **扫描** → 检查场景名（小写字母、数字、下划线）→ 点击 **开始批量转换**。
3. 流水线会自动：
   - 通过 `docs/mt-r2s/mindx2isaacsim/ply_to_usdz.py` 将 `3dgs.ply` 转换为 NuRec `.nurec`；
   - 通过 `tools/build_scan_scene.py` 将 `mesh.ply` + `cloud.pcd` 转换为碰撞 `mesh.usd` + 2D 占据栅格（`.pgm` / `.yaml`）；
   - 打包 `<name>_gaussroot.usdz` 并接入不可见碰撞网格（PhysX 碰撞与 RTX LiDAR 必需）；
   - 生成 `r2s2r/configs/go2_<name>_62.yaml`。


---

## 2. 物理与楼梯代理调参

场景 YAML 中推荐使用以下 `scene.physics` 设置：

```yaml
scene:
  use_default_ground: true      # 在 3DGS 场景中会自动视觉隐藏
  ground_z_offset: -0.02        # 微调机器人脚底与可见 3DGS 地面的贴合
  physics:
    collision_approximation: none
    contact_offset: 0.02
    rest_offset: 0.0
```

对于扫描楼梯较陡、盲四足策略足部易被台阶边缘阻挡的场景，可在 `scene.collision_proxies` 下添加不可见物理斜坡代理（不会影响 RGB 或 RTX LiDAR 感知）：

```yaml
scene:
  collision_proxies:
    - name: "stair_ramp_a"
      type: "ramp"
      x0: 10.75
      z0: 0.15
      x1: 12.00
      z1: -0.15
      y: 2.15
      width: 3.80
      thickness: 0.06
```

---

## 3. 传感器与可视化调参

### RTX LiDAR（`/odin1/cloud_slam`）

- 在 Foxglove 3D 面板中：将 Fixed Frame 设置为 `map`，选择 `/odin1/cloud_slam`，并将颜色模式设为 **`RGB (packed)`**。

### 深度（`/odin1/depth` 与 `/odin1/depth/color/compressed`）

- `/odin1/depth` 是标准 `16UC1` 毫米深度（`0` 表示无效）。
- 在 Foxglove 中：
  - 订阅 `/odin1/depth/color/compressed` 可直接查看 0–10 m Turbo 彩色（只有订阅时才按需渲染）；
  - 或订阅 `/odin1/depth`，手动设置 **Color map**、**Min: `0`**、**Max: `10000`**（默认 `Auto` 会按 `0–65535` 映射，使 1–10 m 呈现为深蓝/黑色）。

---

## 4. ROS 2 FastDDS 传输与 Bag 录制

- **大点云传输**：在 ROS 2 容器内（`sim_bridge`、ONS2 和 `ros2 bag record`）始终导出 FastDDS 大消息配置：
  ```bash
  export FASTRTPS_DEFAULT_PROFILES_FILE=/ons2/ros2_ws/src/sim_bridge_ros2/config/fastdds_large_msg.xml
  ```
  该配置是大点云可靠传输的必要条件；未配置时点云可能丢帧、`/scan` 可能饥饿。
- **命令行 Bag 录制**：`tools/record_sim_bag.sh` 在容器内录制，将 `.mcap` + `metadata.yaml` 导出到宿主机输出目录，并自动清理容器内临时副本。

> 日常的 `.mcap` bag 与 `.mp4` 视口视频录制，可以在 Web 控制台「**录制**」卡片中一键完成（见 [`Web 控制台指南 — 分区面板说明`](../guides/webui-guide.zh-CN.md#21-分区面板说明)）；上方的 `FASTRTPS_DEFAULT_PROFILES_FILE` 与 `tools/record_sim_bag.sh` 面向命令行/开发工作流。

---

## 5. 常见排障

| 现象 | 原因 | 解决方法 |
|---|---|---|
| 点云/深度只能打到平地 | `*_gaussroot.usdz` 内的 `gauss.usda` 没有引用 `mesh.usd`（启动日志显示 `0 个 mesh`） | 用 Web 控制台批量转换器重新打包（会自动接入 `mesh.usd`） |
| `/odin1/cloud_slam` 全灰 | `camera_color` 图像 buffer 为空，或 Foxglove 颜色模式错误 | 确认已重新编译 `bridge_node`（`colcon build --packages-select sim_bridge_ros2`），并在 Foxglove 选择 `RGB (packed)` |
| `/odin1/depth` 在 Foxglove 中呈深蓝/黑色 | 16 bit 全量程 `0–65535` 将 1–10 m 压缩到底部 15% | 将 `/odin1/depth` 的 Min 设为 `0`、Max 设为 `10000`，或查看 `/odin1/depth/color/compressed` |
| `/map` 话题不存在 | 以 `teleop` 模式启动（不会启动 ONS2 / `map_server`） | 如果需要导航地图，切换到 `ons2` 模式 |
| 仿真主循环冻结（超过 30 秒无帧递增） | Isaac Sim 6.2 RT2 偶发停摆 | Web 控制台会显示红色冻结横幅并抓取线程栈 + GPU 快照；点击 **Restart** |
| 只修改了 ROS 2 bridge，不想重启 Isaac Sim | 只需重编译 `sim_bridge_ros2` | `docker exec isaac_nav_ros2 bash -lc "source /opt/ros/jazzy/setup.bash && cd /ons2/ros2_ws && colcon build --packages-select sim_bridge_ros2"` |
