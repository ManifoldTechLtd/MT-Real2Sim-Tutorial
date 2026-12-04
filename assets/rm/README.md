# RoboMaster 模型与 RM 巡检场景资产

本目录是 RoboMaster 差速车与 **rm 巡检场地**（inspectionMap/rm）仿真所需资产的唯一入仓副本，
供内部 GitLab 使用；后续开源到 GitHub 时按本 README 的说明分发。

## 目录内容

| 路径 | 内容 | 大小 | 说明 |
|---|---|---|---|
| `model/robomaster_visual.usdz` | pb2025 RoboMaster 哨兵视觉模型（DAE→USDZ，含装甲板号码贴图） | 51 MB | 由 `tools/urdf_to_usdz.py` 从 pb2025 SDF 转换（支持 `relative_to` 位姿图） |
| `scene/inspection_rm_meta.json` | 场景元数据（地图分辨率、楼层高度、出生点） | 1 KB | 与 `integrations/ons2/maps/inspection_rm_sim.*` 配套 |

## RM 场地扫描（大资产，不入 git）

| 文件 | 说明 |
|---|---|
| `inspection_rm_v2.usdz` | rm 巡检场地 3DGS + 碰撞网格，**711 MB**，单文件超出 GitHub 限制（100 MB），不入 git |
| SHA-256 | `af38697697b89afeae0808b91d726b84695e792027b023e49654a7f77d1c2672` |

分发方式（按优先级）：
1. **GitLab Releases / GitHub Releases 附件**（推荐，免 LFS 配额）
2. Git LFS（需仓库开启 LFS；GitHub LFS 有存储/流量配额）
3. 内部网盘 / 扫描原始数据重新导出（`docs/Use the ONS2 and simulator manual.md` 第 4-5 步）

## 重新生成视觉模型

```bash
# 需要 .pydeps-scene 中的 trimesh/pycollada/pxr
PYTHONPATH=.pydeps-scene python3 tools/urdf_to_usdz.py \
  --urdf <pb2025_robomaster_robot_models>/sdf/pb2025_sentry_robot.sdf \
  --out assets/rm/model/robomaster_visual.usdz \
  --armor-texture <pb2025_robomaster_robot_models>/models/rm21_armor_module/materials/textures/small_num3.png \
  --skip-substr mid360 \
  --connector 0,0,0.24,0,0,0.41,0.045 \
  --spin-links front_left_wheel,front_right_wheel,rear_left_wheel,rear_right_wheel
```

源资产缺少云台立柱（底盘顶面 z=0.253 与枪座底面 z=0.330 之间无几何）与 mid360
支架臂，直接转换会看到枪械/雷达悬浮。当前配置：
- `--skip-substr mid360`：移除 mid360 雷达视觉（仅外观；RTX LiDAR 仿真不受影响）；
- `--connector 0,0,0.24,0,0,0.41,0.045`：加一根 45mm 见方的支柱，把枪座
  （z=0.330）连到底盘顶面（z=0.253），并继续插入枪座内部（到 z=0.41）；
- `--spin-links <四个轮子 link>`：轮子输出为独立 Xform 节点（几何保留轮心局部
  坐标），运行时按差速近似 `v_轮 = vx - wz*y_轮` 分别积分 rotateY（原地转向时
  左右轮反向滚动；半径见 robomaster.yaml 的 `wheel_radius`）。
若想整体下移云台而非加支柱，可用 `--link-offset gimbal_yaw,0,0,-0.0765`。

转换器按 SDF 的 `relative_to` 位姿图装配（底盘/四轮/装甲/云台/雷达/相机），
装甲板 `small_armor` 按主平面生成 UV 贴号码图，其余部件用 DAE 基础色。
车轮最低点 z=-0.076，与 `robomaster.yaml` 的 `visual_offset z=-0.124` 配套使用。

## 本地部署（使用前必做）

```bash
# 模型（入仓，可直接用）
export DATASET_DIR=<你的数据集目录>
cp assets/rm/model/robomaster_visual.usdz "$DATASET_DIR/"

# 场景扫描（从 Release/网盘获取后）
cp inspection_rm_v2.usdz "$DATASET_DIR/"
# 校验（可选）
sha256sum "$DATASET_DIR/inspection_rm_v2.usdz"
```

## 启动 RM 车 + RM 场地（遥控）

```bash
./start.sh --robot robomaster
# W/S 前后。松开按键约 0.35s 自动停车，Space 急停
# 运行在 tmux 会话中可随时 attach 按键（Ctrl+B 再按 D 退出会话）
```

## 开源注意事项

- **模型许可**：RoboMaster 官方 URDF/贴图的使用与再分发需取得授权后再公开到 GitHub；
  提交前由项目负责人确认。
- **场景许可**：inspection_rm 为内部扫描场地，公开前同需确认。
- GitHub 侧建议把 711 MB 扫描放到 **Release 附件**，README 给出下载链接与 SHA-256；
  其余（模型 51 MB + 配置/地图/航点）直接入仓即可满足 100 MB 单文件限制。
