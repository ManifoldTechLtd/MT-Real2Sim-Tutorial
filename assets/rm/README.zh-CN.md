[English](README.md) | 简体中文

# RoboMaster 模型与 RM 巡检场景资产

本目录说明 RoboMaster 差速车与 **rm 巡检场地**（inspectionMap/rm）仿真所需资产：
模型与场地扫描按 Release 附件分发（不入 git 历史），配置/地图/航点在 `integrations/ons2/` 入仓。
资产许可为 **CC BY-NC-SA 4.0**（见仓库根目录 [`DATA_LICENSE.md`](../../DATA_LICENSE.md)）。

## 目录内容

| 路径 | 内容 | 大小 | 说明 |
|---|---|---|---|
| `model/robomaster_visual.usdz` | pb2025 RoboMaster 哨兵视觉模型（DAE→USDZ，含装甲板号码贴图） | 51 MB | 由 `tools/urdf_to_usdz.py` 从 pb2025 SDF 转换 |
| `scene/inspection_rm_meta.json` | 场景元数据（地图分辨率、楼层高度、出生点） | 1 KB | 与 `integrations/ons2/maps/inspection_rm_sim.*` 配套 |

## 大文件分发（Release 附件，不入 git）

| 文件 | 大小 | SHA-256 |
|---|---|---|
| `robomaster_visual.usdz`（机器人视觉模型） | 51 MB | `f4915246eaa82ff936ea04c7aa619682babcee41c169af69bf95c1d7ddf51852` |
| `inspection_rm_v2.usdz`（场地 3DGS + 碰撞网格） | 711 MB | `af38697697b89afeae0808b91d726b84695e792027b023e49654a7f77d1c2672` |

分发方式（按优先级）：
1. **GitHub Releases 附件**（当前采用；免 LFS 配额，克隆仓库无需大文件）
2. Git LFS（**评估结论：不采用**——711 MB 的场地扫描超出常规 LFS 存储/流量配额，
   且会让克隆依赖 LFS 凭据；如你的 fork 更偏好 LFS，可自行执行
   `git lfs track "assets/rm/model/*.usdz"` 并提交对应文件）
3. 扫描原始数据重新导出（见 [`docs/guides/q9000-scanning-guide.zh-CN.md`](../../docs/guides/q9000-scanning-guide.zh-CN.md)）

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

主要转换参数：

- `--skip-substr mid360`：不导出 mid360 雷达外观几何（仅外观；RTX LiDAR 仿真不受影响）；
- `--connector 0,0,0.24,0,0,0.41,0.045`：在底盘顶面与云台座之间添加支柱（源资产缺少该几何）；
- `--spin-links <四个轮子 link>`：将轮子导出为独立节点，运行时独立滚动；
- `--armor-texture`：应用装甲号码贴图。

若需整体下移云台而非添加支柱，可使用 `--link-offset gimbal_yaw,0,0,-0.0765`。该模型应与 `robomaster.yaml` 中的 `visual_offset z=-0.124` 配套使用。

## 本地部署（使用前必做）

```bash
# 从 Release 附件下载两个 USDZ 后：
export DATASET_DIR=<你的数据集目录>
cp robomaster_visual.usdz inspection_rm_v2.usdz "$DATASET_DIR/"

# 校验（可选，对照上表 SHA-256）
sha256sum "$DATASET_DIR/robomaster_visual.usdz" "$DATASET_DIR/inspection_rm_v2.usdz"
```

也可以使用仓库根目录的一键脚本初始化目录并复制已下载资产：

```bash
./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets
```

面向 Isaac Sim 6.2 时，该脚本还会在不覆盖现有文件的前提下，把 `inspection_rm_v2.usdz` 重打包为以 `gauss.usda` 作为 USDZ 根层的 `inspection_rm_v2_gaussroot.usdz`。

## 启动 RoboMaster + RM 场地

1. 按上文说明将 release 资产放入 `DATASET_DIR`。
2. 执行 `python3 webui/server.py --port 8766` 启动 Web 控制台，并打开 `http://127.0.0.1:8766`。
3. 在「**启动控制**」中选择 `inspection_rm` 场景、`robomaster` 机器人与所需模式，点击「**一键启动**」。

遥控操作与航点任务见 [`docs/guides/webui-guide.zh-CN.md`](../../docs/guides/webui-guide.zh-CN.md)。

## 许可与第三方权利

- **代码与配置**（含 `tools/urdf_to_usdz.py`、`robomaster.yaml` 等）：Apache-2.0（仓库根目录 `LICENSE`）。
- **资产**（机器人视觉模型、场地 3DGS/USDZ、碰撞网格、场地元数据）：**CC BY-NC-SA 4.0**
  （署名–非商业性使用–相同方式共享）。其他 RM 战队与高校实验室可免费下载用于算法训练与
  仿真测试，也可修改场馆光照/碰撞体；**不得用于商业售卖或商业培训**，修改后的资产发布
  必须沿用相同协议并注明出处。完整条款见 [`DATA_LICENSE.md`](../../DATA_LICENSE.md)。
- **非官方声明**：本数据集为参赛团队/个人基于公开赛场采集的**第三方非官方重建资产**，
  与大疆创新（DJI）及 RoboMaster 组委会**无官方隶属关系**；赛场道具造型、视觉识别标签
  （装甲板/能量机关图案）与 Logo 的权利归赛事主办方及其各自所有者，本项目仅将其用于
  非商业的仿真研究用途。如有权利方异议，联系我们后会立即移除。
