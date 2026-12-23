[English](README.md) | 简体中文

# 数据集目录

本目录是仿真器读取场景文件的默认位置（`DATASET_DIR`）。Docker 会把它以只读方式挂载到容器内的
`/dataset`，场景配置通过 `/dataset/<scene>.usdz` 这样的容器内路径引用文件。

## 当前状态

git 中只跟踪本 README、`README.zh-CN.md` 和 `.gitkeep` 占位文件，**仓库不包含任何扫描数据**。
大型扫描数据、USDZ 场景和颜色表（LUT）以 release 附件形式在 git 历史之外分发
（文件名、大小与 SHA-256 校验值见 [`assets/rm/README.zh-CN.md`](../assets/rm/README.zh-CN.md)）。

## 预期目录结构

放入 release 资产后，目录通常包含：

```text
dataset/
├── README.md
├── README.zh-CN.md
├── .gitkeep
├── inspection_rm_v2_gaussroot.usdz   # 用于 ONS2 导航的 RM 比赛场地场景
├── robomaster_visual.usdz            # RoboMaster 外观模型
└── rua_table_gaussroot.usdz          # 用于 Fast-RUA 操作的桌面场景
```

- 场景配置通过容器内路径引用文件，例如
  `scene.environment.usdz_path: "/dataset/inspection_rm_v2_gaussroot.usdz"`。
- 二维地图、航点任务和颜色表单独存放，见下表。
- 除 README 外，不要提交本目录中的文件。

| 资产 | 位置 | 是否纳入 git |
|---|---|---|
| USDZ 场景（画面 + 碰撞） | `dataset/` | 否 |
| 二维导航地图（PGM/YAML） | `integrations/ons2/maps/` | 是（小体积地图） |
| 预设航点任务 | `integrations/ons2/waypoints/` | 是 |
| 颜色表（`.npz`） | `integrations/ons2/color_luts/` | 否 |

## 首次运行

使用仓库自带的安装脚本初始化目录并复制已下载的 release 资产：

```bash
./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets
python3 webui/server.py --port 8766
```

然后打开 `http://127.0.0.1:8766`，在 Web 控制台的「**启动控制**」面板中选择场景、机器人与模式。
完整流程见 [`docs/guides/webui-guide.zh-CN.md`](../docs/guides/webui-guide.zh-CN.md)；
将自定义 Q9000 扫描转换为 USDZ 场景、PGM/YAML 地图与配置的流程见
[`docs/guides/q9000-scanning-guide.zh-CN.md`](../docs/guides/q9000-scanning-guide.zh-CN.md)。

如果目录为空，仿真仍可启动，但环境中不包含扫描场景。

请仅使用获得授权的扫描数据，并遵守场地方与数据提供方的授权要求。
