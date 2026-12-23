[English](README.md) | 简体中文

# MT-Real2Sim 文档导航中心

把本页当作 `docs/` 目录的阅读地图。建议先读 Web 控制台可视化指南，再按当前任务进入对应路线。

---

## 1. 新用户从这里开始

| 优先阅读 | 内容 |
|---|---|
| [Web 控制台可视化指南](guides/webui-guide.zh-CN.md) | 完整讲解导航与机械臂工作区的每个面板、首次操作流程、输出位置与常见问题。 |
| [Q9000 扫图与一键场景转换](guides/q9000-scanning-guide.zh-CN.md) | 如何使用 Q9000/Pocket 系列扫描仪扫图、通过 MindCloudX AI 导出、整理文件、转换场景并验证结果。 |
| [RM 比赛场地与 RoboMaster 资产](../assets/rm/README.zh-CN.md) | 内置 RM 场地资产的使用方式、署名、转换说明与数据授权边界。 |

推荐首次路径：

1. 阅读 Web 控制台指南并启动内置场景。
2. 先验证遥控导航和一条简单 Fast-RUA 桌面 episode。
3. 内置流程稳定后，再扫描并转换自己的环境。

---

## 2. 路线 A——移动导航（ONS2）

| 文档 | 什么时候阅读 |
|---|---|
| [机器人切换与自定义接入](ons2/robot-customization.zh-CN.md) | 在 Go2、RoboMaster、kinematic car、Spot 之间切换，或接入自己的机器人几何与标定。 |
| [仿真器 ↔ ONS2 接口契约](ons2/simulation-interface.zh-CN.md) | 集成算法时必须了解的 ROS 2 话题、TF、时钟、点云、深度与 `/cmd_vel` 契约。 |
| [调参、场景转换与维护排障](ons2/tuning-and-maintenance.zh-CN.md) | 场景转换配置、物理与传感器调参、FastDDS 传输、bag 录制与排障。 |
| [ONS2 仿真导航使用指南](ons2/legacy-ons2-manual.zh-CN.md) | Web 控制台标准使用流程、出生点配置、仿真与真机对比，以及可选的命令行与高级配置。 |

---

## 3. 路线 B——桌面操作（Fast-RUA）

| 文档 | 什么时候阅读 |
|---|---|
| [RUA 架构与代码地图](rua/architecture.zh-CN.md) | 系统分层、执行流程、代码地图、感知/位姿契约、录制产物与设计边界。 |
| [RUA 数据接口与端口契约](rua/api-and-interfaces.zh-CN.md) | Arm Sim、SAM3、VLM、Web 控制台 REST API、Harness API、坐标规则与录制 schema。 |
| [RUA 部署、快速上手与排障](rua/deployment-and-quickstart.zh-CN.md) | 前置条件、模型路径、Web 控制台启动、CLI 等价入口、任务场景、基准与运维修复。 |

推荐首次路径：

1. 按可视化指南从 Web 控制台启动服务栈。
2. 需要代码级心智模型时阅读架构文档。
3. 需要精确端口、schema 或恢复步骤时查阅接口与部署文档。

---

## 4. 参与贡献与开源协议

| 文档 | 内容 |
|---|---|
| [参与开源贡献指南](../CONTRIBUTING.zh-CN.md) | 如何反馈问题、提交 Pull Request、新增机器人/传感器/场景/语言，以及 PR 前需要完成的验证。 |
| [Apache-2.0 开源协议](../LICENSE) | 本仓库全部代码、配置与文档的协议。 |
| [数据与资产授权](../DATA_LICENSE.md) | CC BY-NC-SA 4.0 扫描场景资产、GitHub Releases 分发方式，以及与外部 GPLv3 技术栈的隔离说明。 |

如果信息冲突，以上方当前用户指南和接口契约为准，并最终以源代码实际行为核验。
