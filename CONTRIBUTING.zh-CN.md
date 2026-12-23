[English](CONTRIBUTING.md) | 简体中文

# 参与 MT-Real2Sim 开源贡献

本指南说明如何向 MT-Real2Sim 高效贡献、改动应放在哪里，以及合并前的验证要求。

---

## 1. 欢迎与贡献方式

支持以下类型的贡献：

- **反馈 bug 与可复现问题**——在 GitHub Issue 中附上你的 GPU 型号与驱动版本、Isaac Sim 版本、所用场景与机器人、精确的复现步骤，以及相关日志（Web 控制台事件日志、服务 stdout，或 Fast-RUA episode 的 `summary.json` / `turns.jsonl`）。
- **贡献代码改进**——Isaac Sim 启动器与场景转换流水线、ROS 2 仿真桥接、Fast-RUA 集成或新手引导脚本。
- **新增机器人、传感器或场景**——贡献机器人 YAML 配置、转换好的 Real2Sim 场景，或描述构建过程的教程。
- **为 Web 控制台新增语言**——双语界面由 `webui/static/index.html` 中的 `I18N` 表驱动；新增一门语言是一个小而自包含的改动。
- **改进双语文档**——面向用户的文档以英文 / 简体中文成对维护；保持双语同步是最有价值的贡献之一。

---

## 2. Fork 与 Pull Request 流程

1. 在 GitHub 上 Fork 本仓库并 clone 你的 Fork。
2. 创建聚焦的分支：`feat/<主题>`、`fix/<主题>` 或 `docs/<主题>`。
3. 保持改动小、聚焦、原子化——一个 Pull Request 只做一件逻辑完整的事。
4. 提交 PR 前先在本地完成测试（见第 4 节）。
5. 提交 Pull Request 时写清：
   - 改动**摘要**；
   - **动机**（解决了什么问题或支撑了什么场景）；
   - **验证证据**——运行过的命令、截图或日志，证明改动有效。

---

## 3. 改动放在哪里（速查表）

| 贡献类型 | 主要路径 |
|---|---|
| 新机器人 YAML / 外观转换器 | `r2s2r/configs/`、`tools/urdf_to_usdz.py`、`docs/ons2/robot-customization*.md` |
| ROS 2 桥接 / ONS2 接口 | `ros2_ws/src/sim_bridge_ros2/`、`docs/ons2/simulation-interface*.md` |
| Fast-RUA 任务 / Harness / 录制器 | `r2s2r/rua/`、`r2s2r/configs/franka_rua_62.yaml`、`docs/rua/*` |
| Web 控制台界面与新语言 | `webui/server.py`、`webui/static/index.html`、`docs/guides/webui-guide*.md` |
| 文档 | `docs/guides/`、`docs/ons2/`、`docs/rua/`——面向用户的文档始终保持中英成对 |

---

## 4. 提交 PR 前的本地验证

请根据改动范围运行相应检查：

- `./scripts/setup.sh --check`——环境与资产完整性检查。
- 对修改过的每个 Python 文件运行 `python3 -m py_compile`。
- 如果修改了 `webui/static/index.html` 或 `project_page/index.html`：在浏览器（或无头 Chrome）中打开页面，确认**零 JavaScript 语法错误、零控制台报错**。
- 如果修改了文档：确认**零失效相对链接**，且中英文档标题结构保持一致。
- 绝不提交个人路径、密钥、Token 或 `webui/runtime/` 产物——该目录是本地运行输出，已被 git 忽略。

---

## 5. 大文件与贡献者授权规则

以下规则保证仓库始终符合 [`LICENSE`](LICENSE) 与 [`DATA_LICENSE.md`](DATA_LICENSE.md)：

- **大文件不进 Git**——不要把 `.usdz`、`.ply`、`.pcd`、`.mp4`、`.mcap` 或模型权重提交进 Git 历史。大型社区资产通过 GitHub Releases 附件或外部下载链接分发，并始终附 SHA-256 校验值。
- **代码与文档**——所有代码、配置与文档 PR 均以 **Apache-2.0**（[`LICENSE`](LICENSE)）贡献。
- **扫描场景与 3D 资产**——贡献的扫描场地或模型必须明确标注其授权（例如按 [`DATA_LICENSE.md`](DATA_LICENSE.md) 采用 **CC BY-NC-SA 4.0**，或其他兼容的开源协议），并确认你有权在不侵犯第三方商标或版权的前提下分享它们。
- **外部 GPLv3 隔离**——外部 GPLv3 技术栈（如 `Odin-Nav-Stack2`）通过 ROS 2 话题与容器边界解耦；不要把 GPLv3 源代码复制进本 Apache-2.0 仓库。

---

## 6. 社区与评审约定

- 评审应保持尊重、建设性与技术性。
- bug 与功能请求使用 GitHub Issues；开放式问题、想法与作品展示使用 GitHub Discussions。
- 维护者会及时评审新的 Issue 与 PR；聚焦且验证充分的 PR 通常合并更快。
