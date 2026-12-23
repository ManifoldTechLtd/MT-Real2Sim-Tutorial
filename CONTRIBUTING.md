English | [简体中文](CONTRIBUTING.zh-CN.md)

# Contributing to MT-Real2Sim

This guide describes how to contribute to MT-Real2Sim effectively, where changes belong, and what is verified before merging.

---

## 1. Welcome & Ways to Contribute

The following contribution types are supported:

- **Report bugs with reproducible issues** — open a GitHub Issue including your GPU model and driver version, Isaac Sim version, the scene and robot involved, exact steps to reproduce, and relevant logs (Web Console event log, service stdout, or `summary.json` / `turns.jsonl` for Fast-RUA episodes).
- **Contribute code improvements** — the Isaac Sim launcher and scene conversion pipeline, the ROS 2 simulation bridge, Fast-RUA integration, or the onboarding scripts.
- **Add new robots, sensors, or scenes** — contribute a robot YAML configuration, a converted Real2Sim scene, or a tutorial describing how you built it.
- **Add new languages to the Web Console** — the bilingual UI is driven by the `I18N` table in `webui/static/index.html`; adding another language is a small, self-contained change.
- **Improve bilingual documentation** — user-facing docs are maintained in English and Simplified Chinese pairs; keeping both in sync is one of the most valuable contributions.

---

## 2. Fork & Pull Request Workflow

1. Fork the repository on GitHub and clone your fork.
2. Create a focused branch: `feat/<topic>`, `fix/<topic>`, or `docs/<topic>`.
3. Keep changes small, focused, and atomic — one logical change per pull request.
4. Test locally (see Section 4) before opening the PR.
5. Open a Pull Request with:
   - a clear **summary** of what changed,
   - the **motivation** (problem solved or use case enabled),
   - **verification evidence** — commands run, screenshots, or logs showing the change works.

---

## 3. Where to Put Your Changes (Quick Map)

| Contribution type | Primary paths |
|---|---|
| New robot YAML / visual converter | `r2s2r/configs/`, `tools/urdf_to_usdz.py`, `docs/ons2/robot-customization*.md` |
| ROS 2 bridge / ONS2 interface | `ros2_ws/src/sim_bridge_ros2/`, `docs/ons2/simulation-interface*.md` |
| Fast-RUA tasks / harness / recorder | `r2s2r/rua/`, `r2s2r/configs/franka_rua_62.yaml`, `docs/rua/*` |
| Web Console UI & new languages | `webui/server.py`, `webui/static/index.html`, `docs/guides/webui-guide*.md` |
| Documentation | `docs/guides/`, `docs/ons2/`, `docs/rua/` — always keep EN & ZH paired for user-facing docs |

---

## 4. Local Verification Before Opening a PR

Please run the checks relevant to your change:

- `./scripts/setup.sh --check` — environment and asset sanity check.
- `python3 -m py_compile` on every Python file you modified.
- If you modified `webui/static/index.html` or `project_page/index.html`: open the page in a browser (or headless Chrome) and confirm **zero JavaScript syntax errors and zero console errors**.
- If you modified documentation: confirm **zero broken relative links** and that EN/ZH heading structure stays aligned.
- Never commit personal paths, secrets, tokens, or `webui/runtime/` artifacts — that directory is local runtime output and is git-ignored.

---

## 5. Large Assets & Licensing Rules for Contributors

These rules keep the repository compliant with [`LICENSE`](LICENSE) and [`DATA_LICENSE.md`](DATA_LICENSE.md):

- **No large binaries in Git** — do not commit `.usdz`, `.ply`, `.pcd`, `.mp4`, `.mcap`, or model weights into Git history. Share large community assets via GitHub Releases attachments or external download links, always with SHA-256 checksums.
- **Code & documentation** — all code, configuration, and documentation PRs are contributed under **Apache-2.0** ([`LICENSE`](LICENSE)).
- **Scanned scenes & 3D assets** — contributed scanned venues or models must clearly state their license (for example **CC BY-NC-SA 4.0** per [`DATA_LICENSE.md`](DATA_LICENSE.md), or another compatible open license), and you must confirm you have the right to share them without infringing third-party trademarks or copyrights.
- **External GPLv3 isolation** — keep external GPLv3 stacks (such as `Odin-Nav-Stack2`) decoupled via ROS 2 topics and container boundaries; do not copy GPLv3 source code into this Apache-2.0 repository.

---

## 6. Community & Review Expectations

- Reviews are respectful, constructive, and technical in nature.
- Use GitHub Issues for bugs and feature requests, and GitHub Discussions for open-ended questions, ideas, and showcase posts.
- Maintainers review new issues and PRs promptly; focused, well-verified PRs are typically merged sooner.
