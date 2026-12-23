English | [简体中文](README.zh-CN.md)

# MT-Real2Sim Documentation Hub

Use this page as the reading map for the `docs/` directory. Start with the visual Web Console guide, then follow the track you are working on.

---

## 1. Start Here (New Users)

| Read first | What it covers |
|---|---|
| [Web Console Visual Guide](guides/webui-guide.md) | Full bilingual walkthrough of every navigation and manipulation panel, first-time workflows, outputs, and FAQ. |
| [Q9000 Scanning & One-Click Scene Conversion](guides/q9000-scanning-guide.md) | How to scan with Q9000/Pocket scanners, export through MindCloudX AI, organize files, convert scenes, and verify the result. |
| [RM Arena & RoboMaster Assets](../assets/rm/README.md) | Built-in RM arena asset usage, attribution, conversion notes, and data-license boundaries. |

Recommended first path:

1. Read the Web Console guide and launch the built-in scene.
2. Validate teleop navigation and one simple Fast-RUA tabletop episode.
3. Scan and convert your own environment only after the built-in workflow is stable.

---

## 2. Track A — Mobile Navigation (ONS2)

| Document | When to read it |
|---|---|
| [Robot Switching & Customization](ons2/robot-customization.md) | Switching among Go2, RoboMaster, kinematic car, and Spot, or adding your own robot geometry and calibration. |
| [Simulator ↔ ONS2 Interface Contract](ons2/simulation-interface.md) | ROS 2 topic, TF, clock, point-cloud, depth, and `/cmd_vel` contracts needed when integrating algorithms. |
| [Tuning, Scene Conversion & Maintenance](ons2/tuning-and-maintenance.md) | Scene conversion configuration, physics/sensor tuning, FastDDS transport, bag recording, and troubleshooting. |
| [ONS2 Navigation Simulation Guide](ons2/legacy-ons2-manual.md) | Standard Web Console workflow, spawn point configuration, simulation vs. real-robot comparison, and optional CLI/advanced configuration. |

---

## 3. Track B — Tabletop Manipulation (Fast-RUA)

| Document | When to read it |
|---|---|
| [RUA Architecture & Code Map](rua/architecture.md) | System layers, execution flow, code map, sensing/pose contract, recording artifacts, and design boundaries. |
| [RUA Data Interfaces & Port Contracts](rua/api-and-interfaces.md) | Arm Sim, SAM3, VLM, Web Console REST APIs, Harness API, coordinate rules, and recorded schemas. |
| [RUA Deployment, Quick Start & Troubleshooting](rua/deployment-and-quickstart.md) | Prerequisites, model paths, Web Console startup, CLI equivalents, scenarios, benchmarks, and operational fixes. |

Recommended first path:

1. Start the stack from the Web Console as shown in the visual guide.
2. Read the architecture document when you need the code-level mental model.
3. Use the interface and deployment documents for exact ports, schemas, and recovery procedures.

---

## 4. Contributing & Licensing

| Document | What it covers |
|---|---|
| [Contributing Guide](../CONTRIBUTING.md) | How to report issues, submit pull requests, add robots/sensors/scenes/languages, and the verification expected before a PR. |
| [Apache-2.0 License](../LICENSE) | License for all code, configuration, and documentation in this repository. |
| [Data & Asset License](../DATA_LICENSE.md) | CC BY-NC-SA 4.0 scanned-scene assets, distribution via GitHub Releases, and isolation from external GPLv3 stacks. |

When information conflicts, treat the current user guides and interface contracts above as authoritative, then verify against the source code.
