#!/usr/bin/env bash
# 切回 NeuPAN（2D）园区仿真：停掉当前仿真，用 nav_sim_wt 的 ONS2 栈重新起。
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
MAP="${MAP_NAME:-park_inspection_sim}"
STACK_ROOT="${NEUPAN_ONS2_ROOT:-$ROOT/../nav_sim_wt}"
DATASET_DIR="${DATASET_DIR:-$ROOT/../dataset}"
export DATASET_DIR
if [[ ! -f "${DATASET_DIR}/park_inspection_3dgs.usdz" ]]; then
  echo "[neupan] missing ${DATASET_DIR}/park_inspection_3dgs.usdz" >&2
  exit 1
fi
if [[ ! -f "${STACK_ROOT}/ros2_ws/install/setup.bash" ]]; then
  echo "[neupan] missing install under ${STACK_ROOT}/ros2_ws/install" >&2
  echo "[neupan] build it in the container first (see docs/simulation/04_simulation.md)" >&2
  exit 1
fi
./start.sh --stop
SIM_CONFIG=r2s2r/configs/go2_park_inspection.yaml \
ONS2_ROOT="${STACK_ROOT}" \
./start.sh --robot go2 --runtime ros2 --stack ons2 --map "${MAP}"
echo "[neupan] park scene + NeuPAN stack starting"
echo "[neupan] logs: docker exec isaac_nav_ros2 tail -f /tmp/ons2_sim.log"
echo "[neupan] state: docker exec isaac_nav_ros2 bash -lc 'source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && ros2 topic echo /waypoint_manager/status --once'"
