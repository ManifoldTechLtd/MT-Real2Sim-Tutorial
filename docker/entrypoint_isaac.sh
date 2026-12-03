#!/bin/bash
# Isaac Sim 容器启动脚本
# 在容器内执行仿真

set -e

echo "[container] Starting Isaac Sim..."

# 设置 PYTHONPATH
export PYTHONPATH=/workspace:${PYTHONPATH}

# 进入工作目录
cd /workspace

# 执行 Python 脚本
CFG="${SIM_CONFIG:-r2s2r/configs/config.yaml}"
EXTRA=""
if [ "${SIM_HEADLESS:-0}" = "1" ] || [ "${SIM_HEADLESS:-0}" = "true" ]; then
    EXTRA="--headless"
    echo "[container] SIM_HEADLESS=1 -> headless (无 GUI 窗口)"
fi
echo "[container] Executing: /isaac-sim/python.sh r2s2r/run_sim.py --config ${CFG} ${EXTRA}"
exec /isaac-sim/python.sh r2s2r/run_sim.py --config "${CFG}" ${EXTRA}
