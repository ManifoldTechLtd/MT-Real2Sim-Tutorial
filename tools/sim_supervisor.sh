#!/usr/bin/env bash
# 仿真看护: 检测 Isaac 冻结 (帧计数 30s 不增长) 后自动重启整套仿真栈。
#
# 用法 (参数与 start.sh 相同, 例如):
#   bash tools/sim_supervisor.sh --robot go2 --runtime ros2 --stack ons2 \
#     --map inspection_rm_sim --ons2-root <NAV_ROOT>
# 环境变量 (SIM_CONFIG/DATASET_DIR/DISPLAY 等) 与 start.sh 相同, 需在调用前 export。
# 日志: /tmp/sim_supervisor.log
#
# 注意: 手动暂停 Isaac (PLAY->PAUSE) 也会被当作冻结而自动重启; 确实需要暂停时先停掉本脚本。
set -uo pipefail
cd "$(dirname "$0")/.." || exit 1
ARGS=("$@")
LOG=/tmp/sim_supervisor.log
CTN=isaac_nav_isaac
PIDFILE=/tmp/sim_supervisor.pid

start_stack() {
    ./start.sh "${ARGS[@]}" >>"$LOG" 2>&1 &
    echo $! >"$PIDFILE"
    echo "[supervisor] $(date '+%H:%M:%S') started (pid $(cat "$PIDFILE"))" | tee -a "$LOG"
}

# 看护被终止时带走子 start.sh (并退出自身), 避免遗留孤儿启动器造成重复桥/导航栈
cleanup_children() {
    if [ -f "$PIDFILE" ]; then
        kill "$(cat "$PIDFILE" 2>/dev/null)" 2>/dev/null || true
    fi
    exit 0
}
trap cleanup_children EXIT INT TERM

frame_now() {
    docker logs "$CTN" 2>&1 | grep -oE "\[diag\] frame=[0-9]+" | tail -1 | grep -oE "[0-9]+"
}

start_stack
while true; do
    sleep 15
    f1=$(frame_now)
    sleep 15
    f2=$(frame_now)
    running=$(docker ps --format '{{.Names}}' | grep -cx "$CTN" || true)
    if [ "$running" = "1" ] && [ -n "$f1" ] && [ -n "$f2" ] && [ "$f1" = "$f2" ]; then
        # 正常冻结判据: 已出过足够帧 (>=1000); 启动期卡死判据: 容器运行超过 240s 仍未出帧/卡在第 1 帧
        started=$(docker inspect -f '{{.State.StartedAt}}' "$CTN" 2>/dev/null || true)
        age=0
        [ -n "$started" ] && age=$(( $(date +%s) - $(date -d "$started" +%s) ))
        if [ "$f2" -ge 1000 ] || [ "$age" -ge 240 ]; then
            echo "[supervisor] $(date '+%H:%M:%S') 冻结检测: frame=$f2 (age=${age}s) 30s 未增长, 自动重启" | tee -a "$LOG"
            kill "$(cat "$PIDFILE" 2>/dev/null)" 2>/dev/null || true
            docker stop -t 45 "$CTN" >>"$LOG" 2>&1 || true
            ./start.sh --stop >>"$LOG" 2>&1
            sleep 3
            start_stack
        fi
    fi
done
