#!/usr/bin/env bash
# 检测 Isaac 仿真是否冻结: 帧计数 15 秒不增长 → 判定挂死并提示重启。
# 用法: bash tools/watch_sim.sh   (Ctrl+C 退出)
CTN=${1:-isaac_nav_isaac}
prev=""
frozen=0
while true; do
    cur=$(docker logs "$CTN" 2>&1 | grep -oE "\[diag\] frame=[0-9]+" | tail -1 | grep -oE "[0-9]+")
    if [ -n "$prev" ] && [ "$cur" = "$prev" ]; then
        frozen=$((frozen + 1))
    else
        frozen=0
    fi
    if [ "$frozen" -ge 5 ]; then
        echo "[watch] $(date '+%H:%M:%S') 仿真已冻结 (frame=$cur 15s 未增长), 请重启: ./start.sh --stop && ./start.sh ..."
        # 已提示后每 15s 重复一次, 不自动重启 (避免误杀用户正在等待的场景)
    fi
    prev="$cur"
    sleep 3
done
