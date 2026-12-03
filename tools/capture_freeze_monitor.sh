#!/usr/bin/env bash
# Freeze watchdog: when the frame counter stops advancing for N consecutive samples,
# capture the hang site (pre/post logs, GPU/TCP state) and trigger the application's
# SIGUSR1 handler (faulthandler all-thread dump — see run_sim.py).
#
# Usage: ./capture_freeze_monitor.sh
# Env:
#   CONTAINER       container name                    (default: isaac_nav_isaac)
#   FRAME_PATTERN   grep -E pattern for the frame line (default: '\[diag\] frame=[0-9]+')
#   INTERVAL        seconds between samples           (default: 5)
#   EQUAL_SAMPLES   equal-sample count that means hung (default: 4 → ~20 s)
#   OUT_ROOT        capture root directory            (default: /tmp/freeze_samples)
#   TARGET_PATTERN  process regex for SIGUSR1         (default: 'python3 .*run_sim\.py')
#   STACK_WAIT      seconds to wait for the dump      (default: 3)
#
# The watchdog exits after a capture; start it again to watch the next window.
set -u

CONTAINER=${CONTAINER:-isaac_nav_isaac}
FRAME_PATTERN=${FRAME_PATTERN:-'\[diag\] frame=[0-9]+'}
INTERVAL=${INTERVAL:-5}
EQUAL_SAMPLES=${EQUAL_SAMPLES:-4}
OUT_ROOT=${OUT_ROOT:-/tmp/freeze_samples}
TARGET_PATTERN=${TARGET_PATTERN:-'python3 .*run_sim\.py'}
STACK_WAIT=${STACK_WAIT:-3}

mkdir -p "$OUT_ROOT"
prev=""; same=0
while true; do
    cur=$(docker logs "$CONTAINER" 2>&1 | grep -oE "$FRAME_PATTERN" | tail -1 | grep -oE '[0-9]+$')
    if [ -n "$cur" ] && [ -n "$prev" ] && [ "$cur" = "$prev" ]; then
        same=$((same + 1))
    else
        same=0
    fi
    if [ "$same" -ge "$EQUAL_SAMPLES" ]; then
        OUT="$OUT_ROOT/freeze_$(date +%Y%m%d_%H%M%S)"
        mkdir -p "$OUT"
        {
            date
            echo "frame=$cur"
            nvidia-smi --query-gpu=utilization.gpu,memory.used,power.draw,temperature.gpu --format=csv,noheader
        } > "$OUT/info.txt" 2>&1
        docker logs "$CONTAINER" > "$OUT/log_before.txt" 2>&1
        ss -tnmi 2>/dev/null | grep -A1 9090 >> "$OUT/info.txt"
        PID=$(docker exec "$CONTAINER" pgrep -f "$TARGET_PATTERN" | head -1)
        echo "pid=$PID" >> "$OUT/info.txt"
        # Ask the application to dump all Python thread stacks (faulthandler.register(SIGUSR1))
        docker exec "$CONTAINER" kill -USR1 "$PID" 2>/dev/null || true
        sleep "$STACK_WAIT"
        docker logs "$CONTAINER" > "$OUT/log_after.txt" 2>&1
        docker exec "$CONTAINER" bash -lc "ps -T -p $PID -o tid,stat,pcpu,comm,wchan:24" > "$OUT/threads.txt" 2>&1
        echo CAPTURED > "$OUT/DONE"
        echo "[monitor] captured $OUT"
        break
    fi
    prev="$cur"
    sleep "$INTERVAL"
done
