#!/usr/bin/env bash
# Capture an Isaac Sim hang site: native C++ / Python all-thread stacks + system state.
#
# Usage: ./capture_hang.sh [container]        (default container: isaac_nav_isaac)
# Env:   HANG_LOG_DIR   output root           (default: <repo>/hang_logs)
#        TARGET_PATTERN target process regex  (default: 'python3 .*run_sim\.py')
#
# Notes: eu-stack uses .eh_frame unwinding and needs no debug symbols; gdb/py-spy cover
#        the Python side. Capturing pauses the target for seconds to minutes — run it only
#        after the process is confirmed hung.
set -u

CTN=${1:-isaac_nav_isaac}
TARGET_PATTERN=${TARGET_PATTERN:-'python3 .*run_sim\.py'}
PROJECT_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BASE="${HANG_LOG_DIR:-$PROJECT_ROOT/hang_logs}"
STAMP=$(date +%Y%m%d_%H%M%S)
OUT="$BASE/$STAMP"
mkdir -p "$OUT"
ln -sfn "$OUT" "$BASE/latest"

PID=$(docker exec "$CTN" pgrep -f "$TARGET_PATTERN" | head -1)
if [ -z "${PID}" ]; then
    echo "No target process ($TARGET_PATTERN) found. Container status:"
    docker ps --format '{{.Names}}\t{{.Status}}' | grep -i isaac
    exit 1
fi
echo "[capture] container=$CTN pid=$PID out=$OUT"

# Tool self-check (installed tools are lost when the container is recreated)
docker exec "$CTN" bash -lc '
command -v gdb >/dev/null || { apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq gdb >/dev/null 2>&1; }
command -v eu-stack >/dev/null || { apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq elfutils >/dev/null 2>&1; }
command -v pip3 >/dev/null || { apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq python3-pip >/dev/null 2>&1; }
command -v py-spy >/dev/null || pip3 install --break-system-packages -q py-spy >/dev/null 2>&1
' >/dev/null 2>&1

# System overview
{ date; uptime; free -h; echo; nvidia-smi --query-gpu=utilization.gpu,memory.used,power.draw,temperature.gpu --format=csv; } > "$OUT/sysinfo.txt" 2>&1

# Per-thread states (ps %CPU is a lifetime average — do NOT use it to find the spinning thread)
docker exec "$CTN" bash -lc "ps -T -p $PID -o tid,stat,pcpu,comm,wchan:24" > "$OUT/ps_threads.txt" 2>&1

# Find the spinning thread via 3-second deltas (read /proc/<hostpid>/task directly from the host)
HOST_PID=$(docker top "$CTN" -eo pid,args 2>/dev/null | grep "$TARGET_PATTERN" | awk '{print $1}' | head -1)
if [ -n "${HOST_PID}" ]; then
    SNAPA=$(mktemp); SNAPB=$(mktemp)
    snap() {
        local t
        for t in /proc/$HOST_PID/task/[0-9]*; do
            [ -r "$t/stat" ] || continue
            printf '%s\t%s\t%s\t%s\n' "${t##*/}" \
                "$(awk '/^NSpid:/{print $NF}' "$t/status" 2>/dev/null)" \
                "$(tr -d '\n' < "$t/comm" 2>/dev/null)" \
                "$(awk '{sub(/^.*\) /,""); print $12+$13}' "$t/stat" 2>/dev/null)"
        done
    }
    snap > "$SNAPA"; sleep 3; snap > "$SNAPB"
    awk -F'\t' 'NR==FNR{a[$1]=$4; c[$1]=$2; n[$1]=$3; next}
                {d=$4-a[$1]; if (d>2) printf "%-7s ctr=%-6s %-22s +%d ticks/3s\n", $1, c[$1], n[$1], d}' \
        "$SNAPA" "$SNAPB" | sort -t'+' -k2 -rn | head -20 > "$OUT/thread_cpu.txt"
    rm -f "$SNAPA" "$SNAPB"
else
    echo "host PID not found" > "$OUT/thread_cpu.txt"
fi

# Native all-thread stacks (with module build-id/offset; symbolize against maps.txt)
docker exec "$CTN" bash -lc "timeout 120 eu-stack -p $PID -b" > "$OUT/eustack.txt" 2>&1

# Address space (address → module)
docker exec "$CTN" cat "/proc/$PID/maps" > "$OUT/maps.txt" 2>&1

# Python stacks
docker exec "$CTN" bash -lc "timeout 60 py-spy dump --pid $PID" > "$OUT/py_stacks.txt" 2>&1

# gdb supplement (Python/USD symbols friendly; auto-load must be allowed)
docker exec "$CTN" bash -lc "timeout 240 gdb -p $PID -batch \
    -iex 'set auto-load safe-path /' -ex 'set pagination off' -ex 'set confirm off' \
    -ex 'thread apply all bt 12'" > "$OUT/gdb_bt.txt" 2>&1

# Process memory
docker exec "$CTN" bash -lc "grep -E 'VmRSS|VmSwap|Threads' /proc/$PID/status" > "$OUT/proc_status.txt" 2>&1

# Bridge / ROS connections
ss -tnp 2>/dev/null | grep -E ':9090|:11311' > "$OUT/net.txt" 2>&1

# Simulation log tail and last diag line
docker exec "$CTN" bash -lc '
F=$(ls -t "/isaac-sim/kit/logs/Kit/Isaac-Sim Python/5.1/"kit_*.log 2>/dev/null | head -1)
echo "LOG=$F"
tail -n 300 "$F"
echo "--- last diag ---"
grep "\[diag\]" "$F" | tail -5
' > "$OUT/sim_log_tail.txt" 2>&1

echo "[capture] done"
head -8 "$OUT/ps_threads.txt" >&2
ls -lh "$OUT"
