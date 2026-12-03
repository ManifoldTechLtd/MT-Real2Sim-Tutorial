#!/usr/bin/env bash
# 录制 ONS2 仿真全部话题为 ROS2 bag (mcap), 供 Foxglove / ros2 bag play 回放。
#
# 用法:
#   bash tools/record_sim_bag.sh                 # 开始录制, Ctrl+C 结束并自动导出
#   bash tools/record_sim_bag.sh --duration 120  # 固定录 120 秒
#   bash tools/record_sim_bag.sh --name demo1 --out ~/下载/inspectionMap/bags
#
# 说明:
#   - 在 isaac_nav_ros2 容器内执行 ros2 bag record -a
#   - 自动为当前所有话题生成 QoS 覆盖 (best_effort): 仿真传感器话题
#     (/odin1/image/compressed, /odin1/cloud_slam, /scan* 等) 是 BEST_EFFORT,
#     不覆盖会被 rosbag2 默认 RELIABLE 订阅漏录
#   - 容器内 LTTNG_UST_REGISTER_TIMEOUT=0 (本机 lttng 卡顿规避)
#   - 结束后自动 docker cp 到宿主机 --out 目录, 并打印 bag 摘要
#
# 回放:
#   docker exec -it isaac_nav_ros2 bash -lc '\
#     source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && \
#     LTTNG_UST_REGISTER_TIMEOUT=0 ros2 bag play /tmp/bags/<name>'
#   Foxglove 也可直接打开导出的 .mcap 文件 (File -> Open local file)。

set -uo pipefail

CONTAINER="isaac_nav_ros2"
NAME="bag_$(date +%Y%m%d_%H%M%S)"
OUT_HOST="$HOME/下载/inspectionMap/bags"
DURATION=""
ROS_DOMAIN="${ROS_DOMAIN_ID:-77}"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --name) NAME="$2"; shift 2 ;;
        --out) OUT_HOST="$2"; shift 2 ;;
        --duration) DURATION="$2"; shift 2 ;;
        --container) CONTAINER="$2"; shift 2 ;;
        -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
        *) echo "未知参数: $1"; exit 1 ;;
    esac
done

if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "[bag] 容器 $CONTAINER 未运行, 请先启动仿真"; exit 1
fi

REC="ros2 bag record -a --storage mcap -o /dev/shm/bags/${NAME} --qos-profile-overrides-path /tmp/bag_qos.yaml"
[ -n "$DURATION" ] && REC="timeout -s INT ${DURATION} ${REC}"

INNER=$(cat <<EOF
source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && \
export ROS_DOMAIN_ID=${ROS_DOMAIN} && export LTTNG_UST_REGISTER_TIMEOUT=0 && \
mkdir -p /dev/shm/bags && rm -rf /dev/shm/bags/${NAME} && \
for t in \$(ros2 topic list); do
  info=\$(ros2 topic info -v "\$t" 2>/dev/null)
  rel=\$(printf '%s\n' "\$info" | grep -m1 'Reliability:' | awk '{print tolower(\$2)}')
  dur=\$(printf '%s\n' "\$info" | grep -m1 'Durability:' | awk '{print tolower(\$2)}')
  [ -z "\$rel" ] && rel=best_effort
  [ -z "\$dur" ] && dur=volatile
  printf '%s:\n  reliability: %s\n  durability: %s\n  history: keep_last\n  depth: 50\n' "\$t" "\$rel" "\$dur"
done > /tmp/bag_qos.yaml && \
echo "[bag] 发现话题: \$(ros2 topic list | wc -l) 个, QoS 覆盖(镜像发布者)已生成" && \
${REC}
EOF
)

echo "[bag] 录制全部话题 (mcap) -> ${OUT_HOST}/${NAME}"
echo "[bag] Ctrl+C 结束录制并自动导出"
TTY_FLAGS="-i"
[ -t 0 ] && TTY_FLAGS="-it"
trap '' INT
docker exec ${TTY_FLAGS} "$CONTAINER" bash -lc "$INNER"
RC=$?
trap - INT

if ! docker exec "$CONTAINER" bash -c "test -f /dev/shm/bags/${NAME}/metadata.yaml"; then
    echo "[bag] 未生成 bag (record 退出码 ${RC}), 请检查上方输出"; exit 1
fi

mkdir -p "$OUT_HOST"
docker cp "${CONTAINER}:/dev/shm/bags/${NAME}" "${OUT_HOST}/" >/dev/null
echo "[bag] 已导出: ${OUT_HOST}/${NAME}"
docker exec "$CONTAINER" bash -lc "\
    source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && \
    LTTNG_UST_REGISTER_TIMEOUT=0 ros2 bag info /dev/shm/bags/${NAME}" 2>/dev/null | head -20
du -sh "${OUT_HOST}/${NAME}" 2>/dev/null
echo "[bag] 完成。回放: docker exec -it ${CONTAINER} bash -lc 'source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && LTTNG_UST_REGISTER_TIMEOUT=0 ros2 bag play /dev/shm/bags/${NAME}'"
echo "[bag] 或直接用 Foxglove 打开 ${OUT_HOST}/${NAME}/*.mcap"