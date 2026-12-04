#!/usr/bin/env bash
# 录制仿真全部话题为 bag (ROS2: mcap / ROS1: .bag), 供 Foxglove / rosbag 回放。
#
# 用法:
#   bash tools/record_sim_bag.sh                 # 自动检测运行中的容器 (ros2 优先, 否则 ros1)
#   bash tools/record_sim_bag.sh --duration 120  # 固定录 120 秒
#   bash tools/record_sim_bag.sh --name demo1 --out ~/下载/inspectionMap/bags
#   bash tools/record_sim_bag.sh --container isaac_nav_ros1
#
# 说明:
#   - ROS2 (isaac_nav_ros2): ros2 bag record -a --storage mcap;
#     自动为全部话题生成 QoS 覆盖 (镜像发布者, 避免 BEST_EFFORT 传感器话题漏录)
#   - ROS1 (isaac_nav_ros1): rosbag record -a
#   - 结束后自动 docker cp 到宿主机 --out 目录, 并打印 bag 摘要
#
# 回放:
#   ROS2: docker exec -it isaac_nav_ros2 bash -lc '\
#     source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && \
#     ros2 bag play /dev/shm/bags/<name>'
#   ROS1: docker exec -it isaac_nav_ros1 bash -lc '\
#     source /opt/ros/noetic/setup.bash && source /catkin_ws/devel/setup.bash && \
#     rosbag play /dev/shm/bags/<name>.bag'
#   Foxglove 也可直接打开导出的 .mcap 文件。

set -uo pipefail

CONTAINER=""
RUNTIME=""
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
        -h|--help) sed -n '2,23p' "$0"; exit 0 ;;
        *) echo "未知参数: $1"; exit 1 ;;
    esac
done

if [ -z "$CONTAINER" ]; then
    if docker ps --format '{{.Names}}' | grep -qx isaac_nav_ros2; then
        CONTAINER=isaac_nav_ros2; RUNTIME=ros2
    elif docker ps --format '{{.Names}}' | grep -qx isaac_nav_ros1; then
        CONTAINER=isaac_nav_ros1; RUNTIME=ros1
    else
        echo "[bag] 未发现运行中的仿真容器 (isaac_nav_ros2 / isaac_nav_ros1), 请先启动仿真"; exit 1
    fi
else
    case "$CONTAINER" in
        *ros2) RUNTIME=ros2 ;;
        *ros1) RUNTIME=ros1 ;;
        *) echo "[bag] 无法判断 $CONTAINER 的运行时 (容器名需含 ros1/ros2)"; exit 1 ;;
    esac
fi

if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "[bag] 容器 $CONTAINER 未运行, 请先启动仿真"; exit 1
fi

if [ "$RUNTIME" = "ros2" ]; then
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
    BAG_FILE="${NAME}"
    BAG_CHECK="test -f /dev/shm/bags/${BAG_FILE}/metadata.yaml"
    INFO_CMD="source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && LTTNG_UST_REGISTER_TIMEOUT=0 ros2 bag info /dev/shm/bags/${BAG_FILE}"
    PLAY_HINT="docker exec -it ${CONTAINER} bash -lc 'source /opt/ros/jazzy/setup.bash && source /ons2/ros2_ws/install/setup.bash && LTTNG_UST_REGISTER_TIMEOUT=0 ros2 bag play /dev/shm/bags/${NAME}'"
    OPEN_HINT="或直接用 Foxglove 打开 ${OUT_HOST}/${NAME}/*.mcap"
else
    REC="rosbag record -a -O /dev/shm/bags/${NAME}.bag"
    [ -n "$DURATION" ] && REC="timeout -s INT ${DURATION} ${REC}"

    INNER=$(cat <<EOF
source /opt/ros/noetic/setup.bash && source /catkin_ws/devel/setup.bash && \
mkdir -p /dev/shm/bags && rm -f /dev/shm/bags/${NAME}.bag && \
echo "[bag] 话题: \$(rostopic list 2>/dev/null | wc -l) 个, 录制全部 (ROS1 .bag)" && \
${REC}
EOF
)
    BAG_FILE="${NAME}.bag"
    BAG_CHECK="test -f /dev/shm/bags/${BAG_FILE}"
    INFO_CMD="source /opt/ros/noetic/setup.bash && source /catkin_ws/devel/setup.bash && rosbag info /dev/shm/bags/${BAG_FILE}"
    PLAY_HINT="docker exec -it ${CONTAINER} bash -lc 'source /opt/ros/noetic/setup.bash && source /catkin_ws/devel/setup.bash && rosbag play /dev/shm/bags/${NAME}.bag'"
    OPEN_HINT="或直接用 Foxglove 打开 ${OUT_HOST}/${NAME}.bag"
fi

echo "[bag] 容器: ${CONTAINER} (${RUNTIME})"
echo "[bag] 录制全部话题 -> ${OUT_HOST}/${NAME}"
echo "[bag] Ctrl+C 结束录制并自动导出"
TTY_FLAGS="-i"
[ -t 0 ] && TTY_FLAGS="-it"
trap '' INT
docker exec ${TTY_FLAGS} "$CONTAINER" bash -lc "$INNER"
RC=$?
trap - INT

if ! docker exec "$CONTAINER" bash -c "$BAG_CHECK"; then
    echo "[bag] 未生成 bag (record 退出码 ${RC}), 请检查上方输出"; exit 1
fi

# /dev/shm 是 tmpfs, docker daemon 看不到, docker cp 会报 Could not find the file;
# 先在容器内转存到 /tmp (容器根文件系统), 再导出到宿主机
STAGE=/tmp/bag_export
if ! docker exec "$CONTAINER" bash -c \
    "rm -rf ${STAGE} && mkdir -p ${STAGE} && cp -a /dev/shm/bags/${BAG_FILE} ${STAGE}/"; then
    echo "[bag] 容器内转存 /dev/shm -> ${STAGE} 失败"; exit 1
fi
mkdir -p "$OUT_HOST"
if ! docker cp "${CONTAINER}:${STAGE}/${BAG_FILE}" "${OUT_HOST}/"; then
    echo "[bag] docker cp 导出失败"; exit 1
fi
echo "[bag] 已导出: ${OUT_HOST}/${BAG_FILE}"
docker exec "$CONTAINER" bash -lc "$INFO_CMD" 2>/dev/null | head -20
du -sh "${OUT_HOST}/${BAG_FILE}" 2>/dev/null
echo "[bag] 完成。回放: ${PLAY_HINT}"
echo "[bag] ${OPEN_HINT}"
