#!/usr/bin/env python3
"""Container-side state publisher for the web console.

Subscribes /odin1/odometry and /waypoint_manager/status (BEST_EFFORT) and
writes /tmp/ros_state.json at ~10 Hz so the web backend reads a file instead
of spawning `ros2 topic echo` CLI processes (which are discovery-flaky).
"""
import json
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_interfaces.msg import MissionStatus

q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)

rclpy.init()
node = Node("ros_state_pub")
state = {"odom": None, "mission": None, "ts": 0.0}


def _odom(msg):
    p = msg.pose.pose.position
    o = msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                     1.0 - 2.0 * (o.y * o.y + o.z * o.z))
    state["odom"] = {"x": p.x, "y": p.y, "z": p.z, "yaw": yaw}
    state["ts"] = time.time()


def _mission(msg):
    try:
        tgt = msg.current_target.position
        tx, ty = tgt.x, tgt.y
    except Exception:
        tx = ty = None
    state["mission"] = {
        "state": msg.state,
        "idx": msg.current_waypoint_idx,
        "total": msg.total_waypoints,
        "mission_id": msg.mission_id,
        "target": {"x": tx, "y": ty},
    }


node.create_subscription(Odometry, "/odin1/odometry", _odom, q)
node.create_subscription(MissionStatus, "/waypoint_manager/status", _mission, 20)

fh = open("/tmp/ros_state.json", "w")
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        fh.seek(0)
        fh.truncate()
        fh.write(json.dumps(state))
        fh.flush()
    except Exception:
        pass
fh.close()
