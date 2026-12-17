#!/usr/bin/env python3
"""Container-side teleport publisher (reliable: persistent publisher, 10 sends).

Usage: python3 teleport_pub.py pose X Y YAW_RAD
       python3 teleport_pub.py home
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Empty

rclpy.init()
node = Node("teleport_pub")
if sys.argv[1] == "home":
    pub = node.create_publisher(Empty, "/sim_reset", 1)
    for _ in range(10):
        pub.publish(Empty())
        time.sleep(0.2)
else:
    x, y, yaw = float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
    pub = node.create_publisher(PoseStamped, "/sim_set_pose", 1)
    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.position.z = 0.94
    msg.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.orientation.w = math.cos(yaw / 2.0)
    for _ in range(10):
        pub.publish(msg)
        time.sleep(0.2)
print("teleport sent")
