English | [简体中文](simulation-interface.zh-CN.md)

# Simulator ↔ ONS2 interface contract

This is the contract shared by `ros1_ws/src/sim_bridge` and `ros2_ws/src/sim_bridge_ros2`.
Both runtimes speak the same Isaac TCP protocol (`r2s2r/bridge/protocol.py`, msgpack).

> **Audience**: this document is for advanced research & algorithm development (integrating ROS 2 topics directly or plugging in your own navigation/SLAM/RL algorithms). For everyday simulation use, simply open the [`Web Console`](../guides/webui-guide.md) — no manual topic interaction is needed.

## Topics

| Direction | Topic | Type | Notes |
|---|---|---|---|
| pub | `/odin1/odometry` | `nav_msgs/Odometry` | `frame_id=odom`, `child_frame_id=imu` (sensor pose). |
| pub | `/odin1/cloud_slam` | `sensor_msgs/PointCloud2` | World-frame cloud, `frame_id=map`. |
| pub | `/odin1/image/compressed` | `sensor_msgs/CompressedImage` | Optional for waypoint navigation. |
| pub | `/odin1/depth` | `sensor_msgs/Image` | `16UC1` depth in millimetres (LiDAR depth completion aligned to the RGB camera). |
| pub | `/odin1/depth/color/compressed` | `sensor_msgs/CompressedImage` | On-demand color depth preview for Foxglove/Web. |
| pub | `/odin1/depth/camera_info` | `sensor_msgs/CameraInfo` | Intrinsics matching the depth image. |
| pub | `/odin1/imu` | `sensor_msgs/Imu` | Optional. |
| pub | `/clock` | `rosgraph_msgs/Clock` | Required when navigation nodes use `use_sim_time`. |
| pub | `/state_estimation`, `/registered_scan`, `/camera/image/compressed`, `/imu/data` | legacy | Kept for AL-iLQR and older demos. |
| sub | `/cmd_vel` | `geometry_msgs/Twist` | Sole control input; forwarded to Isaac over TCP. |
| sub | `/sim_reset` | `std_msgs/Empty` | Reset to the configured spawn. |

## TF ownership (`frame_layout: odin`)

| Edge | Real robot publisher | Simulator publisher |
|---|---|---|
| `map→odom` | Odin driver (relocalization) | `sim_bridge` (identity) |
| `odom→imu` | Odin driver | `sim_bridge` (body pose ∘ mount) |
| `imu→odin1_base_link` | ONS2 launch (identity) | ONS2 launch |
| `odin1_base_link→base_link` | ONS2 launch (mount) | ONS2 launch |
| `odin1_base_link→odin1_lidar_link` | ONS2 launch | ONS2 launch |
| `odom→base_link`, `base_link→odin1_base_link` | — | **not published** in `odin` mode |

`frame_layout: legacy` (default) keeps the pre-ONS2 topology:
`map→odom→base_link→{odin1_base_link, lidar1, camera1, imu_link}`.

The `robots/go2_sim/robot.yaml` mount is the exact inverse of the simulator calibration
(sensor at `[0.313, -0.025, 0.086]` in the body frame).

## Clock

The bridge publishes `/clock` from the Isaac simulation clock. Navigation nodes must run
with `use_sim_time:=true`; the ONS2 launch files expose this flag.

## Point cloud coloring

`/odin1/cloud_slam` carries a single `rgb` field (float32, PCL packing, RGB byte order).
Coloring is enabled with `camera_color: true` in the sensor configuration; `lut_gamma`
controls the gamma correction of the fallback color table (`0.5` for heavy scenes).
In Foxglove select **RGB (packed)** and set **Color field** to `rgb`; the default
`Distance (auto)` leaves the cloud black.

## Connecting Your Own Algorithm (Without ONS2)

You can select **`teleop` mode** right in the Web Console (see [`Launch Control details`](../guides/webui-guide.md#22-launch-control-details)) to run the simulator & sensors without ONS2.

In `teleop` mode the ONS2 navigation stack is **not** started, yet all sensor topics remain
available. You can subscribe to the simulator exactly like on the real robot and publish
velocity commands to `/cmd_vel` — SLAM, perception, or RL policies plug in with zero ONS2
dependency:

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, CompressedImage, Image, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class MyAlgorithm(Node):
    def __init__(self):
        super().__init__("my_algorithm")
        self.create_subscription(PointCloud2, "/odin1/cloud_slam", self.on_cloud, 10)
        self.create_subscription(Image, "/odin1/depth", self.on_depth, 10)
        self.create_subscription(CompressedImage, "/odin1/image/compressed", self.on_rgb, 10)
        self.create_subscription(Odometry, "/odin1/odometry", self.on_odom, 10)
        self.create_subscription(Imu, "/odin1/imu", self.on_imu, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)


rclpy.init()
rclpy.spin(MyAlgorithm())  # run nodes with use_sim_time:=true
```

Run your node with `use_sim_time:=true` so it follows the simulation `/clock`
(e.g. `ros2 run my_pkg my_node --ros-args -p use_sim_time:=true`).
