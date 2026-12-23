[English](simulation-interface.md) | 简体中文

# 仿真器 ↔ ONS2 接口契约

本文档是 `ros1_ws/src/sim_bridge` 与 `ros2_ws/src/sim_bridge_ros2` 共同遵守的接口契约。
两种运行时使用同一套 Isaac TCP 协议（`r2s2r/bridge/protocol.py`，msgpack）。

> **读者对象**：本文件面向深入研究与算法开发（直接对接 ROS 2 话题或接入自研导航/SLAM/RL 算法）。普通仿真使用直接打开 [`Web 控制台`](../guides/webui-guide.zh-CN.md) 即可，无需手动操作底层话题。

## 话题

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| pub | `/odin1/odometry` | `nav_msgs/Odometry` | `frame_id=odom`，`child_frame_id=imu`（传感器位姿）。 |
| pub | `/odin1/cloud_slam` | `sensor_msgs/PointCloud2` | 世界坐标系点云，`frame_id=map`。 |
| pub | `/odin1/image/compressed` | `sensor_msgs/CompressedImage` | 航点导航可选。 |
| pub | `/odin1/depth` | `sensor_msgs/Image` | `16UC1` 毫米深度（与 RGB 相机对齐的 LiDAR 深度补全）。 |
| pub | `/odin1/depth/color/compressed` | `sensor_msgs/CompressedImage` | 面向 Foxglove/Web 的按需彩色深度预览。 |
| pub | `/odin1/depth/camera_info` | `sensor_msgs/CameraInfo` | 与深度图匹配的相机内参。 |
| pub | `/odin1/imu` | `sensor_msgs/Imu` | 可选。 |
| pub | `/clock` | `rosgraph_msgs/Clock` | 导航节点使用 `use_sim_time` 时必需。 |
| pub | `/state_estimation`、`/registered_scan`、`/camera/image/compressed`、`/imu/data` | legacy | 为 AL-iLQR 和旧 demo 保留。 |
| sub | `/cmd_vel` | `geometry_msgs/Twist` | 唯一控制输入；通过 TCP 转发给 Isaac。 |
| sub | `/sim_reset` | `std_msgs/Empty` | 重置到配置出生点。 |

## TF 所有权（`frame_layout: odin`）

| TF 边 | 真机发布者 | 仿真发布者 |
|---|---|---|
| `map→odom` | Odin 驱动（重定位） | `sim_bridge`（identity） |
| `odom→imu` | Odin 驱动 | `sim_bridge`（body pose ∘ mount） |
| `imu→odin1_base_link` | ONS2 launch（identity） | ONS2 launch |
| `odin1_base_link→base_link` | ONS2 launch（安装外参） | ONS2 launch |
| `odin1_base_link→odin1_lidar_link` | ONS2 launch | ONS2 launch |
| `odom→base_link`、`base_link→odin1_base_link` | — | 在 `odin` 模式中**不发布** |

`frame_layout: legacy`（默认）保留 ONS2 之前的拓扑：
`map→odom→base_link→{odin1_base_link, lidar1, camera1, imu_link}`。

`robots/go2_sim/robot.yaml` 中的安装外参是仿真标定的精确逆变换
（传感器位于 body 坐标系 `[0.313, -0.025, 0.086]`）。

## 时钟

bridge 会根据 Isaac 仿真时钟发布 `/clock`。导航节点必须以
`use_sim_time:=true` 运行；ONS2 launch 文件已暴露该参数。

## 点云着色

`/odin1/cloud_slam` 携带一个 `rgb` 字段（float32，PCL packing，RGB 字节序）。
在传感器配置中设置 `camera_color: true` 即可启用着色；`lut_gamma` 控制回退颜色表的
gamma 校正（大型场景为 `0.5`）。
在 Foxglove 中请选择 **RGB (packed)** 并将 **Color field** 设为 `rgb`；默认的
`Distance (auto)` 会使点云显示为黑色。

## 接入自己的算法（不依赖 ONS2）

可以直接在 Web 控制台的「启动控制」中选择 **`teleop` 模式**（见 [`启动控制细节`](../guides/webui-guide.zh-CN.md#22-启动控制细节)），在不启动 ONS2 的情况下运行仿真器与传感器。

在 `teleop` 模式下，ONS2 导航栈**不会**启动，但所有传感器话题仍然可用。
你可以像在真实机器人上一样订阅仿真器话题，并向 `/cmd_vel` 发布速度指令——
SLAM、感知或 RL 策略都可以在零 ONS2 依赖下接入：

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

请使用 `use_sim_time:=true` 运行你的节点，使其跟随仿真 `/clock`
（例如 `ros2 run my_pkg my_node --ros-args -p use_sim_time:=true`）。
