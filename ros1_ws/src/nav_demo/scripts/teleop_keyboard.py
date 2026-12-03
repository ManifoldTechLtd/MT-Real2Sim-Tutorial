#!/usr/bin/env python3
"""
teleop_keyboard.py
键盘遥操作节点 — 发布 /cmd_vel (geometry_msgs/Twist)

控制键:
    W/S: 前进/后退
    A/D: 左移/右移
    Q/E: 左转/右转
    Space: 急停 (归零)
    Ctrl+C: 退出

按住方向键即移动, 松开后 hold_timeout (默认 0.35s) 无按键自动停车;
以 20Hz 连续发布, 保证仿真桥接端不因超时归零.
"""

import sys
import os
import select
import termios
import tty
import time

import rospy
from geometry_msgs.msg import Twist

HELP_TEXT = """
========================================
  Keyboard Teleop for Quadruped Robot
========================================
  W/S  : forward / backward   (hold to move)
  A/D  : strafe left / right  (hold to move)
  Q/E  : turn left / right    (hold to move)
  Space: emergency stop (zero velocity)
  Ctrl+C: quit
----------------------------------------
  Release the key to stop (auto-stop after 0.35s).
  Publishing at 20 Hz continuously.
========================================
"""

BINDINGS = {
    'w': ( 1.0,  0.0,  0.0),
    's': (-1.0,  0.0,  0.0),
    'a': ( 0.0,  1.0,  0.0),
    'd': ( 0.0, -1.0,  0.0),
    'q': ( 0.0,  0.0,  1.0),
    'e': ( 0.0,  0.0, -1.0),
    ' ': ( 0.0,  0.0,  0.0),
}


def get_key_nonblocking(timeout=0.05):
    """非阻塞读取单个按键, timeout 秒内无输入返回 '' (调用方已把终端置为 raw).

    必须直接 read(2) 底层 fd: sys.stdin.read(1) 会把整批待读字节吞进用户态
    缓冲, 而 select() 只看内核队列 — 按键连发(键盘 repeat / tmux send-keys)时
    后续按键(含 Ctrl+C)永远读不到, 表现为按键无反应、无法退出.
    """
    fd = sys.stdin.fileno()
    rlist, _, _ = select.select([fd], [], [], timeout)
    if not rlist:
        return ''
    try:
        data = os.read(fd, 1)
    except BlockingIOError:
        return ''
    if not data:  # EOF
        return ''
    return data.decode('utf-8', 'ignore')


def other_velocity_publisher():
    """Yield command ownership while an automatic controller publishes."""
    try:
        code, _, state = rospy.get_master().getSystemState()
        if code != 1:
            return True
        topic = rospy.resolve_name('/cmd_vel')
        return any(name != rospy.get_name() for channel, names in state[0]
                   if channel == topic for name in names)
    except Exception as exc:
        rospy.logwarn_throttle(5, 'Cannot check velocity ownership: %s', exc)
        return True


def main():
    rospy.init_node("teleop_keyboard")

    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

    linear_speed = rospy.get_param("~linear_speed", 0.5)
    lateral_speed = rospy.get_param("~lateral_speed", 0.0)
    angular_speed = rospy.get_param("~angular_speed", 0.8)
    hold_timeout = float(rospy.get_param("~hold_timeout", 0.35))
    publish_rate = int(rospy.get_param("~publish_rate", 20))

    print(HELP_TEXT)
    print(f"Speeds: linear={linear_speed}, lateral={lateral_speed}, angular={angular_speed}")

    # 当前速度状态
    cur_vx, cur_vy, cur_wz = 0.0, 0.0, 0.0
    last_key_time = 0.0

    # 终端 raw 模式只设置一次 (旧实现每 0.1s 切换 raw/cooked, 会吞按键)
    stdin_fd = None
    old_settings = None
    _termios_mod = None
    try:
        import termios as _termios
        import tty as _tty
        stdin_fd = sys.stdin.fileno()
        old_settings = _termios.tcgetattr(stdin_fd)
        _tty.setraw(stdin_fd)
        _termios_mod = _termios
    except Exception:  # noqa: BLE001 - 非 TTY 环境 (测试/管道) 直接跳过
        stdin_fd = None
        old_settings = None
        _termios_mod = None

    rate = rospy.Rate(publish_rate)
    last_owner_check = -1e9
    owner_blocked = False

    try:
        while not rospy.is_shutdown():
            key = get_key_nonblocking(timeout=0.05)
            now = time.monotonic()

            if key == '\x03':  # Ctrl+C
                break

            if now - last_owner_check >= 1.0:
                last_owner_check = now
                owner_blocked = other_velocity_publisher()
                if owner_blocked:
                    rospy.logwarn_throttle(
                        5, 'Automatic velocity publisher active; keyboard control paused')

            if owner_blocked:
                cur_vx = cur_vy = cur_wz = 0.0
                rate.sleep()
                continue

            if key:
                binding = BINDINGS.get(key.lower())
                if binding is not None:
                    cur_vx = binding[0] * linear_speed
                    cur_vy = binding[1] * lateral_speed
                    cur_wz = binding[2] * angular_speed
                    last_key_time = now

            # 松开按键: hold_timeout 内无新按键则自动停车
            if (cur_vx or cur_vy or cur_wz) and now - last_key_time > hold_timeout:
                cur_vx = cur_vy = cur_wz = 0.0

            twist = Twist()
            twist.linear.x = cur_vx
            twist.linear.y = cur_vy
            twist.angular.z = cur_wz
            pub.publish(twist)

            status = f"vx={cur_vx:+.2f} vy={cur_vy:+.2f} wz={cur_wz:+.2f}"
            print(f"\r{status}    ", end="", flush=True)

            rate.sleep()

    except rospy.ROSInterruptException:
        pass
    finally:
        if _termios_mod is not None and old_settings is not None and stdin_fd is not None:
            _termios_mod.tcsetattr(stdin_fd, _termios_mod.TCSADRAIN, old_settings)
        # 发送停止指令
        if not owner_blocked:
            pub.publish(Twist())
        print("\nStopped.")


if __name__ == "__main__":
    main()
