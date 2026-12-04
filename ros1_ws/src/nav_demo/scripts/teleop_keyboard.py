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
短按一下会走一小段 (约 hold_timeout).
按键按"批次"处理: 每轮排空内核输入队列, 长按产生的高频重复不会积压;
急停 (Space) 会丢弃积压按键并立即生效.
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


def get_keys_available(timeout=0.05, max_bytes=512):
    """读取当前到达的按键批次, timeout 内无输入返回 [] (调用方已把终端置为 raw).

    必须直接 read(2) 底层 fd 并**一次排空内核输入队列**: 长按方向键时终端以
    30~60Hz 重复发送按键, 若每轮只消费 1 个按键, 队列会越积越多, 松开后仍在
    执行旧的"前进", 急停/转向被堵在队尾 — 表现为遥控卡死.
    """
    fd = sys.stdin.fileno()
    rlist, _, _ = select.select([fd], [], [], timeout)
    if not rlist:
        return []
    chunks = []
    total = 0
    while total < max_bytes:
        try:
            data = os.read(fd, min(256, max_bytes - total))
        except BlockingIOError:
            break
        if not data:  # EOF
            break
        chunks.append(data)
        total += len(data)
        if not select.select([fd], [], [], 0)[0]:
            break
    return list(b"".join(chunks).decode('utf-8', 'ignore'))


def flush_pending_input(fd):
    """丢弃内核输入队列里已积压的按键 (急停用)."""
    for _ in range(8):
        if not select.select([fd], [], [], 0)[0]:
            return
        try:
            if not os.read(fd, 256):
                return
        except BlockingIOError:
            return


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
            keys = get_keys_available(timeout=0.05)
            now = time.monotonic()

            interrupted = False
            emergency_stop = False
            for key in keys:
                if key == '\x03':  # Ctrl+C
                    interrupted = True
                    break
                binding = BINDINGS.get(key.lower())
                if binding is not None:
                    cur_vx = binding[0] * linear_speed
                    cur_vy = binding[1] * lateral_speed
                    cur_wz = binding[2] * angular_speed
                    last_key_time = now
                    if binding[0] == 0.0 and binding[1] == 0.0 and binding[2] == 0.0:
                        # 急停立即生效: 同一批里排在后面的旧按键不再处理
                        emergency_stop = True
                        break
            if interrupted:
                break
            if emergency_stop and stdin_fd is not None:
                flush_pending_input(stdin_fd)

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
