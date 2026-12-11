#!/usr/bin/env python3
"""哨兵键盘遥控（极简纯仿真版）：仅发布 /cmd_vel 与 /fold。

/cmd_vel (Twist) 字段映射：
  linear.x / linear.y  大 Yaw 朝向前后/左右平移 (m/s)
  angular.z            底盘旋转角速度 (rad/s)
  angular.y            大 Yaw 旋转角速度 (rad/s)
  angular.x            非零触发大 Yaw 最短路径回零对齐车头

按键（按一次设定该轴，松开不会停，按空格/x 全部停）：
  w / s   前 / 后  (vx)
  a / d   左 / 右  (vy)
  q / e   底盘左转 / 右转 (angular.z)
  j / l   大 Yaw 持续左转 / 右转 (angular.y)
  k       大 Yaw 停转并走最短路径回零对齐车头 (angular.x=1)
  f       云台折叠 / 展开 切换 (/fold)
  空格 x  全部急停（原地定住，不回零）
  + / -   线速度 ±0.2 m/s      [ / ]  角速度 ±0.5 rad/s
  Ctrl-C  停车并退出
"""
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.fold_pub = self.create_publisher(Bool, 'fold', 10)
        self.v = self.declare_parameter('linear_speed', 1.0).value
        self.w = self.declare_parameter('angular_speed', 2.0).value
        self.vx = self.vy = self.wz = self.yaw_wz = 0.0
        self.home_pending = False
        self.fold = False

    def on_key(self, k):
        if k == 'w':
            self.vx = self.v
        elif k == 's':
            self.vx = -self.v
        elif k == 'a':
            self.vy = self.v
        elif k == 'd':
            self.vy = -self.v
        elif k == 'q':
            self.wz = self.w
        elif k == 'e':
            self.wz = -self.w
        elif k == 'j':
            self.yaw_wz = self.w
        elif k == 'l':
            self.yaw_wz = -self.w
        elif k == 'k':
            self.yaw_wz = 0.0
            self.home_pending = True
        elif k in (' ', 'x'):
            self.vx = self.vy = self.wz = self.yaw_wz = 0.0
        elif k == 'f':
            self.fold = not self.fold
            self.fold_pub.publish(Bool(data=self.fold))
        elif k in ('+', '='):
            self.v = round(self.v + 0.2, 2)
        elif k == '-':
            self.v = max(0.0, round(self.v - 0.2, 2))
        elif k == ']':
            self.w = round(self.w + 0.5, 2)
        elif k == '[':
            self.w = max(0.0, round(self.w - 0.5, 2))

    def publish(self):
        t = Twist()
        t.linear.x = self.vx
        t.linear.y = self.vy
        t.angular.z = self.wz
        t.angular.y = self.yaw_wz
        if self.home_pending:
            t.angular.x = 1.0
            self.home_pending = False
        self.cmd_pub.publish(t)

    def status(self):
        return (f'\rvx={self.vx:+.2f} vy={self.vy:+.2f} wz={self.wz:+.2f} '
                f'yaw_w={self.yaw_wz:+.2f} | v={self.v:.1f} w={self.w:.1f} | '
                f'云台:{"折叠" if self.fold else "展开"}   ')


def main():
    # 自己处理 Ctrl-C，保证退出前先发一次停车指令
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = KeyboardTeleop()
    settings = termios.tcgetattr(sys.stdin)
    print(__doc__)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.05)[0]:  # 20 Hz 发布
                key = sys.stdin.read(1)
                if key == '\x03':
                    break
                node.on_key(key.lower())
            node.publish()
            sys.stdout.write(node.status())
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        node.vx = node.vy = node.wz = node.yaw_wz = 0.0
        node.home_pending = False
        node.publish()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
