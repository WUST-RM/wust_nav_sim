#!/usr/bin/env python3
"""哨兵键盘遥控：发布 cmd_vel / fold / gimbal_yaw / gimbal_pitch / shoot，由 controller_joint 转发给仿真。

按键（按一次设定该轴，松开不会停，按空格/x 停车）：
  w / s   前 / 后  (vx)
  a / d   左 / 右  (vy)
  q / e   左转 / 右转 (w)
  空格 x  全部停
  f       云台折叠 / 展开 切换
  j / l   云台 yaw 左 / 右 0.3 rad（相对底盘）   k  云台 yaw 回 0（车头方向）
  i / ,   云台 pitch 抬头 / 低头 0.1 rad         o  云台 pitch 回 0（水平）
  p       发射 1 发 17mm 弹丸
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
from std_msgs.msg import Bool, Float64, Int32


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.fold_pub = self.create_publisher(Bool, 'fold', 10)
        self.yaw_pub = self.create_publisher(Float64, 'gimbal_yaw', 10)
        self.pitch_pub = self.create_publisher(Float64, 'gimbal_pitch', 10)
        self.shoot_pub = self.create_publisher(Int32, 'shoot', 10)
        self.yaw = 0.0
        self.pitch = 0.0
        self.shots = 0
        self.v = self.declare_parameter('linear_speed', 1.0).value
        self.w = self.declare_parameter('angular_speed', 2.0).value
        self.vx = self.vy = self.wz = 0.0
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
        elif k in (' ', 'x'):
            self.vx = self.vy = self.wz = 0.0
        elif k == 'f':
            self.fold = not self.fold
            self.fold_pub.publish(Bool(data=self.fold))
        elif k in ('j', 'l', 'k'):
            self.yaw = 0.0 if k == 'k' else self.yaw + (0.3 if k == 'j' else -0.3)
            self.yaw = max(-3.14, min(3.14, round(self.yaw, 2)))
            self.yaw_pub.publish(Float64(data=self.yaw))
        elif k in ('i', ',', 'o'):
            # 约定：抬头为负、低头为正
            self.pitch = 0.0 if k == 'o' else self.pitch + (-0.1 if k == 'i' else 0.1)
            self.pitch = max(-0.45, min(0.45, round(self.pitch, 2)))
            self.pitch_pub.publish(Float64(data=self.pitch))
        elif k == 'p':
            self.shots += 1
            self.shoot_pub.publish(Int32(data=1))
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
        t.linear.x, t.linear.y, t.angular.z = self.vx, self.vy, self.wz
        self.cmd_pub.publish(t)

    def status(self):
        return (f'\rvx={self.vx:+.2f} vy={self.vy:+.2f} w={self.wz:+.2f} | '
                f'v={self.v:.1f} w={self.w:.1f} | 云台:{"折叠" if self.fold else "展开"} '
                f'yaw={self.yaw:+.2f} pitch={self.pitch:+.2f} | 发弹={self.shots}   ')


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
        node.vx = node.vy = node.wz = 0.0
        node.publish()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
