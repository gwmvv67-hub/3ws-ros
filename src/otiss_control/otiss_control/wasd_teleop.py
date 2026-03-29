#!/usr/bin/env python3
import select
import sys
import termios
import threading
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


HELP_TEXT = """
==============================
 OTISS WASD TELEOP
==============================
w : 前進
s : 後退
a : 左移動
d : 右移動
q : 左旋回
e : 右旋回
space / x : 停止

r / f : 並進速度を上げる / 下げる
t / g : 旋回速度を上げる / 下げる

Ctrl-C : 終了
==============================
"""


class WasdTeleop(Node):
    def __init__(self):
        super().__init__('wasd_teleop')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('linear_speed', 0.30)
        self.declare_parameter('angular_speed', 0.80)
        self.declare_parameter('linear_step', 0.05)
        self.declare_parameter('angular_step', 0.10)
        self.declare_parameter('publish_rate', 20.0)

        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        self.linear_step = float(self.get_parameter('linear_step').value)
        self.angular_step = float(self.get_parameter('angular_step').value)
        publish_rate = float(self.get_parameter('publish_rate').value)

        self.pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)

        self.running = True
        self.key_thread = threading.Thread(target=self.key_loop, daemon=True)
        self.key_thread.start()

        self.timer = self.create_timer(1.0 / publish_rate, self.publish_twist)

        print(HELP_TEXT)
        self.print_speed()

    def print_speed(self):
        print(
            f'[speed] linear={self.linear_speed:.2f} m/s, '
            f'angular={self.angular_speed:.2f} rad/s'
        )

    def key_loop(self):
        while self.running:
            rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not rlist:
                continue

            key = sys.stdin.read(1)
            if not key:
                continue

            self.handle_key(key.lower())

    def handle_key(self, key: str):
        if key == 'w':
            self.vx = self.linear_speed
            self.vy = 0.0
            self.wz = 0.0
        elif key == 's':
            self.vx = -self.linear_speed
            self.vy = 0.0
            self.wz = 0.0
        elif key == 'a':
            self.vx = 0.0
            self.vy = self.linear_speed
            self.wz = 0.0
        elif key == 'd':
            self.vx = 0.0
            self.vy = -self.linear_speed
            self.wz = 0.0
        elif key == 'q':
            self.vx = 0.0
            self.vy = 0.0
            self.wz = self.angular_speed
        elif key == 'e':
            self.vx = 0.0
            self.vy = 0.0
            self.wz = -self.angular_speed
        elif key in (' ', 'x'):
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0
        elif key == 'r':
            self.linear_speed += self.linear_step
            self.rescale_current_command()
            self.print_speed()
        elif key == 'f':
            self.linear_speed = max(0.01, self.linear_speed - self.linear_step)
            self.rescale_current_command()
            self.print_speed()
        elif key == 't':
            self.angular_speed += self.angular_step
            self.rescale_current_command()
            self.print_speed()
        elif key == 'g':
            self.angular_speed = max(0.01, self.angular_speed - self.angular_step)
            self.rescale_current_command()
            self.print_speed()
        elif key == '\x03':
            raise KeyboardInterrupt

    def rescale_current_command(self):
        if self.vx > 0.0:
            self.vx = self.linear_speed
        elif self.vx < 0.0:
            self.vx = -self.linear_speed

        if self.vy > 0.0:
            self.vy = self.linear_speed
        elif self.vy < 0.0:
            self.vy = -self.linear_speed

        if self.wz > 0.0:
            self.wz = self.angular_speed
        elif self.wz < 0.0:
            self.wz = -self.angular_speed

    def publish_twist(self):
        msg = Twist()
        msg.linear.x = float(self.vx)
        msg.linear.y = float(self.vy)
        msg.angular.z = float(self.wz)
        self.pub.publish(msg)

    def destroy_node(self):
        self.running = False
        try:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WasdTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.vx = 0.0
        node.vy = 0.0
        node.wz = 0.0
        node.publish_twist()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
