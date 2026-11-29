"""在终端中只向仿真 MID-360 发送手动速度。"""

import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions


KEYS = {
    'w': (0.35, 0.0, 0.0),
    's': (-0.35, 0.0, 0.0),
    'a': (0.0, 0.35, 0.0),
    'd': (0.0, -0.35, 0.0),
    'q': (0.0, 0.0, 0.40),
    'e': (0.0, 0.0, -0.40),
}


def interrupt(_signal, _frame):
    raise KeyboardInterrupt


def main():
    if not sys.stdin.isatty():
        raise SystemExit('请在上位机的交互终端运行键盘控制。')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('sim_mid360_keyboard')
    publisher = node.create_publisher(Twist, '/sim/mid360/cmd_vel', 10)
    fd = sys.stdin.fileno()
    terminal = termios.tcgetattr(fd)
    signal.signal(signal.SIGHUP, interrupt)
    signal.signal(signal.SIGTERM, interrupt)

    print('W/S 前后，A/D 左右，Q/E 转向，空格停止，X 退出。', flush=True)
    command = Twist()
    expires = 0.0
    try:
        tty.setcbreak(fd)
        while True:
            readable, _, _ = select.select([fd], [], [], 0.05)
            if readable:
                data = os.read(fd, 1)
                if not data:
                    break
                key = data.decode('ascii', errors='ignore').lower()
                if key == 'x':
                    break
                if key == ' ':
                    expires = 0.0
                elif key in KEYS:
                    command.linear.x, command.linear.y, command.angular.z = KEYS[key]
                    expires = time.monotonic() + 0.28
            publisher.publish(command if time.monotonic() < expires else Twist())
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, terminal)
        for _ in range(3):
            publisher.publish(Twist())
            time.sleep(0.03)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
