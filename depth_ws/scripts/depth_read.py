#!/usr/bin/env python3
"""订阅 Orbbec 深度图，打印中心深度与统计信息，可选彩色可视化。

用法:
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash
    python3 depth_read.py                 # 只打印
    python3 depth_read.py --show          # 同时弹窗彩色深度图 (按 q 退出)
    python3 depth_read.py --topic /camera/depth/image_raw --roi 20
"""
import argparse

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class DepthReader(Node):
    def __init__(self, args):
        super().__init__('depth_reader')
        self.args = args
        self.count = 0
        self.create_subscription(Image, args.topic, self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f'listening on {args.topic} ... Ctrl+C to quit')

    def on_image(self, msg):
        w, h = msg.width, msg.height
        raw = np.frombuffer(msg.data, dtype='<u2')
        row = msg.step // 2
        img = raw[: row * h].reshape(h, row)[:, :w]

        self.count += 1
        if self.count % self.args.every != 0:
            if self.args.show:
                self._show(img)
            return

        cy, cx = h // 2, w // 2
        r = self.args.roi
        roi = img[cy - r:cy + r + 1, cx - r:cx + r + 1]
        valid = roi[roi > 0]

        center = int(img[cy, cx])
        if valid.size:
            stats = (f'min={valid.min()} max={valid.max()} '
                     f'mean={valid.mean():.1f} mm  valid={valid.size}/{roi.size}')
        else:
            stats = 'no valid depth in ROI'

        self.get_logger().info(
            f'#{self.count} {w}x{h} | center({cx},{cy})={center} mm | {stats}')

        if self.args.show:
            self._show(img)

    def _show(self, img):
        import cv2
        view = np.clip(img, 0, self.args.range)
        view = (view.astype(np.float32) / self.args.range * 255).astype(np.uint8)
        view = cv2.applyColorMap(view, cv2.COLORMAP_JET)
        cv2.imshow('depth (mm)', view)
        cv2.waitKey(1)


def main():
    parser = argparse.ArgumentParser(description='Orbbec depth reader')
    parser.add_argument('--topic', default='/camera/depth/image_raw')
    parser.add_argument('--roi', type=int, default=10, help='中心 ROI 半径(像素)')
    parser.add_argument('--every', type=int, default=15, help='每 N 帧打印一次')
    parser.add_argument('--range', type=int, default=3000, help='可视化深度上限(mm)')
    parser.add_argument('--show', action='store_true', help='弹窗显示彩色深度图')
    args = parser.parse_args()

    rclpy.init()
    node = DepthReader(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if args.show:
            import cv2
            cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
