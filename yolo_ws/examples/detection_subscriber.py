#!/usr/bin/env python3
# 其他任务节点可使用同样的回调，读取类别、分数与原图像素框。
import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray


class Subscriber(Node):
    def __init__(self):
        super().__init__('yolo_result_example')
        self.subscription = self.create_subscription(
            Detection2DArray, '/yolo/detections', self.on_result, 1)

    def on_result(self, message):
        stamp = message.header.stamp
        self.get_logger().info(f'图像时间={stamp.sec}.{stamp.nanosec:09d}，目标数={len(message.detections)}')
        for detection in message.detections:
            best = detection.results[0].hypothesis
            center = detection.bbox.center.position
            self.get_logger().info(
                f'{best.class_id}: score={best.score:.3f}, '
                f'center=({center.x:.1f}, {center.y:.1f}) px, '
                f'size=({detection.bbox.size_x:.1f}, {detection.bbox.size_y:.1f}) px')


def main():
    rclpy.init()
    node = Subscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
