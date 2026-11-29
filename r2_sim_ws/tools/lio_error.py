"""按仿真时间配对 FAST-LIO2 和雷达真值，显示起点对齐后的轨迹误差。"""

from collections import deque
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def pose_xyzyaw(message):
    pose = message.pose.pose
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return pose.position.x, pose.position.y, pose.position.z, yaw


def stamped_pose(message):
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9, pose_xyzyaw(message)


class LioError(Node):
    def __init__(self):
        super().__init__('sim_lio_error')
        self.create_subscription(Odometry, '/Odometry', self.on_estimate, 20)
        self.create_subscription(Odometry, '/sim/ground_truth/odometry', self.on_truth, 20)
        self.truth = deque(maxlen=40)
        self.pending = deque(maxlen=40)
        self.anchors = None
        self.count = 0
        self.square_total = 0.0
        self.next_report = 0.0
        self.get_logger().info('等待 FAST-LIO2 和真值的同时间位姿。')

    def on_estimate(self, msg):
        self.pending.append(stamped_pose(msg))
        self.compare_ready()

    def on_truth(self, msg):
        stamp, pose = stamped_pose(msg)
        if self.truth and stamp < self.truth[-1][0]:
            self.truth.clear()
            self.pending.clear()
            self.anchors = None
            self.count = 0
            self.square_total = 0.0
        if not self.truth or stamp > self.truth[-1][0]:
            self.truth.append((stamp, pose))
        self.compare_ready()

    def compare_ready(self):
        # FAST-LIO2 的时间戳来自最后一个有效点，常位于两帧真值之间。
        if len(self.truth) < 2:
            return
        while self.pending and self.pending[0][0] <= self.truth[-1][0]:
            stamp, estimated = self.pending.popleft()
            for (before, a), (after, b) in zip(self.truth, list(self.truth)[1:]):
                if before <= stamp <= after and after - before <= 0.15:
                    fraction = (stamp - before) / (after - before)
                    yaw_change = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
                    position = tuple(a[i] + fraction * (b[i] - a[i]) for i in range(3))
                    self.compare(stamp, estimated, (*position, a[3] + fraction * yaw_change))
                    break

    def compare(self, stamp, measured, reference):
        if not all(math.isfinite(value) for value in (*measured, *reference)):
            return
        if self.anchors is None:
            self.anchors = measured, reference
            self.next_report = stamp + 1.0
            return

        estimated_start, true_start = self.anchors
        heading = true_start[3] - estimated_start[3]
        dx, dy, dz = (measured[i] - estimated_start[i] for i in range(3))
        x = true_start[0] + math.cos(heading) * dx - math.sin(heading) * dy
        y = true_start[1] + math.sin(heading) * dx + math.cos(heading) * dy
        z = true_start[2] + dz
        horizontal = math.hypot(x - reference[0], y - reference[1])
        vertical = z - reference[2]
        heading_error = measured[3] + heading - reference[3]
        yaw_error = abs(math.degrees(math.atan2(math.sin(heading_error), math.cos(heading_error))))
        self.count += 1
        self.square_total += horizontal ** 2 + vertical ** 2
        if stamp >= self.next_report:
            rmse = math.sqrt(self.square_total / self.count)
            print(
                f't={stamp:.2f}s  XY={horizontal:.4f} m  Z={vertical:+.4f} m  '
                f'Yaw={yaw_error:.3f} deg  3D RMSE={rmse:.4f} m  N={self.count}',
                flush=True,
            )
            self.next_report = stamp + 1.0


def main():
    rclpy.init()
    node = LioError()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
